/*
 * This file is part of INAV.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with INAV.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Head tracking from three channels. Two headtracker_type values:
 *   DJI_RC   reads three receiver channels (DJI RC FPV3, ELRS or any receiver).
 *   SBUS     reads a head tracker's SBUS output on a hardware UART that the user
 *            assigns with "serial N HEADTRACKER_SBUS" (function bit 30). RX only.
 *            Standard (inverted) SBUS needs a UART that can invert RX: built in
 *            on F7/H7, on F4/AT32 only with a board inverter on that UART.
 *            headtracker_sbus_mode sets the speed (STANDARD or FAST) and,
 *            with _INVERTED, works like serialrx_inverted: for a signal that
 *            is already non-inverted.
 * Yaw, pitch and roll become pan, tilt and roll in -2048..2047, read by the servo
 * mixer (INPUT_HEADTRACKER_*) and the serial gimbal like the other headtrackers.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_HEADTRACKER

#include "build/atomic.h"
#include "build/debug.h"
#include "common/maths.h"
#include "common/utils.h"
#include "config/parameter_group_ids.h"
#include "drivers/headtracker_common.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/serial.h"
#if !defined(SITL_BUILD)
#include "drivers/serial_uart.h"
#endif
#include "drivers/time.h"
#include "fc/config.h"
#include "fc/rc_modes.h"
#include "flight/failsafe.h"
#include "io/headtracker_channel.h"
#include "rx/rx.h"
#include "rx/sbus_channels.h"

#include "settings_generated.h"

PG_REGISTER_WITH_RESET_TEMPLATE(headTrackerChannelConfig_t, headTrackerChannelConfig, PG_HEADTRACKER_CHANNEL_CONFIG, 0);

PG_RESET_TEMPLATE(headTrackerChannelConfig_t, headTrackerChannelConfig,
    .pitch_channel = SETTING_HEADTRACKER_PITCH_CHANNEL_DEFAULT,
    .yaw_channel = SETTING_HEADTRACKER_YAW_CHANNEL_DEFAULT,
    .roll_channel = SETTING_HEADTRACKER_ROLL_CHANNEL_DEFAULT,
    .sbus_mode = SETTING_HEADTRACKER_SBUS_MODE_DEFAULT,
    .reverse = SETTING_HEADTRACKER_REVERSE_DEFAULT,
);

#define HT_CIRCLE           4096                    // one turn of the goggles' angle
#define HT_HALF_TURN        (HT_CIRCLE / 2)
#define HT_QUARTER_TURN     (HT_CIRCLE / 4)         // tilt never goes past straight up or down
#define HT_ANGLE_LIMIT      (HT_CIRCLE * 16)        // keeps the unwrapped pan angle far from overflow
#define HT_TWIN_PITCH       (HT_CIRCLE * 75 / 360)  // above this pitch the goggles' twin form is considered
#define HT_TWIN_HYSTERESIS  (HT_CIRCLE * 5 / 360)   // ... and below it, less this, no longer
#define HT_BAD_STEP         (HT_CIRCLE / 8)         // no head turns 45 deg between two samples: such a jump is a glitch
#define HT_BAD_HOLD_US      100000                  // a glitch is ignored this long at most; a lasting jump is real
#define HT_SBUS_TIMEOUT_US  100000
#define HT_SBUS_FLAGS       (SBUS_FRAME_SIZE - 2)   // flags byte, after the 22 channel bytes

typedef struct {
    int32_t angle;      // from the center: pan counted in turns, roll the short way, tilt within +-90 deg
    int16_t center;     // the goggles' angle at the last recenter (0: the channel's own center)
    int16_t lastRaw;    // the goggles' angle last used, in the form used
    uint8_t channel;    // the channel that angle was measured on
    bool started;
} htAxis_t;

static bool twinForm;           // the last sample was used in the goggles' twin form
static bool nearVertical;       // the last sample was above HT_TWIN_PITCH
static timeUs_t lastGoodUs;     // time of the last sample taken as the head
static uint8_t lastRxSample; // DJI_RC: INAV's receiver sample count at the last task run
static htAxis_t axes[3];                                // pan, tilt, roll
// headtracker_reverse (headTrackerReverse_e) as axis bits: 1 pan, 2 tilt, 4 roll
static const uint8_t htReverseAxes[] = { 0, 1, 2, 4, 1 | 2, 1 | 4, 2 | 4, 1 | 2 | 4 };
static headTrackerDevType_e htType = HEADTRACKER_NONE;  // set once the backend works
static bool htValid;
static bool prevRecenter;
static bool recenterPending;                            // an edge seen while tracking was paused
static bool sampleNeeded = true;                        // after a pause the first goggles frame always counts

// SBUS receiver. The ISR fills frame, then sets frameDone (release); the task reads it after an acquire, then clears it.
typedef enum { HT_SBUS_SYNC, HT_SBUS_PAYLOAD, HT_SBUS_WAIT_GAP } htSbusState_e;
static struct {
    htSbusState_e state;
    uint8_t position;
    uint8_t buffer[SBUS_FRAME_SIZE];
    timeUs_t lastByteUs;
    timeDelta_t gapUs;
    uint8_t frame[SBUS_FRAME_SIZE];
    timeUs_t frameUs;                   // receive time of frame
    volatile bool frameDone;
    volatile uint8_t failsafeFrames;    // every failsafe frame, even one the full mailbox drops; a miss needs 256 per task run
} sbusRx;
static uint8_t sbusFrame[SBUS_FRAME_SIZE];  // last frame taken by the task
static uint8_t sbusFailsafeFramesSeen;
static timeUs_t sbusFrameUs;
static bool sbusAlive;                      // a frame arrived and has not timed out since

static void htSbusReceive(uint16_t c, void *data)
{
    UNUSED(data);
    const timeUs_t now = micros();
    // A quiet line ends any frame, as in rx/sbus.c.
    if (cmpTimeUs(now, sbusRx.lastByteUs) >= sbusRx.gapUs) {
        sbusRx.state = HT_SBUS_SYNC;
    }
    sbusRx.lastByteUs = now;

    if (sbusRx.state == HT_SBUS_SYNC && c == SBUS_FRAME_BEGIN_BYTE) {
        sbusRx.position = 0;
        sbusRx.state = HT_SBUS_PAYLOAD;
    }
    if (sbusRx.state != HT_SBUS_PAYLOAD) {
        return;
    }
    sbusRx.buffer[sbusRx.position++] = c;
    if (sbusRx.position == SBUS_FRAME_SIZE) {
        sbusRx.state = HT_SBUS_WAIT_GAP;
        // End bytes accepted by rx/sbus.c: 0x00, 0x08 and 0x04/0x14/0x24/0x34.
        const uint8_t end = sbusRx.buffer[SBUS_FRAME_SIZE - 1];
        if (end == 0x00 || end == 0x08 || (end & 0xCF) == 0x04) {
            if (sbusRx.buffer[HT_SBUS_FLAGS] & SBUS_FLAG_FAILSAFE_ACTIVE) {
                sbusRx.failsafeFrames++;
            }
            // Always the newest frame: the task copies it with this interrupt held off.
            memcpy(sbusRx.frame, sbusRx.buffer, SBUS_FRAME_SIZE);
            sbusRx.frameUs = now;
            sbusRx.frameDone = true;
        }
    }
}

// SBUS channel 1..16: 11 bits each, little-endian, packed after the sync byte.
static uint16_t htSbusChannel(const uint8_t *frame, uint8_t channel)
{
    const unsigned bit = (channel - 1) * 11;
    const uint8_t *p = &frame[1 + bit / 8];
    return ((p[0] | p[1] << 8 | p[2] << 16) >> (bit % 8)) & 0x7FF;
}

// Head angle of a pulse. A pulse outside 1000..2000 us is not a new turn.
static int16_t htAngle(int us)
{
    return constrain(scaleRange(us, PWM_RANGE_MIN, PWM_RANGE_MAX, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX),
                     HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
}

static int16_t htSbusAngle(const uint8_t *frame, uint8_t channel)
{
    return htAngle(sbusDecodeChannelValue(htSbusChannel(frame, channel), false));
}

// Age from reception. A negative age is a wrapped clock, never fresh.
static bool htSbusAgeOk(timeUs_t now)
{
    const timeDelta_t age = cmpTimeUs(now, sbusFrameUs);
    return age >= 0 && age <= HT_SBUS_TIMEOUT_US;
}

// Takes a new frame from the ISR. Sets newSample when it carries new angles: a frame
// flagged signal loss repeats old data and counts only if a tracked angle changed.
// Returns true when it ends a gap longer than the timeout, or a failsafe frame came
// since the last call, so the output restarts from neutral even if the task missed it.
static bool htSbusTakeFrame(const uint8_t channel[3], bool *newSample)
{
    bool restart = false;
    uint8_t frame[SBUS_FRAME_SIZE];
    bool got = false;
    timeUs_t frameUs = 0;
    ATOMIC_BLOCK(NVIC_PRIO_SERIALUART) {
        got = sbusRx.frameDone;
        memcpy(frame, sbusRx.frame, SBUS_FRAME_SIZE);
        frameUs = sbusRx.frameUs;
        sbusRx.frameDone = false;
    }
    if (got) {
        restart = !sbusAlive || !htSbusAgeOk(frameUs);
        *newSample = sampleNeeded || !(frame[HT_SBUS_FLAGS] & SBUS_FLAG_SIGNAL_LOSS);
        for (int i = 0; i < 3; i++) {
            if (channel[i] >= 1 && channel[i] <= 16
                && htSbusAngle(frame, channel[i]) != htSbusAngle(sbusFrame, channel[i])) {
                *newSample = true;
            }
        }
        memcpy(sbusFrame, frame, SBUS_FRAME_SIZE);
        sbusFrameUs = frameUs;
        sbusAlive = true;
    }
    // Read the failsafe count and the clock after the mailbox. Once stale, or after a failsafe
    // frame (the mailbox may hold a frame from before it), only a newer frame revives the link.
    const uint8_t failsafeFrames = sbusRx.failsafeFrames;
    const bool failsafeSince = failsafeFrames != sbusFailsafeFramesSeen;
    sbusFailsafeFramesSeen = failsafeFrames;
    sbusAlive = sbusAlive && !failsafeSince && htSbusAgeOk(micros());
    return restart || failsafeSince;
}

static bool htLinkOk(void)
{
    if (htType == HEADTRACKER_SBUS) {
        return sbusAlive && htSbusAgeOk(micros()) && !(sbusFrame[HT_SBUS_FLAGS] & SBUS_FLAG_FAILSAFE_ACTIVE);
    }
    // rxIsReceivingSignal() drops at once on RX loss; failsafe starts only after its delay.
    return rxIsReceivingSignal() && rxAreFlightChannelsValid() && !failsafeIsActive();
}

// 1000 and 2000 us are the same head angle: the shortest way round.
static int32_t htShortWay(int32_t step)
{
    return ((step % HT_CIRCLE) + HT_CIRCLE * 3 / 2) % HT_CIRCLE - HT_CIRCLE / 2;
}

// An axis angle from the center for a goggles angle. Pan continues from where it is,
// counted in turns, unless taken the short way from the center; roll is always the
// short way (no head rolls further than half a turn); tilt is the goggles' pitch,
// which never passes 90 deg, from the center.
static int32_t htAxisAngle(const htAxis_t *a, int axis, int32_t raw, bool shortWay)
{
    switch (axis) {
    case 0:
        return shortWay ? htShortWay(raw - a->center) : constrain(a->angle + htShortWay(raw - a->lastRaw), -HT_ANGLE_LIMIT, HT_ANGLE_LIMIT);
    case 1:
        return constrain(raw, -HT_QUARTER_TURN, HT_QUARTER_TURN) - a->center;
    default:
        return htShortWay(raw - a->center);
    }
}

static void htProcess(headTrackerDevice_t *dev, timeUs_t now)
{
    const headTrackerConfig_t *cfg = headTrackerConfig();
    const headTrackerChannelConfig_t *chCfg = headTrackerChannelConfig();
    const bool sbus = htType == HEADTRACKER_SBUS;
    const uint8_t channel[3] = { chCfg->yaw_channel, chCfg->pitch_channel, chCfg->roll_channel };
    // A channel above what the active source carries turns that axis off (below).
    const uint8_t channelCount = sbus ? 16 : MIN(rxRuntimeConfig.channelCount, MAX_SUPPORTED_RC_CHANNEL_COUNT);

    // DJI_RC: a sample is each run of INAV's receiver code since the last task run: each frame,
    // and every 100 ms without one a repeat of the last values.
    bool newSample = !sbus && rxGetSampleIndex() != lastRxSample;
    lastRxSample = rxGetSampleIndex();
    const bool restart = sbus && htSbusTakeFrame(channel, &newSample);
    htValid = cfg->devType == htType && !restart && htLinkOk();
    sampleNeeded = !htValid || (sampleNeeded && !newSample);

    // Any edge of HEADTRACKER RECENTER makes the current angle the center. An edge
    // while tracking is paused, even a quick tap, is kept and applied on resume,
    // but not one made while another headtracker_type is selected.
    const bool recenter = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
    const bool recenterEdge = recenterPending || recenter != prevRecenter;
    const bool setZero = htValid && recenterEdge;
    recenterPending = !htValid && recenterEdge && cfg->devType == htType;
    prevRecenter = recenter;

    // SBUS only: with DJI_RC a receiver channel that counts the other way is reversed in the radio.
    const uint8_t reverse = sbus && chCfg->reverse < ARRAYLEN(htReverseAxes) ? htReverseAxes[chCfg->reverse] : 0;
    int32_t pose[3];
    bool on[3];
    bool started = true;
    for (int i = 0; i < 3; i++) {
        htAxis_t *a = &axes[i];
        if (a->channel != channel[i]) {
            // Another channel is another measurement: start again from its own center.
            a->channel = channel[i];
            a->center = 0;
            a->started = false;
        }
        on[i] = channel[i] != 0 && channel[i] <= channelCount;
        pose[i] = on[i] ? (sbus ? htSbusAngle(sbusFrame, channel[i]) : htAngle(rxGetChannelValue(channel[i] - 1))) : 0;
        DEBUG_SET(DEBUG_HEADTRACKING, i, pose[i]);  // as the tracker sends it: to check its directions
        if (reverse & (1 << i)) {
            pose[i] = htShortWay(-pose[i]);     // to the standard signs
        }
        started = started && (a->started || !on[i]);
    }

    if (htValid) {
        // Near straight up or down the goggles may send the same head pose in its twin form:
        // pan and roll half a turn on, pitch mirrored about 90 deg. There, of the two forms,
        // take the one nearer where the axes are. Below that pitch the frame is used as sent,
        // so the twin form can never stick after the head comes back down.
        const int32_t twinLimit = HT_TWIN_PITCH - (twinForm ? HT_TWIN_HYSTERESIS : 0);
        const bool vertical = on[1] && ABS(pose[1]) > twinLimit;
        int32_t form[3] = { pose[0], pose[1], pose[2] };
        bool twin = false;
        if (vertical && started && (on[0] || on[2])) {
            const int32_t other[3] = { htShortWay(pose[0] + HT_HALF_TURN), (pose[1] < 0 ? -HT_HALF_TURN : HT_HALF_TURN) - pose[1], htShortWay(pose[2] + HT_HALF_TURN) };
            int32_t cost[2] = { 0, 0 };
            for (int i = 0; i < 3; i += 2) {
                if (on[i]) {
                    cost[0] += ABS(htAxisAngle(&axes[i], i, pose[i], false) - axes[i].angle);
                    cost[1] += ABS(htAxisAngle(&axes[i], i, other[i], false) - axes[i].angle);
                }
            }
            if (cost[1] < cost[0]) {
                memcpy(form, other, sizeof(form));
                twin = true;
            }
        }

        // A jump too fast for a head is a glitch: keep the last sample, for a short time only.
        // One that lasts is real (the goggles really went past vertical, or the input was lost
        // for a moment): take it, with pan the short way from the center. Pan is also taken the
        // short way on the way back down from near vertical, where it is poorly defined.
        bool jump = false;
        for (int i = 0; i < 3; i++) {
            jump = jump || (on[i] && axes[i].started && !setZero &&
                ABS(htAxisAngle(&axes[i], i, form[i], false) - axes[i].angle) > HT_BAD_STEP);
        }
        const bool hold = jump && cmpTimeUs(now, lastGoodUs) <= HT_BAD_HOLD_US;
        if (!hold) {
            const bool panShortWay = jump || (nearVertical && !vertical);
            for (int i = 0; i < 3; i++) {
                htAxis_t *a = &axes[i];
                if (!on[i]) {
                    continue;
                }
                if (setZero) {
                    // A recenter makes this the center
                    a->center = i == 1 ? constrain(form[1], -HT_QUARTER_TURN, HT_QUARTER_TURN) : form[i];
                }
                a->angle = htAxisAngle(a, i, form[i], setZero || !a->started || (i == 0 && panShortWay));
                a->lastRaw = form[i];
                a->started = true;
            }
            twinForm = twin;
            nearVertical = vertical;
            lastGoodUs = now;
        }
    }

    int16_t output[3];
    for (int i = 0; i < 3; i++) {
        if (!on[i] || !htValid) {
            axes[i].started = false;    // off or paused: exactly neutral until the next sample
            output[i] = 0;
        } else {
            // No smoothing or speed limit: the gimbal does its own, as with the other head trackers.
            output[i] = constrain(axes[i].angle, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
        }
    }
    if (!htValid) {
        twinForm = false;
        nearVertical = false;
    }

    dev->pan = output[0];
    dev->tilt = output[1];
    dev->roll = output[2];
    DEBUG_SET(DEBUG_HEADTRACKING, 3, sbusFrame[HT_SBUS_FLAGS]);
}

static headTrackerDevType_e htGetDeviceType(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    return htType;
}

static bool htIsReady(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    return htType != HEADTRACKER_NONE;
}

static bool htIsValid(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    return htValid && headTrackerConfig()->devType == htType && htLinkOk();
}

static headTrackerVTable_t htVTable = {
    .process = htProcess,
    .getDeviceType = htGetDeviceType,
    .isReady = htIsReady,
    .isValid = htIsValid,
};

static headTrackerDevice_t htDevice = { .vTable = &htVTable };

bool sbusHeadTrackerIsPortUsable(const serialPortConfig_t *port)
{
#if defined(RP2350)
    // UART3/UART4 are PIO UARTs; their receiver does not handle 8E2 parity.
    if (port->identifier == SERIAL_PORT_USART3 || port->identifier == SERIAL_PORT_USART4) {
        return false;
    }
#endif
    if (port->functionMask != FUNCTION_HEADTRACKER_SBUS
        || port->identifier < SERIAL_PORT_USART1 || port->identifier > SERIAL_PORT_USART8) {
        return false;
    }
#if !defined(SITL_BUILD)
    // A UART that the board wires for TX only can never receive the goggles.
    serialPortPins_t pins;
    uartGetPortPins((UARTDevice_e)(UARTDEV_1 + (port->identifier - SERIAL_PORT_USART1)), &pins);
    if (pins.rxPin == IO_TAG(NONE)) {
        return false;
    }
#endif
    return true;
}

void sbusHeadTrackerPrepareSerialConfig(void)
{
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        serialPortConfig_t *port = &serialConfigMutable()->portConfigs[i];
        if (port->functionMask != FUNCTION_HEADTRACKER_SBUS) {
            port->functionMask &= ~FUNCTION_HEADTRACKER_SBUS;
        }
    }
}

void channelHeadTrackerInit(void)
{
    const headTrackerConfig_t *cfg = headTrackerConfig();
    const headTrackerChannelConfig_t *chCfg = headTrackerChannelConfig();
    if (cfg->devType == HEADTRACKER_SBUS) {
        // Only the UART the user assigned to function 30. Nothing is claimed here.
        const serialPortConfig_t *port = findSerialPortConfig(FUNCTION_HEADTRACKER_SBUS);
        // Any other value runs as STANDARD: standard speed, standard (inverted) SBUS.
        const bool fast = chCfg->sbus_mode == HEADTRACKER_SBUS_MODE_FAST || chCfg->sbus_mode == HEADTRACKER_SBUS_MODE_FAST_INVERTED;
        const bool inverted = chCfg->sbus_mode == HEADTRACKER_SBUS_MODE_STANDARD_INVERTED || chCfg->sbus_mode == HEADTRACKER_SBUS_MODE_FAST_INVERTED;
        sbusRx.gapUs = fast ? 480 : 960;    // 8 byte times: a FIFO UART delivers bytes in groups of 4
        if (!port || !sbusHeadTrackerIsPortUsable(port) || !openSerialPort(port->identifier, FUNCTION_HEADTRACKER_SBUS,
                htSbusReceive, NULL, fast ? SBUS_BAUDRATE_FAST : SBUS_BAUDRATE, MODE_RX,
                SBUS_PORT_OPTIONS | (inverted ? 0 : SERIAL_INVERTED))) {   // as rx/sbus.c
            return;
        }
    } else if (cfg->devType != HEADTRACKER_DJI_RC) {
        return;
    }
    htType = cfg->devType;
    headTrackerCommonSetDevice(&htDevice);
}

#endif
