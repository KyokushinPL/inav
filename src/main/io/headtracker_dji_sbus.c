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
 * DJI O4 / O4 Pro + Goggles 3 head tracker.
 *
 * The air-unit SBUS pin carries head tracking on its own UART, beside the
 * receiver. Axes are stored like the serial and MSP headtrackers, in
 * -2048..2047, and the rest of INAV consumes them unchanged:
 *   yaw   -> pan   (INPUT_HEADTRACKER_PAN)
 *   pitch -> tilt  (INPUT_HEADTRACKER_TILT)
 *   roll  -> roll  (INPUT_HEADTRACKER_ROLL)
 * Servo mixer and GIMBAL HEADTRACKER both read those values. Recenter stores the
 * continuous angle on any edge of HEADTRACKER RECENTER. A jump between the ends
 * of the circle (1000us and 2000us) is one step, then the output holds at
 * -2048 or 2047. The math is headTrackerRecenterApply() in headtracker_recenter.c.
 *
 * The UART is only used when the user assigns it, like any other serial
 * function. Nothing is claimed at boot. Hardware UARTs only, RX only.
 * Inverted SBUS needs a UART that can invert its RX: built in on F7/H7, and on
 * F4/AT32 only where the board has an inverter on that UART. Otherwise feed a
 * non-inverted signal and set headtracker_dji_sbus_inverted = OFF.
 *
 * CLI. UART1 = 0:
 *   serial 0 DJI_SBUS
 *   set headtracker_type = DJI_SBUS
 *   set headtracker_dji_sbus_pitch_channel = 14
 *   set headtracker_dji_sbus_yaw_channel = 15
 *   set headtracker_dji_sbus_roll_channel = 16
 *   set headtracker_dji_sbus_fast = ON
 *   set headtracker_dji_sbus_inverted = ON
 *   save
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if defined(USE_HEADTRACKER) && defined(USE_HEADTRACKER_DJI_SBUS)

#include "build/debug.h"

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/time.h"

#include "io/headtracker_dji_sbus.h"
#include "io/serial.h"

#include "io/headtracker_recenter.h"
#include "rx/rx.h"
#include "rx/sbus_channels.h"

STATIC_ASSERT(sizeof(sbusChannels_t) + 2 == SBUS_FRAME_SIZE, dji_sbus_frame_layout);

#define DJI_SBUS_TIMEOUT_US 100000

typedef enum {
    DJI_SBUS_SYNC = 0,
    DJI_SBUS_PAYLOAD,
    DJI_SBUS_WAIT_SYNC
} djiSbusState_e;

typedef struct djiSbusParser_s {
    djiSbusState_e state;
    uint8_t position;
    uint8_t buffer[SBUS_FRAME_SIZE];
    timeUs_t lastByteUs;
    uint16_t gapUs;
    volatile bool frameDone;
    timeUs_t frameUs;               // receive time of the frame in channels
    sbusChannels_t channels;
} djiSbusParser_t;

static djiSbusParser_t parser;
static bool portOpen = false;
static bool frameFresh = false;
static bool haveFrame = false;
static bool sampleNeeded = true;    // after a restart the first usable frame always counts
static timeUs_t lastFrameUs = 0;
static sbusChannels_t lastChannels;
static uint8_t lastFlags = 0;

static uint16_t sbusToUs(uint16_t sbusValue)
{
    // Same full-range fit as sbusDecodeChannelValue(..., false): 0..2047 -> 880..2159.
    return (5 * constrain(sbusValue, 0, 2047) / 8) + 880;
}

static uint16_t sbusChannelRaw(const sbusChannels_t *channels, uint8_t oneBased)
{
    switch (oneBased) {
        case 1: return channels->chan0;
        case 2: return channels->chan1;
        case 3: return channels->chan2;
        case 4: return channels->chan3;
        case 5: return channels->chan4;
        case 6: return channels->chan5;
        case 7: return channels->chan6;
        case 8: return channels->chan7;
        case 9: return channels->chan8;
        case 10: return channels->chan9;
        case 11: return channels->chan10;
        case 12: return channels->chan11;
        case 13: return channels->chan12;
        case 14: return channels->chan13;
        case 15: return channels->chan14;
        case 16: return channels->chan15;
        default: return 0;
    }
}

static bool sbusAxisEnabled(uint8_t oneBased)
{
    return oneBased >= 1 && oneBased <= 16;
}

static int16_t mapAxis(const sbusChannels_t *channels, uint8_t oneBased)
{
    if (!sbusAxisEnabled(oneBased)) {
        return 0;
    }

    const uint16_t usec = sbusToUs(sbusChannelRaw(channels, oneBased));
    return scaleRange(usec, PWM_RANGE_MIN, PWM_RANGE_MAX, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
}

static bool endByteKnown(uint8_t endByte)
{
    switch (endByte) {
        case 0x00:
        case 0x04:
        case 0x08:
        case 0x14:
        case 0x24:
        case 0x34:
            return true;
        default:
            return false;
    }
}

static void djiSbusDataReceive(uint16_t c, void *data)
{
    djiSbusParser_t *sbus = data;
    const timeUs_t now = micros();
    const timeDelta_t sinceLast = cmpTimeUs(now, sbus->lastByteUs);
    sbus->lastByteUs = now;

    if ((sbus->state == DJI_SBUS_WAIT_SYNC && sinceLast >= sbus->gapUs) ||
        (sbus->state == DJI_SBUS_PAYLOAD && sinceLast >= sbus->gapUs)) {
        sbus->state = DJI_SBUS_SYNC;
    }

    switch (sbus->state) {
        case DJI_SBUS_SYNC:
            if (c == SBUS_FRAME_BEGIN_BYTE) {
                sbus->position = 0;
                sbus->buffer[sbus->position++] = (uint8_t)c;
                sbus->state = DJI_SBUS_PAYLOAD;
            }
            break;

        case DJI_SBUS_PAYLOAD:
            sbus->buffer[sbus->position++] = (uint8_t)c;
            if (sbus->position < SBUS_FRAME_SIZE) {
                break;
            }

            sbus->state = DJI_SBUS_WAIT_SYNC;
            if (!endByteKnown(sbus->buffer[SBUS_FRAME_SIZE - 1]) || sbus->frameDone) {
                break;
            }

            // Channel bytes start after the 0x0F sync. memcpy avoids an unaligned bitfield load.
            memcpy((void *)&sbus->channels, &sbus->buffer[1], sizeof(sbus->channels));
            sbus->frameUs = now;
            sbus->frameDone = true;
            break;

        case DJI_SBUS_WAIT_SYNC:
            break;
    }
}

static bool frameIsFresh(timeUs_t now)
{
    // A negative age is a wrapped or impossible delta, never fresh.
    const timeDelta_t age = cmpTimeUs(now, lastFrameUs);
    return haveFrame && age >= 0 && age <= DJI_SBUS_TIMEOUT_US;
}

static bool trackedAxesChanged(const sbusChannels_t *a, const sbusChannels_t *b)
{
    const headTrackerConfig_t *cfg = headTrackerConfig();
    return sbusChannelRaw(a, cfg->dji_sbus_yaw_channel) != sbusChannelRaw(b, cfg->dji_sbus_yaw_channel)
        || sbusChannelRaw(a, cfg->dji_sbus_pitch_channel) != sbusChannelRaw(b, cfg->dji_sbus_pitch_channel)
        || sbusChannelRaw(a, cfg->dji_sbus_roll_channel) != sbusChannelRaw(b, cfg->dji_sbus_roll_channel);
}

static void headTrackerDjiSbusProcess(headTrackerDevice_t *dev, timeUs_t now)
{
    bool newSample = false;

    if (parser.frameDone) {
        sbusChannels_t channels;
        memcpy(&channels, (const void *)&parser.channels, sizeof(channels));
        const timeUs_t frameUs = parser.frameUs;
        parser.frameDone = false;
        // A gap in reception longer than the timeout restarts the output from
        // neutral, even if the gap fell between two task calls.
        if (!frameIsFresh(frameUs)) {
            headTrackerRecenterHold();
            sampleNeeded = true;
        }
        // Age counts from reception, so a frame left waiting is not made fresh again.
        lastFrameUs = frameUs;
        haveFrame = true;
        lastFlags = channels.flags;
        // Failsafe drops tracking. Signal-loss marks a repeated frame: it keeps
        // the link fresh but moves the output only if the angles really changed.
        if ((lastFlags & SBUS_FLAG_FAILSAFE_ACTIVE) == 0) {
            newSample = sampleNeeded
                || (lastFlags & SBUS_FLAG_SIGNAL_LOSS) == 0
                || trackedAxesChanged(&channels, &lastChannels);
            lastChannels = channels;
        }
    }

    const bool failed = (lastFlags & SBUS_FLAG_FAILSAFE_ACTIVE) != 0;
    // Read the clock after the mailbox: a frame completed during this task
    // must not look like it came from the future.
    const timeUs_t nowUs = micros();

    if (!frameIsFresh(nowUs) || failed) {
        dev->pan = 0;
        dev->tilt = 0;
        dev->roll = 0;
        frameFresh = false;
        if (!frameIsFresh(nowUs)) {
            haveFrame = false;   // retired: only a new reception restores tracking
        }
        headTrackerRecenterHold();
        sampleNeeded = true;
    } else {
        const headTrackerConfig_t *cfg = headTrackerConfig();
        int16_t value[HEADTRACKER_AXIS_COUNT] = {
            [HEADTRACKER_AXIS_PAN]  = mapAxis(&lastChannels, cfg->dji_sbus_yaw_channel),
            [HEADTRACKER_AXIS_TILT] = mapAxis(&lastChannels, cfg->dji_sbus_pitch_channel),
            [HEADTRACKER_AXIS_ROLL] = mapAxis(&lastChannels, cfg->dji_sbus_roll_channel),
        };
        const bool enabled[HEADTRACKER_AXIS_COUNT] = {
            [HEADTRACKER_AXIS_PAN]  = sbusAxisEnabled(cfg->dji_sbus_yaw_channel),
            [HEADTRACKER_AXIS_TILT] = sbusAxisEnabled(cfg->dji_sbus_pitch_channel),
            [HEADTRACKER_AXIS_ROLL] = sbusAxisEnabled(cfg->dji_sbus_roll_channel),
        };

        // Only a newly received frame moves the output; a held frame does not.
        headTrackerRecenterApply(value, enabled, newSample);
        if (newSample) {
            sampleNeeded = false;
        }

        dev->pan = value[HEADTRACKER_AXIS_PAN];
        dev->tilt = value[HEADTRACKER_AXIS_TILT];
        dev->roll = value[HEADTRACKER_AXIS_ROLL];
        frameFresh = true;
    }

    dev->expires = now + DJI_SBUS_TIMEOUT_US;

    DEBUG_SET(DEBUG_HEADTRACKING, 0, dev->pan);
    DEBUG_SET(DEBUG_HEADTRACKING, 1, dev->tilt);
    DEBUG_SET(DEBUG_HEADTRACKING, 2, dev->roll);
    DEBUG_SET(DEBUG_HEADTRACKING, 3, lastFlags);
}

static headTrackerDevType_e headTrackerDjiSbusGetDeviceType(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    return HEADTRACKER_DJI_SBUS;
}

static bool headTrackerDjiSbusIsReady(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    return portOpen && headTrackerConfig()->devType == HEADTRACKER_DJI_SBUS;
}

static bool headTrackerDjiSbusIsValid(const headTrackerDevice_t *dev)
{
    UNUSED(dev);
    // Recheck the age here too: processing pauses while another type is selected.
    return frameFresh && frameIsFresh(micros()) && headTrackerConfig()->devType == HEADTRACKER_DJI_SBUS;
}

static headTrackerVTable_t headTrackerDjiSbusVTable = {
    .process = headTrackerDjiSbusProcess,
    .getDeviceType = headTrackerDjiSbusGetDeviceType,
    .isReady = headTrackerDjiSbusIsReady,
    .isValid = headTrackerDjiSbusIsValid,
    .getPanPWM = NULL,
    .getTiltPWM = NULL,
    .getRollPWM = NULL,
    .getPan = NULL,
    .getTilt = NULL,
    .getRoll = NULL,
};

static headTrackerDevice_t headTrackerDjiSbusDevice = {
    .vTable = &headTrackerDjiSbusVTable,
    .pan = 0,
    .tilt = 0,
    .roll = 0,
    .expires = 0,
};

void djiSbusPrepareSerialConfig(void)
{
    serialConfig_t *cfg = serialConfigMutable();

    // A shared mask is invalid and validateAndFixConfig would reset every port,
    // RX and GPS included. Drop only the DJI_SBUS bit from such a port.
    // Nothing is ever added: a UART is used only when the user assigns it.
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        uint32_t mask = cfg->portConfigs[i].functionMask;
        if ((mask & FUNCTION_HEADTRACKER_SBUS) && (mask & ~FUNCTION_HEADTRACKER_SBUS)) {
            cfg->portConfigs[i].functionMask = mask & ~FUNCTION_HEADTRACKER_SBUS;
        }
    }
}

bool djiSbusIsPortSupported(serialPortIdentifier_e identifier)
{
    if (identifier < SERIAL_PORT_USART1 || identifier > SERIAL_PORT_USART8) {
        return false;
    }
#if defined(RP2350)
    // UART3/UART4 are PIO UARTs; their receiver does not handle 8E2 parity.
    if (identifier == SERIAL_PORT_USART3 || identifier == SERIAL_PORT_USART4) {
        return false;
    }
#endif
    return true;
}

void djiSbusHeadTrackerInit(void)
{
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_SBUS) {
        return;
    }

    const serialPortConfig_t *owned = findSerialPortConfig(FUNCTION_HEADTRACKER_SBUS);
    if (!owned || owned->functionMask != FUNCTION_HEADTRACKER_SBUS || !djiSbusIsPortSupported(owned->identifier)) {
        return;
    }
    const serialPortIdentifier_e identifier = owned->identifier;

    memset(&parser, 0, sizeof(parser));
    parser.gapUs = headTrackerConfig()->dji_sbus_fast ? (5u * 12u * 4u) : (10u * 12u * 4u);

    const portOptions_t options = SBUS_PORT_OPTIONS |
        (headTrackerConfig()->dji_sbus_inverted ? SERIAL_INVERTED : 0);
    const uint32_t baud = headTrackerConfig()->dji_sbus_fast ? SBUS_BAUDRATE_FAST : SBUS_BAUDRATE;

    serialPort_t *port = openSerialPort(identifier,
        FUNCTION_HEADTRACKER_SBUS,
        djiSbusDataReceive,
        &parser,
        baud,
        MODE_RX,
        options);

    if (!port) {
        return;
    }

    portOpen = true;
    frameFresh = false;
    haveFrame = false;
    sampleNeeded = true;
    lastFrameUs = 0;
    lastFlags = 0;
    memset(&lastChannels, 0, sizeof(lastChannels));
    headTrackerCommonSetDevice(&headTrackerDjiSbusDevice);
}

#endif
