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
 * Servo mixer and GIMBAL HEADTRACKER both read those values. Recenter is the
 * DJI_RC path: any edge of HEADTRACKER RECENTER stores the angle, then the
 * difference wraps on the same -2048..2047 circle.
 *
 * CLI (port id is the same as `serial`: UART1 = 0, UART2 = 1, ...):
 *   serial 5 +30
 *   set headtracker_type = DJI_SBUS
 *   set headtracker_dji_sbus_pitch_channel = 14
 *   set headtracker_dji_sbus_yaw_channel = 15
 *   set headtracker_dji_sbus_roll_channel = 16
 *   set headtracker_dji_sbus_fast = ON
 *   set headtracker_dji_sbus_inverted = ON
 *   save
 *
 * +30 is FUNCTION_HEADTRACKER_SBUS. Bit 28 is reserved for the MassZero
 * camera and bit 29 is ESC_SRXL2, so this is not a free-form UART number.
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

#include "fc/rc_modes.h"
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
    sbusChannels_t channels;
} djiSbusParser_t;

static djiSbusParser_t parser;
static bool portOpen = false;
static bool frameFresh = false;
static timeUs_t lastFrameUs = 0;
static sbusChannels_t lastChannels;
static uint8_t lastFlags = 0;
static int16_t offsetPan = 0;
static int16_t offsetTilt = 0;
static int16_t offsetRoll = 0;
static bool prevRecenter = false;

// Copied from headtracker_dji_rc.c. Recenter must wrap, not clamp.
static int16_t wrapHeadTracker(int32_t value) {
    value -= HEADTRACKER_RANGE_MIN;
    value %= 4096;
    if (value < 0) value += 4096;
    value += HEADTRACKER_RANGE_MIN;
    return (int16_t)value;
}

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

static int16_t mapAxis(const sbusChannels_t *channels, uint8_t oneBased)
{
    if (oneBased < 1 || oneBased > 16) {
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
            sbus->frameDone = true;
            break;

        case DJI_SBUS_WAIT_SYNC:
            break;
    }
}

static void headTrackerDjiSbusProcess(headTrackerDevice_t *dev, timeUs_t now)
{
    if (parser.frameDone) {
        sbusChannels_t channels;
        memcpy(&channels, (const void *)&parser.channels, sizeof(channels));
        parser.frameDone = false;
        lastFrameUs = now;
        lastFlags = channels.flags;
        // Signal-loss only means "repeated frame". Goggles still carry the angle.
        // Failsafe is the bit that must drop tracking.
        if ((lastFlags & SBUS_FLAG_FAILSAFE_ACTIVE) == 0) {
            lastChannels = channels;
        }
    }

    const bool fresh = lastFrameUs != 0 && cmpTimeUs(now, lastFrameUs) <= DJI_SBUS_TIMEOUT_US;
    const bool failed = (lastFlags & SBUS_FLAG_FAILSAFE_ACTIVE) != 0;

    if (!fresh || failed) {
        dev->pan = 0;
        dev->tilt = 0;
        dev->roll = 0;
        frameFresh = false;
    } else {
        const headTrackerConfig_t *cfg = headTrackerConfig();
        int16_t pan = mapAxis(&lastChannels, cfg->dji_sbus_yaw_channel);
        int16_t tilt = mapAxis(&lastChannels, cfg->dji_sbus_pitch_channel);
        int16_t roll = mapAxis(&lastChannels, cfg->dji_sbus_roll_channel);

        // Trigger recenter on ANY state change of the mode
        const bool recenterNow = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
        if (recenterNow != prevRecenter) {
            offsetPan = pan;
            offsetTilt = tilt;
            offsetRoll = roll;
        }
        prevRecenter = recenterNow;

        pan = wrapHeadTracker((int32_t)pan - offsetPan);
        tilt = wrapHeadTracker((int32_t)tilt - offsetTilt);
        roll = wrapHeadTracker((int32_t)roll - offsetRoll);

        dev->pan = pan;
        dev->tilt = tilt;
        dev->roll = roll;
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
    return frameFresh;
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

void djiSbusHeadTrackerInit(void)
{
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_SBUS) {
        return;
    }

    const serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_HEADTRACKER_SBUS);
    if (!portConfig || portConfig->identifier > SERIAL_PORT_USART8) {
        return;
    }

    memset(&parser, 0, sizeof(parser));
    parser.gapUs = headTrackerConfig()->dji_sbus_fast ? (5u * 12u * 4u) : (10u * 12u * 4u);

    const portOptions_t options = SBUS_PORT_OPTIONS |
        (headTrackerConfig()->dji_sbus_inverted ? SERIAL_INVERTED : 0);
    const uint32_t baud = headTrackerConfig()->dji_sbus_fast ? SBUS_BAUDRATE_FAST : SBUS_BAUDRATE;

    serialPort_t *port = openSerialPort(portConfig->identifier,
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
    lastFrameUs = 0;
    lastFlags = 0;
    memset(&lastChannels, 0, sizeof(lastChannels));
    offsetPan = 0;
    offsetTilt = 0;
    offsetRoll = 0;
    prevRecenter = false;
    headTrackerCommonSetDevice(&headTrackerDjiSbusDevice);
}

#endif
