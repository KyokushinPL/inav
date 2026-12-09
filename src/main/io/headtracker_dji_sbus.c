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
 * CLI. UART1 = 0. Port 255 keeps the serial function. A numbered port stays after
 * the Configurator rewrites serial masks:
 *   set headtracker_type = DJI_SBUS
 *   set headtracker_dji_sbus_port = 0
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
    sbusChannels_t channels;
} djiSbusParser_t;

static djiSbusParser_t parser;
static bool portOpen = false;
static bool frameFresh = false;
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

        headTrackerRecenterApply(&pan, &tilt, &roll);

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
    return frameFresh && headTrackerConfig()->devType == HEADTRACKER_DJI_SBUS;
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

    // A shared mask is invalid and validateAndFixConfig would reset every port.
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        uint32_t mask = cfg->portConfigs[i].functionMask;
        if ((mask & FUNCTION_HEADTRACKER_SBUS) && (mask & ~FUNCTION_HEADTRACKER_SBUS)) {
            cfg->portConfigs[i].functionMask = mask & ~FUNCTION_HEADTRACKER_SBUS;
        }
    }

    if (headTrackerConfig()->devType != HEADTRACKER_DJI_SBUS) {
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            cfg->portConfigs[i].functionMask &= ~FUNCTION_HEADTRACKER_SBUS;
        }
        return;
    }

    const uint8_t port = headTrackerConfig()->dji_sbus_port;
    if (port == 255 || port > SERIAL_PORT_USART8) {
        return;
    }

    serialPortConfig_t *portConfig = serialFindPortConfiguration((serialPortIdentifier_e)port);
    if (!portConfig) {
        return;
    }
    // Only an empty UART. GPS, RX and the other functions stay where they are,
    // and the bit is visible to PWM and I2C pin reservation.
    if (portConfig->functionMask == 0 || portConfig->functionMask == FUNCTION_HEADTRACKER_SBUS) {
        portConfig->functionMask = FUNCTION_HEADTRACKER_SBUS;
    }
}

void djiSbusHeadTrackerInit(void)
{
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_SBUS) {
        return;
    }

    serialPortIdentifier_e identifier = SERIAL_PORT_NONE;
    // 255 keeps the serial function. Any other value is the UART id (UART1 = 0)
    // and does not depend on a function bit the Configurator may drop.
    if (headTrackerConfig()->dji_sbus_port != 255) {
        identifier = (serialPortIdentifier_e)headTrackerConfig()->dji_sbus_port;
    } else {
        const serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_HEADTRACKER_SBUS);
        if (portConfig) {
            identifier = portConfig->identifier;
        }
    }
    if (identifier < SERIAL_PORT_USART1 || identifier > SERIAL_PORT_USART8) {
        return;
    }

    const serialPortConfig_t *owned = serialFindPortConfiguration(identifier);
    if (!owned || owned->functionMask != FUNCTION_HEADTRACKER_SBUS) {
        return;
    }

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
    lastFrameUs = 0;
    lastFlags = 0;
    memset(&lastChannels, 0, sizeof(lastChannels));
    headTrackerCommonSetDevice(&headTrackerDjiSbusDevice);
}

#endif
