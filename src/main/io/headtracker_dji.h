#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/parameter_group.h"
#include "io/serial.h"

// DJI headtracker settings. A parameter group of its own, so that
// PG_HEADTRACKER_CONFIG keeps the layout and version of earlier releases and
// existing SERIAL/MSP headtracker settings survive a firmware upgrade.
// Values of headtracker_dji_sbus_baud, named as in the goggles menu.
typedef enum {
    DJI_SBUS_BAUD_STANDARD = 0,     // 100000
    DJI_SBUS_BAUD_FAST = 1,         // 200000
} djiSbusBaud_e;

typedef struct headTrackerDjiConfig_s {
    // 1-based channel, 0 = axis off. Shared by DJI_RC (receiver channel) and
    // DJI_SBUS (goggles SBUS channel); only one source is active at a time.
    // A channel the active source does not carry (above 16 on SBUS, above the
    // receiver's channel count on RC) turns the axis off.
    uint8_t pitch_channel;
    uint8_t yaw_channel;
    uint8_t roll_channel;
    uint8_t sbus_baud;              // djiSbusBaud_e
    bool sbus_inverted;             // as serialrx_inverted: OFF = standard (inverted) SBUS, ON = non-inverted signal
} headTrackerDjiConfig_t;

#ifdef USE_HEADTRACKER
PG_DECLARE(headTrackerDjiConfig_t, headTrackerDjiConfig);

void djiHeadTrackerInit(void);
// DJI SBUS (serial function 30) needs a hardware UART of its own that can receive 8E2.
bool djiSbusIsPortUsable(const serialPortConfig_t *port);
// Drops function 30 from a shared port, so validateAndFixConfig() does not reset
// every port. Never assigns a UART by itself.
void djiSbusPrepareSerialConfig(void);
#endif
