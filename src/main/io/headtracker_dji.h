#pragma once

#include "io/serial.h"

#ifdef USE_HEADTRACKER
void djiHeadTrackerInit(void);
// DJI SBUS (serial function 30) needs a hardware UART of its own that can receive 8E2.
bool djiSbusIsPortUsable(const serialPortConfig_t *port);
// Drops function 30 from a shared port, so validateAndFixConfig() does not reset
// every port. Never assigns a UART by itself.
void djiSbusPrepareSerialConfig(void);
#endif
