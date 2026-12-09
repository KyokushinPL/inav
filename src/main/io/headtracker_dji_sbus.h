#pragma once

#include "drivers/headtracker_common.h"
#include "io/serial.h"

#if defined(USE_HEADTRACKER) && defined(USE_HEADTRACKER_DJI_SBUS)

void djiSbusHeadTrackerInit(void);

// Drop DJI_SBUS off any shared port so an illegal mix cannot wipe the serial
// configuration. Never assigns a UART by itself.
void djiSbusPrepareSerialConfig(void);

// Hardware UART that can receive 8E2 SBUS.
bool djiSbusIsPortSupported(serialPortIdentifier_e identifier);

#endif
