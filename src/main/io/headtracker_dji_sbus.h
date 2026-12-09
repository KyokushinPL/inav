#pragma once

#include "drivers/headtracker_common.h"

#if defined(USE_HEADTRACKER) && defined(USE_HEADTRACKER_DJI_SBUS)

void djiSbusHeadTrackerInit(void);

// Drop DJI_SBUS off any shared port so an illegal mix cannot wipe the serial
// configuration, and claim a free UART named by headtracker_dji_sbus_port
// before PWM and I2C allocation.
void djiSbusPrepareSerialConfig(void);

#endif
