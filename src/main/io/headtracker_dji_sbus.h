#pragma once

#include "drivers/headtracker_common.h"

#if defined(USE_HEADTRACKER) && defined(USE_HEADTRACKER_DJI_SBUS)

void djiSbusHeadTrackerInit(void);

#endif
