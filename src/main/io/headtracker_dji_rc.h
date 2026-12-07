#pragma once
#include "drivers/headtracker_common.h"
void djiRcHeadTrackerInit(void);
headTrackerDevType_e headTrackerRchGetDeviceType(const headTrackerDevice_t *headTrackerDevice);
bool headTrackerRchIsReady(const headTrackerDevice_t *headTrackerDevice);
