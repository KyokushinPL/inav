#pragma once

#include <stdint.h>

// Recenter trigger matches feature/dji-rc-headtracker: any edge stores the current angle.
// The 1000/2000 step is unwrapped first, so both sides of that zero have the same travel.
// DJI_RC and DJI_SBUS both call it.
void headTrackerRecenterApply(int16_t *pan, int16_t *tilt, int16_t *roll);
