#pragma once

#include <stdint.h>

// Recenter trigger matches feature/dji-rc-headtracker: any edge stores the raw angle.
// The output is not wrapped. Past either end it stays there, and the stored zero does not move.
// DJI_RC and DJI_SBUS both call it.
void headTrackerRecenterApply(int16_t *pan, int16_t *tilt, int16_t *roll);
