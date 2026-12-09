#pragma once

#include <stdint.h>

// Recenter from feature/dji-rc-headtracker.
// Replace headTrackerRecenterApply() when that branch changes.
// DJI_RC and DJI_SBUS both call it, so there is one copy to swap.
void headTrackerRecenterApply(int16_t *pan, int16_t *tilt, int16_t *roll);
