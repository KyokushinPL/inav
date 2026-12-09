#pragma once

#include <stdbool.h>
#include <stdint.h>

// Axis order used by the DJI backends.
#define HEADTRACKER_AXIS_PAN   0
#define HEADTRACKER_AXIS_TILT  1
#define HEADTRACKER_AXIS_ROLL  2
#define HEADTRACKER_AXIS_COUNT 3

// Any edge of HEADTRACKER RECENTER stores the current measured angle as zero.
// The 1000/2000 us step is unwrapped first, so both sides of that zero have the
// same travel. Output starts at neutral and moves at most one limited step per
// new sample (newSample = false holds it). A disabled axis is exactly 0.
// DJI_RC and DJI_SBUS both call it.
void headTrackerRecenterApply(int16_t value[HEADTRACKER_AXIS_COUNT], const bool enabled[HEADTRACKER_AXIS_COUNT], bool newSample);

// Call while the backend publishes neutral (signal lost, failsafe, timeout).
void headTrackerRecenterHold(void);
