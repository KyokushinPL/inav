#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_HEADTRACKER

#include "common/maths.h"
#include "drivers/headtracker_common.h"
#include "fc/rc_modes.h"
#include "io/headtracker_recenter.h"

// The incoming axis is linear. It can sit a little outside -2048..2047 because
// SBUS 880..2159us is scaled across 1000..2000us. Folding that tail with a
// 4096-step modulo flips the end of travel onto the opposite side.
// Keep the recenter point as the raw sample and only stop the output at the
// ends, so the zero does not move when the head reaches the stop.
static int16_t stopHeadTracker(int32_t value)
{
    return (int16_t)constrain(value, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
}

void headTrackerRecenterApply(int16_t *pan, int16_t *tilt, int16_t *roll)
{
    static int16_t offsetPan = 0, offsetTilt = 0, offsetRoll = 0;
    static bool prevRecenter = false;

    // Trigger recenter on ANY state change of the mode
    const bool recenterNow = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
    if (recenterNow != prevRecenter) {
        offsetPan = *pan;
        offsetTilt = *tilt;
        offsetRoll = *roll;
    }
    prevRecenter = recenterNow;

    *pan = stopHeadTracker((int32_t)*pan - offsetPan);
    *tilt = stopHeadTracker((int32_t)*tilt - offsetTilt);
    *roll = stopHeadTracker((int32_t)*roll - offsetRoll);
}

#endif
