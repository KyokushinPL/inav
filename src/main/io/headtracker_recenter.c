#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_HEADTRACKER

#include "drivers/headtracker_common.h"
#include "fc/rc_modes.h"
#include "io/headtracker_recenter.h"

// Same function body as headtracker_dji_rc.c on feature/dji-rc-headtracker.
static int16_t wrapHeadTracker(int32_t value) {
    value -= HEADTRACKER_RANGE_MIN;
    value %= 4096;
    if (value < 0) value += 4096;
    value += HEADTRACKER_RANGE_MIN;
    return (int16_t)value;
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

    *pan = wrapHeadTracker((int32_t)*pan - offsetPan);
    *tilt = wrapHeadTracker((int32_t)*tilt - offsetTilt);
    *roll = wrapHeadTracker((int32_t)*roll - offsetRoll);
}

#endif
