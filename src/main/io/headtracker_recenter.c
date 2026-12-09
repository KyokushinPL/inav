#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_HEADTRACKER

#include "common/maths.h"
#include "drivers/headtracker_common.h"
#include "fc/rc_modes.h"
#include "io/headtracker_recenter.h"

#define HEADTRACKER_CIRCLE 4096

// 1000us and 2000us are the same point on the goggles' circle. The scaled
// sample therefore jumps between the two ends. Follow that jump as one step,
// then keep the result inside -2048..2047. Both sides of the new zero get the
// same travel, and the end holds instead of flipping to the other side.
typedef struct headTrackerAxis_s {
    int32_t position;
    int32_t zero;
    int16_t previous;
    bool started;
} headTrackerAxis_t;

static int16_t trackAxis(headTrackerAxis_t *axis, int16_t raw, bool setZero)
{
    // A pulse outside 1000..2000 us is not a new turn. Pull it to the end so
    // the circle step stays one count and a surface cannot slam the other way.
    raw = constrain(raw, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);

    if (!axis->started) {
        axis->position = raw;
        axis->previous = raw;
        axis->zero = 0;
        axis->started = true;
    } else {
        int32_t step = (int32_t)raw - axis->previous;
        if (step > (HEADTRACKER_CIRCLE / 2)) {
            step -= HEADTRACKER_CIRCLE;
        } else if (step < -(HEADTRACKER_CIRCLE / 2)) {
            step += HEADTRACKER_CIRCLE;
        }
        // 50 Hz task. One bad frame must not throw a surface across its travel.
        if (step > 256) {
            step = 256;
        } else if (step < -256) {
            step = -256;
        }
        axis->position += step;
        {
            int32_t accounted = (int32_t)axis->previous + step;
            if (accounted > HEADTRACKER_RANGE_MAX) {
                accounted -= HEADTRACKER_CIRCLE;
            } else if (accounted < HEADTRACKER_RANGE_MIN) {
                accounted += HEADTRACKER_CIRCLE;
            }
            axis->previous = (int16_t)accounted;
        }
    }

    if (setZero) {
        axis->zero = axis->position;
    }

    return (int16_t)constrain(axis->position - axis->zero, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
}

void headTrackerRecenterApply(int16_t *pan, int16_t *tilt, int16_t *roll)
{
    static headTrackerAxis_t panAxis, tiltAxis, rollAxis;
    static bool prevRecenter = false;

    // Trigger recenter on ANY state change of the mode
    const bool recenterNow = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
    const bool setZero = recenterNow != prevRecenter;
    prevRecenter = recenterNow;

    *pan = trackAxis(&panAxis, *pan, setZero);
    *tilt = trackAxis(&tiltAxis, *tilt, setZero);
    *roll = trackAxis(&rollAxis, *roll, setZero);
}

#endif
