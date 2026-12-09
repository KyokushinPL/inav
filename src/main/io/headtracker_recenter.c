#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_HEADTRACKER

#include "common/maths.h"
#include "drivers/headtracker_common.h"
#include "fc/rc_modes.h"
#include "io/headtracker_recenter.h"

#define HEADTRACKER_CIRCLE 4096
// Largest output change per received sample. 50 Hz task: full travel in about 0.3 s.
#define HEADTRACKER_MAX_STEP 256
// Keeps the unwrapped angle far from int32 overflow. Output is clamped anyway.
#define HEADTRACKER_ANGLE_LIMIT (HEADTRACKER_CIRCLE * 16)

// The goggles' angle is a circle: 1000 us and 2000 us are the same point, so
// the scaled sample jumps between the two ends. The measured angle follows that
// jump as one step (shortest way round). On an ordinary RC channel the same rule
// turns a full-range jump into a 1-count step, so the output holds at its end
// instead of crossing the whole travel.
//
// The measured angle and the published output are kept apart:
//  - angle:  unwrapped measurement, also the recenter reference
//  - output: what servos and gimbal see. Starts at neutral and moves at most
//            HEADTRACKER_MAX_STEP per new sample, never on a held sample.
typedef struct headTrackerAxis_s {
    int32_t angle;
    int32_t zero;
    int16_t previousRaw;
    int16_t output;
    bool started;
} headTrackerAxis_t;

static headTrackerAxis_t axes[HEADTRACKER_AXIS_COUNT];
static bool prevRecenter = false;

static int16_t trackAxis(headTrackerAxis_t *axis, int16_t raw, bool enabled, bool newSample, bool setZero)
{
    if (!enabled) {
        // A switched-off axis is exactly neutral and starts fresh when switched on again.
        axis->started = false;
        axis->output = 0;
        return 0;
    }

    // A pulse outside 1000..2000 us is not a new turn.
    raw = constrain(raw, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);

    if (!axis->started) {
        if (!newSample) {
            return axis->output;
        }
        axis->angle = raw;
        axis->previousRaw = raw;
        axis->zero = 0;
        axis->output = 0;
        axis->started = true;
    } else if (newSample) {
        int32_t step = (int32_t)raw - axis->previousRaw;
        if (step > (HEADTRACKER_CIRCLE / 2)) {
            step -= HEADTRACKER_CIRCLE;
        } else if (step < -(HEADTRACKER_CIRCLE / 2)) {
            step += HEADTRACKER_CIRCLE;
        }
        axis->angle = constrain(axis->angle + step, -HEADTRACKER_ANGLE_LIMIT, HEADTRACKER_ANGLE_LIMIT);
        axis->previousRaw = raw;
    }

    if (setZero) {
        // The measured angle, not the rate-limited output, so nothing drifts afterwards.
        axis->zero = axis->angle;
    }

    if (newSample) {
        const int32_t target = constrain(axis->angle - axis->zero, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
        const int32_t move = constrain(target - axis->output, -HEADTRACKER_MAX_STEP, HEADTRACKER_MAX_STEP);
        axis->output = (int16_t)constrain(axis->output + move, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
    }

    return axis->output;
}

void headTrackerRecenterApply(int16_t value[HEADTRACKER_AXIS_COUNT], const bool enabled[HEADTRACKER_AXIS_COUNT], bool newSample)
{
    // Any edge of the mode stores the current angle as the new zero.
    const bool recenterNow = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
    const bool setZero = recenterNow != prevRecenter;
    prevRecenter = recenterNow;

    for (int i = 0; i < HEADTRACKER_AXIS_COUNT; i++) {
        value[i] = trackAxis(&axes[i], value[i], enabled[i], newSample, setZero);
    }
}

void headTrackerRecenterHold(void)
{
    // Tracking is paused and the backend publishes neutral. Keep the zero and
    // the angle, and restart the output from neutral so nothing jumps on resume.
    for (int i = 0; i < HEADTRACKER_AXIS_COUNT; i++) {
        axes[i].output = 0;
    }
}

#endif
