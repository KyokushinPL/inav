#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include "platform.h"
#ifdef USE_HEADTRACKER
#include "build/build_config.h"
#include "build/debug.h"
#include "common/maths.h"
#include "common/utils.h"
#include "drivers/headtracker_common.h"
#include "drivers/time.h"
#include "fc/rc_modes.h"
#include "io/headtracker_dji_rc.h"
#include "rx/rx.h"

static bool isReady = false;
static int16_t offsetPan = 0, offsetTilt = 0, offsetRoll = 0;

static void headTrackerRchProcess(headTrackerDevice_t *dev, timeUs_t now);
static bool headTrackerRchIsValid(const headTrackerDevice_t *dev);

static headTrackerVTable_t headTrackerRchVTable = {
    .process = headTrackerRchProcess,
    .getDeviceType = headTrackerRchGetDeviceType,
    .isReady = headTrackerRchIsReady,
    .isValid = headTrackerRchIsValid,
    .getPanPWM = NULL, .getTiltPWM = NULL, .getRollPWM = NULL,
    .getPan = NULL, .getTilt = NULL, .getRoll = NULL,
};

static headTrackerDevice_t headTrackerRchDevice = {
    .vTable = &headTrackerRchVTable, .pan = 0, .tilt = 0, .roll = 0, .expires = 0,
};

static int16_t mapRcToHeadTracker(uint16_t rcValue) {
    return scaleRange(rcValue, PWM_RANGE_MIN, PWM_RANGE_MAX, HEADTRACKER_RANGE_MIN, HEADTRACKER_RANGE_MAX);
}

static int16_t wrapHeadTracker(int32_t value) {
    value -= HEADTRACKER_RANGE_MIN;
    value %= 4096;
    if (value < 0) value += 4096;
    value += HEADTRACKER_RANGE_MIN;
    return (int16_t)value;
}

static void headTrackerRchProcess(headTrackerDevice_t *dev, timeUs_t now) {
    UNUSED(now);
    const headTrackerConfig_t *cfg = headTrackerConfig();
    uint8_t pitchCh = cfg->dji_rc_pitch_channel;
    uint8_t yawCh = cfg->dji_rc_yaw_channel;
    uint8_t rollCh = cfg->dji_rc_roll_channel;

    int16_t pan = 0, tilt = 0, roll = 0;
    if (yawCh > 0 && yawCh <= MAX_SUPPORTED_RC_CHANNEL_COUNT)
        pan = mapRcToHeadTracker(rxGetChannelValue(yawCh - 1));
    if (pitchCh > 0 && pitchCh <= MAX_SUPPORTED_RC_CHANNEL_COUNT)
        tilt = mapRcToHeadTracker(rxGetChannelValue(pitchCh - 1));
    if (rollCh > 0 && rollCh <= MAX_SUPPORTED_RC_CHANNEL_COUNT)
        roll = mapRcToHeadTracker(rxGetChannelValue(rollCh - 1));

    // Trigger recenter on ANY state change of the mode
    static bool prevRecenter = false;
    bool recenterNow = IS_RC_MODE_ACTIVE(BOXHEADTRACKERRECENTER);
    if (recenterNow != prevRecenter) {
        offsetPan = pan;
        offsetTilt = tilt;
        offsetRoll = roll;
    }
    prevRecenter = recenterNow;

    pan = wrapHeadTracker((int32_t)pan - offsetPan);
    tilt = wrapHeadTracker((int32_t)tilt - offsetTilt);
    roll = wrapHeadTracker((int32_t)roll - offsetRoll);

    dev->pan = pan;
    dev->tilt = tilt;
    dev->roll = roll;

    DEBUG_SET(DEBUG_HEADTRACKING, 0, pan);
    DEBUG_SET(DEBUG_HEADTRACKING, 1, tilt);
    DEBUG_SET(DEBUG_HEADTRACKING, 2, roll);
}

headTrackerDevType_e headTrackerRchGetDeviceType(const headTrackerDevice_t *dev) {
    UNUSED(dev); return HEADTRACKER_DJI_RC;
}

bool headTrackerRchIsReady(const headTrackerDevice_t *dev) {
    UNUSED(dev); return isReady;
}

static bool headTrackerRchIsValid(const headTrackerDevice_t *dev) {
    UNUSED(dev);
    return true;
}

void djiRcHeadTrackerInit(void) {
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_RC) {
        return;
    }
    headTrackerCommonSetDevice(&headTrackerRchDevice);
    isReady = true;
}
#endif
