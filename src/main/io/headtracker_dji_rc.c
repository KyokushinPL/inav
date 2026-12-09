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
#include "io/headtracker_dji_rc.h"
#include "io/headtracker_recenter.h"
#include "rx/rx.h"
#include "flight/failsafe.h"

static bool isReady = false;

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

static bool headTrackerRchSignalOk(void)
{
    return rxAreFlightChannelsValid() && !failsafeIsActive();
}

static void headTrackerRchProcess(headTrackerDevice_t *dev, timeUs_t now) {
    UNUSED(now);
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_RC || !headTrackerRchSignalOk()) {
        dev->pan = 0;
        dev->tilt = 0;
        dev->roll = 0;
        return;
    }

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

    headTrackerRecenterApply(&pan, &tilt, &roll);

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
    return isReady
        && headTrackerConfig()->devType == HEADTRACKER_DJI_RC
        && headTrackerRchSignalOk();
}

void djiRcHeadTrackerInit(void) {
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_RC) {
        return;
    }
    headTrackerCommonSetDevice(&headTrackerRchDevice);
    isReady = true;
}
#endif
