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
    // rxIsReceivingSignal() drops at once on RX loss; the failsafe procedure
    // only starts after its delay, and flight channels can still be held valid.
    return rxIsReceivingSignal() && rxAreFlightChannelsValid() && !failsafeIsActive();
}

static bool rcChannelUsable(uint8_t oneBased)
{
    return oneBased > 0 && oneBased <= MAX_SUPPORTED_RC_CHANNEL_COUNT && oneBased <= rxRuntimeConfig.channelCount;
}

static int16_t readRcAxis(uint8_t oneBased)
{
    return rcChannelUsable(oneBased) ? mapRcToHeadTracker(rxGetChannelValue(oneBased - 1)) : 0;
}

static void headTrackerRchProcess(headTrackerDevice_t *dev, timeUs_t now) {
    UNUSED(now);
    if (headTrackerConfig()->devType != HEADTRACKER_DJI_RC || !headTrackerRchSignalOk()) {
        dev->pan = 0;
        dev->tilt = 0;
        dev->roll = 0;
        headTrackerRecenterHold();
        return;
    }

    const headTrackerConfig_t *cfg = headTrackerConfig();
    int16_t value[HEADTRACKER_AXIS_COUNT] = {
        [HEADTRACKER_AXIS_PAN]  = readRcAxis(cfg->dji_rc_yaw_channel),
        [HEADTRACKER_AXIS_TILT] = readRcAxis(cfg->dji_rc_pitch_channel),
        [HEADTRACKER_AXIS_ROLL] = readRcAxis(cfg->dji_rc_roll_channel),
    };
    const bool enabled[HEADTRACKER_AXIS_COUNT] = {
        [HEADTRACKER_AXIS_PAN]  = rcChannelUsable(cfg->dji_rc_yaw_channel),
        [HEADTRACKER_AXIS_TILT] = rcChannelUsable(cfg->dji_rc_pitch_channel),
        [HEADTRACKER_AXIS_ROLL] = rcChannelUsable(cfg->dji_rc_roll_channel),
    };

    // RX holds its last value between frames; every task tick counts as a sample.
    headTrackerRecenterApply(value, enabled, true);

    const int16_t pan = value[HEADTRACKER_AXIS_PAN];
    const int16_t tilt = value[HEADTRACKER_AXIS_TILT];
    const int16_t roll = value[HEADTRACKER_AXIS_ROLL];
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
