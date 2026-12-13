/*
 * This file is part of INAV.
 *
 * INAV is free software. You can redistribute this software
 * and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * INAV is distributed in the hope that they will be
 * useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/debug.h"

#include "drivers/time.h"

#include "flight/failsafe.h"

#include "io/video_link.h"

#define VIDEO_LINK_POLL_WINDOW_MS   1000

typedef struct {
    bool seen;
    timeMs_t lastMs;
    videoLinkStatus_t status;
} videoLinkSourceState_t;

static videoLinkSourceState_t sources[VIDEO_LINK_SOURCE_COUNT];

static bool airUnitSeen;
static timeMs_t airUnitLastMs;

static bool videoUp = true;
static videoLinkCause_e videoCause = VIDEO_LINK_CAUSE_NONE;
static videoLinkCause_e rawCause = VIDEO_LINK_CAUSE_NONE;
static timeMs_t lastRawUpMs;
static timeMs_t lastRawDownMs;

// Air unit polling statistics
static uint16_t pollCountCurrent[VIDEO_LINK_POLL_CMD_SLOTS];
static uint16_t pollCountLast[VIDEO_LINK_POLL_CMD_SLOTS];
static uint32_t pollCountTotal[VIDEO_LINK_POLL_CMD_SLOTS];
static uint32_t pollV2Total;
static uint32_t pollRequestsLast;
static timeMs_t pollWindowStartMs;

void videoLinkOnStatusMessage(videoLinkSource_e source, const videoLinkStatus_t *status)
{
    if (source >= VIDEO_LINK_SOURCE_COUNT || status == NULL) {
        return;
    }

    sources[source].seen = true;
    sources[source].lastMs = millis();
    sources[source].status = *status;
}

void videoLinkOnAirUnitRequest(uint16_t cmd)
{
    airUnitSeen = true;
    airUnitLastMs = millis();

    uint8_t slot = 0;
    if (cmd < VIDEO_LINK_POLL_CMD_SLOTS) {
        slot = cmd;
    } else {
        pollV2Total++;
    }

    if (pollCountCurrent[slot] < UINT16_MAX) {
        pollCountCurrent[slot]++;
    }
    pollCountTotal[slot]++;
}

static void videoLinkUpdatePollStats(timeMs_t currentTimeMs)
{
    if ((currentTimeMs - pollWindowStartMs) < VIDEO_LINK_POLL_WINDOW_MS) {
        return;
    }
    pollWindowStartMs = currentTimeMs;

    memcpy(pollCountLast, pollCountCurrent, sizeof(pollCountLast));
    memset(pollCountCurrent, 0, sizeof(pollCountCurrent));

    // Summarise the window for the blackbox / configurator debug view:
    // [0] requests in last 1 s window
    // [1] distinct command ids in last window
    // [2] fingerprint of the set of polled command ids (changes when the set changes)
    // [3] ms since last air unit request (refreshed every update, see below)
    // [4..7] four most polled commands as (cmd << 16) | count
    uint32_t total = 0;
    uint32_t distinct = 0;
    uint32_t fingerprint = 2166136261u; // FNV-1a over polled command ids
    uint16_t topCmd[4] = { 0, 0, 0, 0 };
    uint16_t topCount[4] = { 0, 0, 0, 0 };

    for (unsigned cmd = 0; cmd < VIDEO_LINK_POLL_CMD_SLOTS; cmd++) {
        const uint16_t count = pollCountLast[cmd];
        if (count == 0) {
            continue;
        }
        total += count;
        distinct++;
        fingerprint = (fingerprint ^ cmd) * 16777619u;

        for (int i = 0; i < 4; i++) {
            if (count > topCount[i]) {
                for (int j = 3; j > i; j--) {
                    topCount[j] = topCount[j - 1];
                    topCmd[j] = topCmd[j - 1];
                }
                topCount[i] = count;
                topCmd[i] = cmd;
                break;
            }
        }
    }
    pollRequestsLast = total;

    DEBUG_SET(DEBUG_VIDEO_LINK, 0, total);
    DEBUG_SET(DEBUG_VIDEO_LINK, 1, distinct);
    DEBUG_SET(DEBUG_VIDEO_LINK, 2, (int32_t)fingerprint);
    for (int i = 0; i < 4; i++) {
        DEBUG_SET(DEBUG_VIDEO_LINK, 4 + i, ((int32_t)topCmd[i] << 16) | topCount[i]);
    }
}

static bool videoLinkStatusSourcesAllowed(videoLinkFailsafeMode_e mode)
{
    return mode == VIDEO_LINK_FAILSAFE_ON || mode == VIDEO_LINK_FAILSAFE_STATUS_ONLY;
}

static bool videoLinkAirUnitSourceAllowed(videoLinkFailsafeMode_e mode)
{
    return mode == VIDEO_LINK_FAILSAFE_ON || mode == VIDEO_LINK_FAILSAFE_AIR_UNIT_ONLY;
}

bool videoLinkIsMonitoring(void)
{
    const videoLinkFailsafeMode_e mode = failsafeConfig()->failsafe_video_link;

    // Explicitly selected sources are always monitored, even before they first report
    if (mode == VIDEO_LINK_FAILSAFE_STATUS_ONLY || mode == VIDEO_LINK_FAILSAFE_AIR_UNIT_ONLY) {
        return true;
    }

    if (videoLinkAirUnitSourceAllowed(mode) && airUnitSeen) {
        return true;
    }

    if (videoLinkStatusSourcesAllowed(mode)) {
        for (int i = 0; i < VIDEO_LINK_SOURCE_COUNT; i++) {
            if (sources[i].seen) {
                return true;
            }
        }
    }

    return false;
}

static bool videoLinkRawIsUp(const timeMs_t currentTimeMs, videoLinkCause_e *cause)
{
    const videoLinkFailsafeMode_e mode = failsafeConfig()->failsafe_video_link;
    const uint8_t minLq = failsafeConfig()->failsafe_video_min_lq;

    if (videoLinkStatusSourcesAllowed(mode)) {
        bool anySeen = false;
        for (int i = 0; i < VIDEO_LINK_SOURCE_COUNT; i++) {
            anySeen |= sources[i].seen;
        }
        // An explicitly selected source must report before the link counts as up (blocks arming until it does)
        if (mode == VIDEO_LINK_FAILSAFE_STATUS_ONLY && !anySeen) {
            *cause = VIDEO_LINK_CAUSE_STATUS_TIMEOUT;
            return false;
        }

        for (int i = 0; i < VIDEO_LINK_SOURCE_COUNT; i++) {
            const videoLinkSourceState_t *src = &sources[i];
            if (!src->seen) {
                continue;
            }

            if ((currentTimeMs - src->lastMs) > VIDEO_LINK_STATUS_TIMEOUT_MS) {
                *cause = VIDEO_LINK_CAUSE_STATUS_TIMEOUT;
                return false;
            }

            if (!(src->status.flags & VIDEO_LINK_STATUS_FLAG_LINK_UP)) {
                *cause = VIDEO_LINK_CAUSE_STATUS_DOWN;
                return false;
            }

            if (minLq > 0 && src->status.linkQuality != VIDEO_LINK_LQ_UNKNOWN && src->status.linkQuality < minLq) {
                *cause = VIDEO_LINK_CAUSE_STATUS_DOWN;
                return false;
            }
        }
    }

    if (videoLinkAirUnitSourceAllowed(mode) && (airUnitSeen || mode == VIDEO_LINK_FAILSAFE_AIR_UNIT_ONLY)) {
        if (!airUnitSeen || (currentTimeMs - airUnitLastMs) > VIDEO_LINK_AIR_UNIT_TIMEOUT_MS) {
            *cause = VIDEO_LINK_CAUSE_AIR_UNIT_LOST;
            return false;
        }
    }

    *cause = VIDEO_LINK_CAUSE_NONE;
    return true;
}

void videoLinkUpdate(timeMs_t currentTimeMs)
{
    static bool initialized = false;
    if (!initialized) {
        // Start the loss guard from the first update, not from boot
        lastRawUpMs = currentTimeMs;
        initialized = true;
    }

    videoLinkUpdatePollStats(currentTimeMs);
    DEBUG_SET(DEBUG_VIDEO_LINK, 3, airUnitSeen ? (int32_t)(currentTimeMs - airUnitLastMs) : -1);

    if (failsafeConfig()->failsafe_video_link == VIDEO_LINK_FAILSAFE_OFF) {
        videoUp = true;
        videoCause = VIDEO_LINK_CAUSE_NONE;
        lastRawUpMs = currentTimeMs;
        return;
    }

    videoLinkCause_e cause;
    const bool rawUp = videoLinkRawIsUp(currentTimeMs, &cause);

    if (rawUp) {
        lastRawUpMs = currentTimeMs;
    } else {
        lastRawDownMs = currentTimeMs;
        rawCause = cause;
    }

    if (videoUp) {
        // Loss must persist for failsafe_video_delay before it counts
        if (!rawUp && (currentTimeMs - lastRawUpMs) >= (timeMs_t)failsafeConfig()->failsafe_video_delay * MILLIS_PER_TENTH_SECOND) {
            videoUp = false;
            videoCause = rawCause;
        }
    } else {
        // Recovery uses the same delay as RX link recovery
        if (rawUp && (currentTimeMs - lastRawDownMs) >= (timeMs_t)failsafeConfig()->failsafe_recovery_delay * MILLIS_PER_TENTH_SECOND) {
            videoUp = true;
            videoCause = VIDEO_LINK_CAUSE_NONE;
        }
    }
}

bool videoLinkIsUp(void)
{
    return videoUp;
}

videoLinkCause_e videoLinkGetCause(void)
{
    return videoCause;
}

uint8_t videoLinkGetLinkQuality(void)
{
    uint8_t lq = VIDEO_LINK_LQ_UNKNOWN;
    for (int i = 0; i < VIDEO_LINK_SOURCE_COUNT; i++) {
        if (sources[i].seen && sources[i].status.linkQuality != VIDEO_LINK_LQ_UNKNOWN) {
            if (lq == VIDEO_LINK_LQ_UNKNOWN || sources[i].status.linkQuality < lq) {
                lq = sources[i].status.linkQuality;
            }
        }
    }
    return lq;
}

uint16_t videoLinkPollCountLastWindow(uint8_t slot)
{
    return pollCountLast[slot];
}

uint32_t videoLinkPollCountTotal(uint8_t slot)
{
    return pollCountTotal[slot];
}

uint32_t videoLinkPollRequestsLastWindow(void)
{
    return pollRequestsLast;
}

uint32_t videoLinkPollV2RequestsTotal(void)
{
    return pollV2Total;
}

timeMs_t videoLinkAirUnitLastSeenMs(void)
{
    return airUnitLastMs;
}

bool videoLinkAirUnitSeen(void)
{
    return airUnitSeen;
}
