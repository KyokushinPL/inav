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

/*
 * Video link monitor.
 *
 * Decides whether the pilot's video link (air unit -> goggles) is up, so that
 * failsafe can treat video loss exactly like RC link loss.
 *
 * Sources:
 *  - MSP2_COMMON_SET_VIDEO_LINK_STATUS pushed by the goggles (e.g. HDZero via
 *    the ELRS backpack and the RC link) or by the air unit / ground station.
 *  - Air unit liveness: the MSP DisplayPort air unit (DJI O3/O4, HDZero VTX,
 *    Walksnail) polls the FC continuously; silence means the air unit is gone.
 *
 * A source is only used once it has been seen since boot, so a craft without
 * the hardware never triggers.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"

#define VIDEO_LINK_STATUS_VERSION           1
#define VIDEO_LINK_STATUS_FLAG_LINK_UP      (1 << 0)
#define VIDEO_LINK_STATUS_FLAG_RECORDING    (1 << 1)
#define VIDEO_LINK_LQ_UNKNOWN               255

// Pushed status must be refreshed at least this often, or the link counts as lost
#define VIDEO_LINK_STATUS_TIMEOUT_MS        1000
// Air unit must poll at least this often, or it counts as lost
#define VIDEO_LINK_AIR_UNIT_TIMEOUT_MS      1000

typedef enum {
    VIDEO_LINK_SOURCE_AIR_UNIT = 0,
    VIDEO_LINK_SOURCE_GOGGLE,
    VIDEO_LINK_SOURCE_GROUND_STATION,
    VIDEO_LINK_SOURCE_COUNT
} videoLinkSource_e;

typedef enum {
    VIDEO_LINK_FAILSAFE_OFF = 0,
    VIDEO_LINK_FAILSAFE_ON,             // use every source that has been seen
    VIDEO_LINK_FAILSAFE_STATUS_ONLY,    // only pushed link status messages
    VIDEO_LINK_FAILSAFE_AIR_UNIT_ONLY,  // only air unit liveness
} videoLinkFailsafeMode_e;

typedef enum {
    VIDEO_LINK_CAUSE_NONE = 0,
    VIDEO_LINK_CAUSE_STATUS_DOWN,       // a source reported the link down or LQ below minimum
    VIDEO_LINK_CAUSE_STATUS_TIMEOUT,    // a source stopped reporting
    VIDEO_LINK_CAUSE_AIR_UNIT_LOST,     // the air unit stopped polling
} videoLinkCause_e;

typedef struct videoLinkStatus_s {
    uint8_t flags;
    uint8_t linkQuality;    // 0..100 %, VIDEO_LINK_LQ_UNKNOWN if unknown
    uint8_t rssiDbm;        // negated dBm, 0 if unknown
} videoLinkStatus_t;

// Called from MSP handling
void videoLinkOnStatusMessage(videoLinkSource_e source, const videoLinkStatus_t *status);
// Called for every MSP command received from the MSP DisplayPort air unit
void videoLinkOnAirUnitRequest(uint16_t cmd);

// Called periodically (from failsafe update)
void videoLinkUpdate(timeMs_t currentTimeMs);

// True if the video link is up, or if video link monitoring is disabled / has no source
bool videoLinkIsUp(void);
// True if a video link source has been seen and monitoring is enabled
bool videoLinkIsMonitoring(void);
videoLinkCause_e videoLinkGetCause(void);
uint8_t videoLinkGetLinkQuality(void);

// Air unit polling statistics (bench testing aid, see DEBUG_VIDEO_LINK and the CLI "vtxpoll" command)
#define VIDEO_LINK_POLL_CMD_SLOTS 256   // MSP command ids 0..255
#define VIDEO_LINK_POLL_V2_SLOTS  8     // distinct MSPv2-only ids (> 255) tracked per window
uint8_t videoLinkPollCountLastWindow(uint8_t cmd);
bool videoLinkPollSeenEver(uint8_t cmd);
uint8_t videoLinkPollV2LastWindow(uint8_t index, uint16_t *cmd);
uint32_t videoLinkPollRequestsLastWindow(void);
timeMs_t videoLinkAirUnitLastSeenMs(void);
bool videoLinkAirUnitSeen(void);
