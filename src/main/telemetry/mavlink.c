/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * telemetry_mavlink.c
 *
 * Author: Konstantin Sharlaimov
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if defined(USE_TELEMETRY_MAVLINK)

#include "common/maths.h"
#include "common/axis.h"
#include "common/color.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/feature.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/motor.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/flight_plan_nav.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/position.h"

#include "io/serial.h"
#include "io/serial_feature_map.h"
#include "io/gimbal.h"
#include "io/gps.h"
#include "io/ledstrip.h"

#include "rx/rx.h"
#include "rx/mavlink.h"

#include "sensors/sensors.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/barometer.h"
#include "sensors/boardalignment.h"
#include "sensors/battery.h"

#include "telemetry/telemetry.h"
#ifdef USE_ARIES_MAVLINK_GROUND_LOG
#include "platform/pwm_motor_aries.h"
#endif

// mavlink library uses unnamed unions that causes GCC to complain if -Wpedantic is used
// until this is resolved in mavlink library - ignore -Wpedantic for mavlink code.
// Included before telemetry/mavlink.h so its forward-typedef of mavlink_message_t
// yields to the real (identical) one rather than clashing.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

#include "telemetry/mavlink.h"
#if ENABLE_TELEMETRY_MAVLINK_MISSION
#include "telemetry/mavlink_mission.h"
#endif
#if ENABLE_TELEMETRY_MAVLINK_LOG
#include "telemetry/mavlink_log.h"
#endif

#include "build/debug.h"
#include "build/version.h"

#define TELEMETRY_MAVLINK_INITIAL_PORT_MODE MODE_RXTX
#define TELEMETRY_MAVLINK_MAXRATE 50
#define TELEMETRY_MAVLINK_DELAY ((1000 * 1000) / TELEMETRY_MAVLINK_MAXRATE)

#define MAVLINK_SYSTEM_ID 1
#define MAVLINK_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1
extern uint16_t rssi; // FIXME dependency on mw.c

static serialPort_t *mavlinkPort = NULL;
static serialPortIdentifier_e telemetryPort = SERIAL_PORT_NONE;

static bool mavlinkTelemetryEnabled =  false;
static portSharing_e mavlinkPortSharing;
static uint32_t lastMavlinkMessageTime = 0;
static armingDisableFlags_e lastArmingDisableFlags = 0;

static mavlink_message_t mavRxMsg;
static mavlink_status_t mavRxStatus;
static bool mavlinkPortOwned = false;

// Betaflight-specific MAVLink custom_mode values. Stable enumeration emitted in
// HEARTBEAT.custom_mode and advertised via AVAILABLE_MODES; consumed in T3 by
// MAV_CMD_DO_SET_MODE handling.
typedef enum {
    BF_MAV_MODE_ACRO = 0,
    BF_MAV_MODE_ANGLE,
    BF_MAV_MODE_HORIZON,
    BF_MAV_MODE_ALT_HOLD,
    BF_MAV_MODE_POS_HOLD,
    BF_MAV_MODE_AUTOPILOT,
    BF_MAV_MODE_RTL,
    BF_MAV_MODE_FAILSAFE,
    BF_MAV_MODE_COUNT,
} bfMavMode_e;

typedef struct {
    const char *name;
    uint8_t standardMode;
    uint32_t properties;
} bfMavModeDescriptor_t;

static const bfMavModeDescriptor_t bfMavModeDescriptors[BF_MAV_MODE_COUNT] = {
    [BF_MAV_MODE_ACRO]      = { "Acro",      MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_ANGLE]     = { "Angle",     MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_HORIZON]   = { "Horizon",   MAV_STANDARD_MODE_NON_STANDARD,  0 },
    [BF_MAV_MODE_ALT_HOLD]  = { "Alt Hold",  MAV_STANDARD_MODE_ALTITUDE_HOLD, 0 },
    [BF_MAV_MODE_POS_HOLD]  = { "Pos Hold",  MAV_STANDARD_MODE_POSITION_HOLD, 0 },
    [BF_MAV_MODE_AUTOPILOT] = { "Autopilot", MAV_STANDARD_MODE_MISSION,       0 },
    [BF_MAV_MODE_RTL]       = { "RTL",       MAV_STANDARD_MODE_SAFE_RECOVERY, 0 },
    [BF_MAV_MODE_FAILSAFE]  = { "Failsafe",  MAV_STANDARD_MODE_SAFE_RECOVERY, MAV_MODE_PROPERTY_NOT_USER_SELECTABLE },
};

static mavlink_message_t mavMsg;
static uint8_t mavBuffer[MAVLINK_MAX_PACKET_LEN];

#define MAVLINK_TX_QUEUE_SIZE       512U
#define MAVLINK_TX_URGENT_RESERVE   160U

typedef struct mavlinkCmdDedupe_s {
    bool valid;
    uint8_t sysid;
    uint8_t compid;
    uint8_t confirmation;
    uint8_t result;
    uint16_t command;
    float param1;
    float param2;
} mavlinkCmdDedupe_t;

static uint8_t mavTxQueue[MAVLINK_TX_QUEUE_SIZE];
static uint16_t mavTxQueueHead = 0;
static uint16_t mavTxQueueTail = 0;
static uint16_t nextTelemetryIndex = 0;
static bool lastTelemetrySendOk = true;
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
static mavlinkCmdDedupe_t lastExecutedCmd;
#endif

static uint16_t mavTxQueueUsed(void)
{
    return (uint16_t)((mavTxQueueHead - mavTxQueueTail) & (MAVLINK_TX_QUEUE_SIZE - 1U));
}

static uint16_t mavTxQueueFree(void)
{
    return (uint16_t)((MAVLINK_TX_QUEUE_SIZE - 1U) - mavTxQueueUsed());
}

static void mavTxQueueReset(void)
{
    mavTxQueueHead = 0;
    mavTxQueueTail = 0;
}

static void mavTxQueuePushBytes(const uint8_t *data, uint16_t length)
{
    const uint16_t mask = MAVLINK_TX_QUEUE_SIZE - 1U;
    for (uint16_t i = 0; i < length; i++) {
        mavTxQueue[mavTxQueueHead] = data[i];
        mavTxQueueHead = (uint16_t)((mavTxQueueHead + 1U) & mask);
    }
}

static void mavlinkFlushTxQueue(void)
{
    if (!mavlinkPort) {
        return;
    }
    const uint16_t mask = MAVLINK_TX_QUEUE_SIZE - 1U;
    while (mavTxQueueUsed() >= 2U) {
        const uint16_t lenLo = mavTxQueue[mavTxQueueTail];
        const uint16_t lenHi = mavTxQueue[(mavTxQueueTail + 1U) & mask];
        const uint16_t frameLen = (uint16_t)(lenLo | (lenHi << 8));
        if (frameLen == 0U || (uint16_t)(2U + frameLen) > mavTxQueueUsed()) {
            mavTxQueueReset();
            break;
        }
        // Only emit complete MAVLink frames so backpressure never fragments a packet.
        if (serialTxBytesFree(mavlinkPort) < frameLen) {
            break;
        }
        mavTxQueueTail = (uint16_t)((mavTxQueueTail + 2U) & mask);
        for (uint16_t i = 0; i < frameLen; i++) {
            serialWrite(mavlinkPort, mavTxQueue[mavTxQueueTail]);
            mavTxQueueTail = (uint16_t)((mavTxQueueTail + 1U) & mask);
        }
    }
}

static bool mavlinkWritePacket(const uint8_t *buf, uint16_t length, bool isPeriodicTelemetry)
{
    if (!mavlinkPort || length == 0U || length > MAVLINK_MAX_PACKET_LEN) {
        return false;
    }
    mavlinkFlushTxQueue();
    if ((mavTxQueueUsed() == 0U || !isPeriodicTelemetry) && serialTxBytesFree(mavlinkPort) >= length) {
        for (uint16_t i = 0; i < length; i++) {
            serialWrite(mavlinkPort, buf[i]);
        }
        return true;
    }
    const uint16_t need = (uint16_t)(2U + length);
    const uint16_t freeBytes = mavTxQueueFree();
    if (isPeriodicTelemetry) {
        if (freeBytes < (uint16_t)(need + MAVLINK_TX_URGENT_RESERVE)) {
            return false;
        }
    } else if (freeBytes < need) {
        return false;
    }
    const uint8_t hdr[2] = { (uint8_t)(length & 0xFFU), (uint8_t)(length >> 8) };
    mavTxQueuePushBytes(hdr, 2U);
    mavTxQueuePushBytes(buf, length);
    return true;
}

static bool mavlinkSendMavMsg(bool isPeriodicTelemetry)
{
    if (!mavlinkPort) {
        return false;
    }
    const uint16_t length = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
    const bool sent = mavlinkWritePacket(mavBuffer, length, isPeriodicTelemetry);
    if (isPeriodicTelemetry) {
        lastTelemetrySendOk = sent;
    }
    return sent;
}

// Pack-to-buffer + write helper shared with telemetry/mavlink_mission so the
// mission module reuses this file's static mavBuffer/mavlinkPort path.
void mavlinkSendMessage(mavlink_message_t *msg)
{
    (void)mavlinkTrySendMessage(msg, false);
}

bool mavlinkTrySendMessage(mavlink_message_t *msg, bool reserveUrgent)
{
    if (!mavlinkPort || !msg) {
        return false;
    }
    const uint16_t length = mavlink_msg_to_send_buffer(mavBuffer, msg);
    return mavlinkWritePacket(mavBuffer, length, reserveUrgent);
}

static int16_t headingOrScaledMilliAmpereHoursDrawn(void)
{
    if (isAmperageConfigured() && telemetryConfig()->mavlink_mah_as_heading_divisor > 0) {
        // In the Connex Prosight OSD, this goes between 0 and 999, so it will need to be scaled in that range.
        return getMAhDrawn() / telemetryConfig()->mavlink_mah_as_heading_divisor;
    }
    // heading Current heading in degrees, in compass units (0..360, 0=north)
    return DECIDEGREES_TO_DEGREES(attitude.values.yaw);
}

static void mavlinkSendStatusText(uint8_t severity, const char *text)
{
    mavlink_msg_statustext_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        severity, text, 0, 0);
    mavlinkSendMavMsg(false);
}

static void mavlinkProcessArmingStatusText(void)
{
    const armingDisableFlags_e flags = getArmingDisableFlags();
    if (flags == lastArmingDisableFlags) {
        return;
    }
    lastArmingDisableFlags = flags;

    if (flags == 0) {
        return;
    }

    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = "Arming disabled:";
    size_t pos = strlen(text);

    for (unsigned bit = 0; bit < ARMING_DISABLE_FLAGS_COUNT && pos < sizeof(text) - 1; bit++) {
        const armingDisableFlags_e thisFlag = (armingDisableFlags_e)(1u << bit);
        if (!(flags & thisFlag)) {
            continue;
        }
        const char *name = getArmingDisableFlagName(thisFlag);
        if (!name) {
            continue;
        }
        // Need room for " " + at least one char of the name; otherwise stop appending.
        if (sizeof(text) - 1 - pos < 2) {
            break;
        }
        text[pos++] = ' ';
        const size_t nameLen = strlen(name);
        const size_t maxCopy = sizeof(text) - 1 - pos;
        const size_t copyLen = (nameLen < maxCopy) ? nameLen : maxCopy;
        memcpy(text + pos, name, copyLen);
        pos += copyLen;
    }
    text[pos] = '\0';

    mavlinkSendStatusText(MAV_SEVERITY_NOTICE, text);
}

static void mavlinkSendSystemTime(void)
{
    uint64_t timeUnixUsec = 0;
#ifdef USE_RTC_TIME
    rtcTime_t rtcMs;
    if (rtcHasTime() && rtcGet(&rtcMs) && rtcMs > 0) {
        timeUnixUsec = (uint64_t)rtcMs * 1000ULL;
    }
#endif

    mavlink_msg_system_time_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        timeUnixUsec, millis());
    mavlinkSendMavMsg(true);
}

static void handleHeartbeatRx(const mavlink_message_t *msg)
{
    UNUSED(msg);
    // Stub for now; later tiers will track GCS liveness and target replies by sysid/compid.
}

static void handlePing(const mavlink_message_t *msg)
{
    mavlink_ping_t ping;
    mavlink_msg_ping_decode(msg, &ping);

    // PING request per spec has target_system == 0 && target_component == 0;
    // non-zero target fields indicate a response, which we must not echo back.
    if (ping.target_system != 0 || ping.target_component != 0) {
        return;
    }

    mavlink_msg_ping_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        ping.time_usec,
        ping.seq,
        msg->sysid,
        msg->compid);
    mavlinkSendMavMsg(false);
}

static void handleTimesync(const mavlink_message_t *msg)
{
    mavlink_timesync_t timesync;
    mavlink_msg_timesync_decode(msg, &timesync);

    // tc1 == 0 marks a request; non-zero is a response we never solicited.
    if (timesync.tc1 != 0) {
        return;
    }

    // Accept broadcast or directed-to-us; ignore requests addressed to other systems.
    if ((timesync.target_system != 0 && timesync.target_system != MAVLINK_SYSTEM_ID) ||
        (timesync.target_component != 0 && timesync.target_component != MAVLINK_COMPONENT_ID)) {
        return;
    }

    mavlink_msg_timesync_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        (int64_t)micros() * 1000LL,
        timesync.ts1,
        msg->sysid,
        msg->compid);
    mavlinkSendMavMsg(false);
}

static void mavlinkSendCommandAck(uint16_t command, uint8_t result,
    uint8_t targetSystem, uint8_t targetComponent)
{
    mavlink_msg_command_ack_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        command, result, 0, 0, targetSystem, targetComponent);
    mavlinkSendMavMsg(false);
}

static void mavlinkSendAutopilotVersion(void)
{
    uint64_t capabilities = MAV_PROTOCOL_CAPABILITY_MAVLINK2;
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    capabilities |= MAV_PROTOCOL_CAPABILITY_MISSION_INT | MAV_PROTOCOL_CAPABILITY_MISSION_FENCE;
#endif
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    capabilities |= MAV_PROTOCOL_CAPABILITY_COMMAND_INT;
#endif
    const uint32_t flightSwVersion =
        ((uint32_t)(FC_VERSION_YEAR - FC_CALVER_BASE_YEAR) << 24) |
        ((uint32_t)FC_VERSION_MONTH << 16) |
        ((uint32_t)FC_VERSION_PATCH_LEVEL << 8);

    const uint8_t emptyCustom[8] = {0};
    uint8_t uid2[18] = {0};
    const uint32_t uidWords[3] = { U_ID_0, U_ID_1, U_ID_2 };
    memcpy(uid2, uidWords, sizeof(uidWords));

    mavlink_msg_autopilot_version_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        capabilities,
        flightSwVersion,
        0,
        0,
        0,
        emptyCustom,
        emptyCustom,
        emptyCustom,
        0,
        0,
        ((uint64_t)U_ID_0 << 32) | U_ID_1,
        uid2);
    mavlinkSendMavMsg(false);
}

static void mavlinkSendProtocolVersion(void)
{
    const uint8_t emptyHash[8] = {0};
    mavlink_msg_protocol_version_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        200, 100, 200, emptyHash, emptyHash);
    mavlinkSendMavMsg(false);
}

static void mavlinkSendComponentInformation(void)
{
    mavlink_msg_component_information_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(), 0, "", 0, "");
    mavlinkSendMavMsg(false);
}

static uint32_t mavlinkComputeCustomMode(void)
{
    if (FLIGHT_MODE(FAILSAFE_MODE) || failsafeIsActive()) {
        return BF_MAV_MODE_FAILSAFE;
    }
    if (FLIGHT_MODE(GPS_RESCUE_MODE) || flightPlanNavIsRescuePlanActive()) {
        return BF_MAV_MODE_RTL;
    }
    if (FLIGHT_MODE(AUTOPILOT_MODE)) {
        return BF_MAV_MODE_AUTOPILOT;
    }
    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        return BF_MAV_MODE_POS_HOLD;
    }
    if (FLIGHT_MODE(ALT_HOLD_MODE)) {
        return BF_MAV_MODE_ALT_HOLD;
    }
    if (FLIGHT_MODE(HORIZON_MODE)) {
        return BF_MAV_MODE_HORIZON;
    }
    if (FLIGHT_MODE(ANGLE_MODE)) {
        return BF_MAV_MODE_ANGLE;
    }
    return BF_MAV_MODE_ACRO;
}

static void mavlinkSendAvailableMode(uint8_t modeIndex)
{
    if (modeIndex < 1 || modeIndex > BF_MAV_MODE_COUNT) {
        return;
    }
    const uint8_t idx0 = modeIndex - 1;
    const bfMavModeDescriptor_t *desc = &bfMavModeDescriptors[idx0];

    mavlink_msg_available_modes_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        BF_MAV_MODE_COUNT,
        modeIndex,
        desc->standardMode,
        idx0,
        desc->properties,
        desc->name);
    mavlinkSendMavMsg(false);
}

static void mavlinkSendAvailableModesMonitor(void)
{
    mavlink_msg_available_modes_monitor_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg, 1);
    mavlinkSendMavMsg(false);
}

// COMMAND_LONG params arrive as single-precision floats from an external GCS.
// Validate finite integer representation and uint32_t range without double
// conversion helpers (__extendsfdf2 / __gtdf2) on RV32I silicon.
static bool cmdParamToUint32(float f, uint32_t maxValue, uint32_t *out)
{
    if (!isfinite(f) || f < 0.0f || f >= 4294967296.0f) {
        return false;
    }
    const uint32_t value = (uint32_t)f;
    if ((float)value != f || value > maxValue) {
        return false;
    }
    *out = value;
    return true;
}

static int32_t getMessageUpdateInterval(uint32_t messageId);
static void mavlinkSendMessageInterval(uint32_t messageId)
{
    int32_t updateIntervalUs = getMessageUpdateInterval(messageId);
    mavlink_msg_message_interval_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg, messageId, updateIntervalUs);
    mavlinkSendMavMsg(false);
}

static void handleRequestMessage(const mavlink_command_long_t *cmd,
    uint8_t targetSystem, uint8_t targetComponent)
{
    uint32_t messageId;
    if (!cmdParamToUint32(cmd->param1, UINT32_MAX, &messageId)) {
        mavlinkSendCommandAck(MAV_CMD_REQUEST_MESSAGE, MAV_RESULT_DENIED, targetSystem, targetComponent);
        return;
    }

    uint8_t result;
    switch (messageId) {
    case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
        mavlinkSendAutopilotVersion();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_PROTOCOL_VERSION:
        mavlinkSendProtocolVersion();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_COMPONENT_INFORMATION:
        mavlinkSendComponentInformation();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_AVAILABLE_MODES: {
        uint32_t modeIndex;
        if (!cmdParamToUint32(cmd->param2, BF_MAV_MODE_COUNT, &modeIndex) || modeIndex < 1) {
            result = MAV_RESULT_DENIED;
            break;
        }
        mavlinkSendAvailableMode((uint8_t)modeIndex);
        result = MAV_RESULT_ACCEPTED;
        break;
    }
    case MAVLINK_MSG_ID_AVAILABLE_MODES_MONITOR:
        mavlinkSendAvailableModesMonitor();
        result = MAV_RESULT_ACCEPTED;
        break;
    case MAVLINK_MSG_ID_MESSAGE_INTERVAL: {
        uint32_t msgId;
        if (!cmdParamToUint32(cmd->param2, UINT32_MAX, &msgId)) {
            result = MAV_RESULT_DENIED;
            break;
        }
        mavlinkSendMessageInterval(msgId);
        result = MAV_RESULT_ACCEPTED;
        break;
    }
    default:
        result = MAV_RESULT_UNSUPPORTED;
        break;
    }
    mavlinkSendCommandAck(MAV_CMD_REQUEST_MESSAGE, result, targetSystem, targetComponent);
}

static bool setMessageUpdateInterval(uint32_t id, uint32_t intervalMs);
static void handleSetMessageInterval(const mavlink_command_long_t *cmd, uint8_t targetSystem, uint8_t targetComponent)
{
    uint32_t msgId;
    bool success = false;

    if (!cmdParamToUint32(cmd->param1, UINT32_MAX, &msgId)) {
        mavlinkSendCommandAck(cmd->command, MAV_RESULT_DENIED, targetSystem, targetComponent);
        return;
    }

    if (cmd->param2 < 0.0f) {
        // Disable message per MAVLink spec (param2 < 0 means disable)
        success = setMessageUpdateInterval(msgId, UINT32_MAX);
    } else if (cmd->param2 == 0.0f) {
        // param2 == 0 means "request default rate" per MAVLink spec
        success = setMessageUpdateInterval(msgId, 0);
    } else {
        uint32_t intervalMs = (cmd->param2 >= 1000.0f) ? (uint32_t)(cmd->param2 / 1000.0f) : 1;
        success = setMessageUpdateInterval(msgId, intervalMs);
    }
    mavlinkSendCommandAck(cmd->command, success ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED, targetSystem, targetComponent);
}

#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
// Reboot is deferred until after the COMMAND_ACK has been flushed, so the GCS
// receives the acknowledgement before the link drops.
static bool mavlinkRebootPending = false;
static bool mavlinkRebootToBootloader = false;

// Map a Betaflight custom_mode (bfMavMode_e) onto the box-mode override. ACRO
// clears the override (manual flight); every other selectable mode forces exactly
// one box active. Returns false for non-selectable / unknown modes.
static bool applyMavCustomMode(uint32_t customMode)
{
    // Resolve the target box first: a rejected mode must leave any active
    // override (e.g. an in-progress GPS Rescue) untouched.
    boxId_e box;
    switch ((bfMavMode_e)customMode) {
    case BF_MAV_MODE_ACRO:
        rcModeClearExternalOverrides();
        return true;
    case BF_MAV_MODE_ANGLE:
        box = BOXANGLE;
        break;
    case BF_MAV_MODE_HORIZON:
        box = BOXHORIZON;
        break;
    case BF_MAV_MODE_ALT_HOLD:
        box = BOXALTHOLD;
        break;
    case BF_MAV_MODE_POS_HOLD:
        box = BOXPOSHOLD;
        break;
    case BF_MAV_MODE_AUTOPILOT:
        box = BOXAUTOPILOT;
        break;
    case BF_MAV_MODE_RTL:
        box = BOXGPSRESCUE;
        break;
    case BF_MAV_MODE_FAILSAFE:
    default:
        return false;
    }

    rcModeClearExternalOverrides();
    rcModeSetExternalOverride(box, true);
    return true;
}

static uint8_t handleArmDisarm(float param1)
{
    uint32_t arm;
    if (!cmdParamToUint32(param1, 1, &arm)) {
        return MAV_RESULT_DENIED;
    }

    if (arm == 0) {
        // Disarm is always honoured.
        disarm(DISARM_REASON_SERIAL_COMMAND);
        return MAV_RESULT_ACCEPTED;
    }

#if ENABLE_REMOTE_ARM
    if (ARMING_FLAG(ARMED)) {
        return MAV_RESULT_ACCEPTED;
    }
    if (isArmingDisabled()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    // Routes through the normal arming path — every arming-disable guard applies.
    tryArm();
    return ARMING_FLAG(ARMED) ? MAV_RESULT_ACCEPTED : MAV_RESULT_TEMPORARILY_REJECTED;
#else
    // Remote arming is opt-in at compile time (ENABLE_REMOTE_ARM).
    return MAV_RESULT_UNSUPPORTED;
#endif
}

static uint8_t handleSetMode(float baseModeF, float customModeF)
{
    uint32_t baseMode, customMode;
    if (!cmdParamToUint32(baseModeF, 0xFF, &baseMode) ||
        !cmdParamToUint32(customModeF, BF_MAV_MODE_COUNT - 1, &customMode)) {
        return MAV_RESULT_DENIED;
    }
    // We only support selecting a Betaflight mode via custom_mode.
    if (!(baseMode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)) {
        return MAV_RESULT_DENIED;
    }
    return applyMavCustomMode(customMode) ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
}

static uint8_t handleReturnToLaunch(void)
{
    if (!ARMING_FLAG(ARMED)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    rcModeClearExternalOverrides();
    rcModeSetExternalOverride(BOXGPSRESCUE, true);
    return MAV_RESULT_ACCEPTED;
}

static uint8_t handleSetHome(float useCurrentF, bool coordsValid, int32_t lat1e7, int32_t lon1e7, int32_t altCm)
{
#ifdef USE_GPS
    uint32_t useCurrent;
    if (!cmdParamToUint32(useCurrentF, 1, &useCurrent)) {
        return MAV_RESULT_DENIED;
    }

    if (useCurrent) {
        if (!STATE(GPS_FIX)) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        GPS_reset_home_position();
        return MAV_RESULT_ACCEPTED;
    }

    if (!coordsValid || (lat1e7 == 0 && lon1e7 == 0)) {
        return MAV_RESULT_DENIED;
    }
    GPS_home_llh.lat = constrain(lat1e7, -900000000, 900000000);
    GPS_home_llh.lon = constrain(lon1e7, -1800000000, 1800000000);
    GPS_home_llh.altCm = altCm;
    ENABLE_STATE(GPS_FIX_HOME);
    return MAV_RESULT_ACCEPTED;
#else
    UNUSED(useCurrentF);
    UNUSED(coordsValid);
    UNUSED(lat1e7);
    UNUSED(lon1e7);
    UNUSED(altCm);
    return MAV_RESULT_UNSUPPORTED;
#endif
}

static uint8_t handleRebootShutdown(float param1)
{
    // Refuse to reboot while armed.
    if (ARMING_FLAG(ARMED)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }

    uint32_t action;
    if (!cmdParamToUint32(param1, 3, &action)) {
        return MAV_RESULT_DENIED;
    }

    switch (action) {
    case 0:  // do nothing
        return MAV_RESULT_ACCEPTED;
    case 1:  // reboot autopilot
        mavlinkRebootToBootloader = false;
        mavlinkRebootPending = true;
        return MAV_RESULT_ACCEPTED;
    case 3:  // reboot autopilot and keep it in the bootloader
        mavlinkRebootToBootloader = true;
        mavlinkRebootPending = true;
        return MAV_RESULT_ACCEPTED;
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}

// Shared command executor for COMMAND_LONG and COMMAND_INT. Coordinate-bearing
// commands receive lat/lon in 1e7 degrees and altitude in cm via coordsValid.
static uint8_t mavlinkExecCommand(uint16_t command, float param1, float param2,
    bool coordsValid, int32_t lat1e7, int32_t lon1e7, int32_t altCm)
{
    switch (command) {
    case MAV_CMD_COMPONENT_ARM_DISARM:
        return handleArmDisarm(param1);
    case MAV_CMD_DO_SET_MODE:
        return handleSetMode(param1, param2);
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        return handleReturnToLaunch();
    case MAV_CMD_DO_SET_HOME:
        return handleSetHome(param1, coordsValid, lat1e7, lon1e7, altCm);
    case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
        return handleRebootShutdown(param1);
    default:
        return MAV_RESULT_UNSUPPORTED;
    }
}

static uint8_t mavlinkExecCommandIdempotent(uint8_t sysid, uint8_t compid, uint8_t confirmation,
    uint16_t command, float param1, float param2, bool coordsValid, int32_t lat1e7, int32_t lon1e7, int32_t altCm)
{
    if (confirmation > 0 && lastExecutedCmd.valid &&
        lastExecutedCmd.sysid == sysid && lastExecutedCmd.compid == compid &&
        lastExecutedCmd.command == command &&
        isfinite(param1) && isfinite(param2) &&
        lastExecutedCmd.param1 == param1 && lastExecutedCmd.param2 == param2 &&
        confirmation >= lastExecutedCmd.confirmation) {
        lastExecutedCmd.confirmation = confirmation;
        return lastExecutedCmd.result;
    }

    const uint8_t result = mavlinkExecCommand(command, param1, param2, coordsValid, lat1e7, lon1e7, altCm);
    if (isfinite(param1) && isfinite(param2)) {
        lastExecutedCmd.valid = true;
        lastExecutedCmd.sysid = sysid;
        lastExecutedCmd.compid = compid;
        lastExecutedCmd.confirmation = confirmation;
        lastExecutedCmd.result = result;
        lastExecutedCmd.command = command;
        lastExecutedCmd.param1 = param1;
        lastExecutedCmd.param2 = param2;
    } else {
        lastExecutedCmd.valid = false;
    }
    return result;
}

static void handleCommandInt(const mavlink_message_t *msg)
{
    mavlink_command_int_t cmd;
    mavlink_msg_command_int_decode(msg, &cmd);

    if ((cmd.target_system != 0 && cmd.target_system != MAVLINK_SYSTEM_ID) ||
        (cmd.target_component != 0 && cmd.target_component != MAVLINK_COMPONENT_ID)) {
        return;
    }

    const int32_t altCm = isfinite(cmd.z) ? (int32_t)lroundf(cmd.z * 100.0f) : 0;
    const uint8_t result = mavlinkExecCommandIdempotent(msg->sysid, msg->compid, 0,
        cmd.command, cmd.param1, cmd.param2, true, cmd.x, cmd.y, altCm);
    mavlinkSendCommandAck(cmd.command, result, msg->sysid, msg->compid);
}
#endif // ENABLE_TELEMETRY_MAVLINK_COMMANDS

static void handleCommandLong(const mavlink_message_t *msg)
{
    mavlink_command_long_t cmd;
    mavlink_msg_command_long_decode(msg, &cmd);

    // Accept broadcast or directed-to-us; ignore commands addressed to other systems.
    if ((cmd.target_system != 0 && cmd.target_system != MAVLINK_SYSTEM_ID) ||
        (cmd.target_component != 0 && cmd.target_component != MAVLINK_COMPONENT_ID)) {
        return;
    }

    switch (cmd.command) {
    case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: {
        // Spec: param1 is MAV_BOOL — 1 = send AUTOPILOT_VERSION, 0 = ignore.
        uint32_t request;
        if (!cmdParamToUint32(cmd.param1, 1, &request)) {
            mavlinkSendCommandAck(cmd.command, MAV_RESULT_DENIED, msg->sysid, msg->compid);
            break;
        }
        if (request == 1) {
            mavlinkSendAutopilotVersion();
        }
        mavlinkSendCommandAck(cmd.command, MAV_RESULT_ACCEPTED, msg->sysid, msg->compid);
        break;
    }
    case MAV_CMD_REQUEST_MESSAGE:
        handleRequestMessage(&cmd, msg->sysid, msg->compid);
        break;
    case MAV_CMD_SET_MESSAGE_INTERVAL:
        handleSetMessageInterval(&cmd, msg->sysid, msg->compid);
        break;
    default: {
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
        // COMMAND_LONG carries lat/lon as float degrees in param5/param6 (lossy);
        // COMMAND_INT is preferred for precise coordinates. Only convert when the
        // command actually consumes coordinates, to avoid UB casting NaN floats.
        bool coordsValid = false;
        int32_t lat1e7 = 0, lon1e7 = 0, altCm = 0;
        if (cmd.command == MAV_CMD_DO_SET_HOME &&
            isfinite(cmd.param5) && isfinite(cmd.param6) && isfinite(cmd.param7)) {
            coordsValid = true;
            lat1e7 = (int32_t)lroundf(cmd.param5 * 1.0e7f);
            lon1e7 = (int32_t)lroundf(cmd.param6 * 1.0e7f);
            altCm = (int32_t)lroundf(cmd.param7 * 100.0f);
        }
        const uint8_t result = mavlinkExecCommandIdempotent(msg->sysid, msg->compid, cmd.confirmation,
            cmd.command, cmd.param1, cmd.param2, coordsValid, lat1e7, lon1e7, altCm);
#else
        const uint8_t result = MAV_RESULT_UNSUPPORTED;
#endif
        mavlinkSendCommandAck(cmd.command, result, msg->sysid, msg->compid);
        break;
    }
    }
}

#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
static const struct {
    char name[16];
    float value;
} benchParameters[] = {
    { "BF_FW_YEAR", FC_VERSION_YEAR },
    { "BF_FW_MONTH", FC_VERSION_MONTH },
    { "BF_FW_PATCH", FC_VERSION_PATCH_LEVEL },
};

static bool benchParamAddressedToUs(uint8_t system, uint8_t component)
{
    return (system == 0 || system == MAVLINK_SYSTEM_ID)
        && (component == 0 || component == MAVLINK_COMPONENT_ID);
}

static void sendBenchParameter(unsigned index)
{
    mavlink_msg_param_value_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        benchParameters[index].name, benchParameters[index].value, MAV_PARAM_TYPE_REAL32,
        ARRAYLEN(benchParameters), index);
    mavlinkSendMavMsg(false);
}

static void sendNamedBenchParameter(const char name[16])
{
    for (unsigned i = 0; i < ARRAYLEN(benchParameters); i++) {
        if (strncmp(name, benchParameters[i].name, sizeof(benchParameters[i].name)) == 0) {
            sendBenchParameter(i);
            return;
        }
    }
}

static void handleBenchParamList(const mavlink_message_t *msg)
{
    mavlink_param_request_list_t request;
    mavlink_msg_param_request_list_decode(msg, &request);
    if (benchParamAddressedToUs(request.target_system, request.target_component)) {
        for (unsigned i = 0; i < ARRAYLEN(benchParameters); i++) {
            sendBenchParameter(i);
        }
    }
}

static void handleBenchParamRead(const mavlink_message_t *msg)
{
    mavlink_param_request_read_t request;
    mavlink_msg_param_request_read_decode(msg, &request);
    if (!benchParamAddressedToUs(request.target_system, request.target_component)) {
        return;
    }
    if (request.param_index == -1) {
        sendNamedBenchParameter(request.param_id);
    } else if ((unsigned)request.param_index < ARRAYLEN(benchParameters)) {
        sendBenchParameter(request.param_index);
    }
}

static void handleBenchParamSet(const mavlink_message_t *msg)
{
    mavlink_param_set_t request;
    mavlink_msg_param_set_decode(msg, &request);
    if (benchParamAddressedToUs(request.target_system, request.target_component)) {
        // Read-only build identifiers acknowledge a write with the actual value.
        sendNamedBenchParameter(request.param_id);
    }
}
#endif

static void mavlinkDispatch(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
        handleHeartbeatRx(msg);
        break;
    case MAVLINK_MSG_ID_PING:
        handlePing(msg);
        break;
    case MAVLINK_MSG_ID_TIMESYNC:
        handleTimesync(msg);
        break;
    case MAVLINK_MSG_ID_COMMAND_LONG:
        handleCommandLong(msg);
        break;
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        handleBenchParamList(msg);
        break;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
        handleBenchParamRead(msg);
        break;
    case MAVLINK_MSG_ID_PARAM_SET:
        handleBenchParamSet(msg);
        break;
#endif
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    case MAVLINK_MSG_ID_COMMAND_INT:
        handleCommandInt(msg);
        break;
#endif
    default:
#if ENABLE_TELEMETRY_MAVLINK_MISSION
        if (mavMissionHandleMessage(msg)) {
            break;
        }
#endif
#if ENABLE_TELEMETRY_MAVLINK_LOG
        (void)mavLogHandleMessage(msg);
#endif
        break;
    }
}

static void mavlinkProcessIncoming(void)
{
    if (!mavlinkPortOwned || !mavlinkPort) {
        return;
    }
    // Bound the drain so a flooded link or TX backpressure cannot drop ACKs.
    uint16_t rxBudget = 64;
    uint32_t rxBytesWaiting = serialRxBytesWaiting(mavlinkPort);
    while (rxBudget-- && rxBytesWaiting-- > 0 && mavTxQueueFree() >= 128U) {
        const uint8_t c = serialRead(mavlinkPort);
        if (mavlink_parse_char(MAVLINK_COMM_1, c, &mavRxMsg, &mavRxStatus) == MAVLINK_FRAMING_OK) {
            mavlinkDispatch(&mavRxMsg);
        }
    }

#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    // Execute a pending reboot only after any queued ACK has been flushed.
    if (mavlinkRebootPending) {
        mavlinkFlushTxQueue();
        if (mavTxQueueUsed() == 0U) {
            mavlinkRebootPending = false;
            waitForSerialPortToFinishTransmitting(mavlinkPort);
            motorShutdown();
            if (mavlinkRebootToBootloader) {
                systemResetToBootloader(BOOTLOADER_REQUEST_ROM);
            } else {
                systemReset();
            }
        }
    }
#endif
}

#ifdef USE_SERIALRX_MAVLINK
static void mavlinkProcessQueueMessages(void)
{
    uint8_t rxBudget = MAVLINK_RX_QUEUE_SIZE;
    while (rxBudget-- && mavlinkGetNextQueueMessage(&mavRxMsg)) {
        mavlinkDispatch(&mavRxMsg);
    }
}
#endif

static void mavlinkResetSessionState(bool clearCommandState)
{
    mavTxQueueReset();
    nextTelemetryIndex = 0;
    lastTelemetrySendOk = true;
    lastMavlinkMessageTime = micros() - TELEMETRY_MAVLINK_DELAY;
#if ENABLE_TELEMETRY_MAVLINK_COMMANDS
    if (clearCommandState) {
        mavlinkRebootPending = false;
        mavlinkRebootToBootloader = false;
        lastExecutedCmd.valid = false;
    }
#else
    UNUSED(clearCommandState);
#endif
#if ENABLE_TELEMETRY_MAVLINK_LOG
    if (clearCommandState) {
        mavLogReset();
    }
#endif
}

void freeMAVLinkTelemetryPort(void)
{
    closeSerialPort(mavlinkPort);
    mavlinkPort = NULL;
    mavlinkPortOwned = false;
    mavlinkTelemetryEnabled = false;
    mavlinkResetSessionState(true);
}

void initMAVLinkTelemetry(void)
{
    telemetryPort = telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK);
    mavlinkPortSharing = determinePortSharing(telemetryPort, FUNCTION_TELEMETRY_MAVLINK);
    mavlinkResetSessionState(true);
}

void configureMAVLinkTelemetryPort(void)
{
    if (telemetryPort == SERIAL_PORT_NONE) {
        return;
    }

    baudRate_e baudRateIndex = telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, telemetryPort);
    if (baudRateIndex == BAUD_AUTO) {
        // default rate for minimOSD
        baudRateIndex = BAUD_57600;
    }

    mavlinkPort = openSerialPort(telemetryPort, FUNCTION_TELEMETRY_MAVLINK, NULL, NULL, baudRates[baudRateIndex], TELEMETRY_MAVLINK_INITIAL_PORT_MODE, telemetryConfig()->telemetry_inverted ? SERIAL_INVERTED : SERIAL_NOT_INVERTED);

    if (!mavlinkPort) {
        return;
    }

    // Reset STATUSTEXT de-dup and TX queue so a fresh link never inherits stale backlog.
    lastArmingDisableFlags = 0;
    mavlinkResetSessionState(false);
    mavlinkPortOwned = true;
    mavlink_reset_channel_status(MAVLINK_COMM_1);
    mavlinkTelemetryEnabled = true;
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionInit();
#endif
#if ENABLE_TELEMETRY_MAVLINK_LOG
    mavLogInit();
#endif
}

static void mavlinkSendSystemStatus(void)
{
    uint32_t onboardControlAndSensors = 35843;

    /*
    onboard_control_sensors_present Bitmask
    fedcba9876543210
    1000110000000011    For all   = 35843
    0001000000000100    With Mag  = 4100
    0010000000001000    With Baro = 8200
    0100000000100000    With GPS  = 16416
    0000001111111111
    */

    if (sensors(SENSOR_MAG))  onboardControlAndSensors |=  4100;
    if (sensors(SENSOR_BARO)) onboardControlAndSensors |=  8200;
    if (sensors(SENSOR_GPS))  onboardControlAndSensors |= 16416;

    uint16_t batteryVoltage = UINT16_MAX;
    int16_t batteryAmperage = -1;
    int8_t batteryRemaining = -1;

    if (getBatteryState() < BATTERY_NOT_PRESENT) {
        if (isBatteryVoltageConfigured()) {
            const uint32_t voltageMv = (uint32_t)getBatteryVoltage() * 10U;
            batteryVoltage = (voltageMv >= UINT16_MAX) ? (UINT16_MAX - 1U) : (uint16_t)voltageMv;
            const uint8_t remaining = calculateBatteryPercentageRemaining();
            batteryRemaining = (remaining > 100U) ? 100 : (int8_t)remaining;
        }
        if (isAmperageConfigured()) {
            const int32_t currentCa = getAmperage();
            batteryAmperage = (currentCa < 0) ? 0 : ((currentCa > INT16_MAX) ? INT16_MAX : (int16_t)currentCa);
        }
    }

    mavlink_msg_sys_status_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        onboardControlAndSensors,
        onboardControlAndSensors,
        onboardControlAndSensors & 1023,
        0,
        batteryVoltage,
        batteryAmperage,
        batteryRemaining,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0);
    if (!mavlinkSendMavMsg(true)) {
        return;
    }

    mavlinkSendSystemTime();
    lastTelemetrySendOk = true;

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 2, transmitCounter);  //!< System Status TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static void mavlinkSendRCChannelsAndRSSI(void)
{
    mavlink_msg_rc_channels_raw_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(),
        0,
        (rxRuntimeState.channelCount >= 1) ? rcNormToUs(rcGetChannel(0)) : 0,
        (rxRuntimeState.channelCount >= 2) ? rcNormToUs(rcGetChannel(1)) : 0,
        (rxRuntimeState.channelCount >= 3) ? rcNormToUs(rcGetChannel(2)) : 0,
        (rxRuntimeState.channelCount >= 4) ? rcNormToUs(rcGetChannel(3)) : 0,
        (rxRuntimeState.channelCount >= 5) ? rcNormToUs(rcGetChannel(4)) : 0,
        (rxRuntimeState.channelCount >= 6) ? rcNormToUs(rcGetChannel(5)) : 0,
        (rxRuntimeState.channelCount >= 7) ? rcNormToUs(rcGetChannel(6)) : 0,
        (rxRuntimeState.channelCount >= 8) ? rcNormToUs(rcGetChannel(7)) : 0,
        scaleRange(getRssi(), 0, RSSI_MAX_VALUE, 0, 254));
    mavlinkSendMavMsg(true);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 3, transmitCounter);  //!< RC Channels TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

#if defined(USE_GPS)
static void mavlinkSendGpsRaw(void)
{
    if (!sensors(SENSOR_GPS)) {
        return;
    }

    const bool hasFix = STATE(GPS_FIX);
    uint8_t gpsFixType = 1;
    if (hasFix) {
        gpsFixType = (gpsSol.numSat < GPS_MIN_SAT_COUNT) ? 2 : 3;
    }

    mavlink_msg_gps_raw_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        micros(),
        gpsFixType,
        hasFix ? gpsSol.llh.lat : 0,
        hasFix ? gpsSol.llh.lon : 0,
        hasFix ? (gpsSol.llh.altCm * 10) : 0,
        hasFix ? gpsSol.dop.hdop : UINT16_MAX,
        hasFix ? gpsSol.dop.vdop : UINT16_MAX,
        hasFix ? gpsSol.groundSpeed : UINT16_MAX,
        hasFix ? (uint16_t)(gpsSol.groundCourse * 10) : UINT16_MAX,
        gpsSol.numSat,
        hasFix ? (gpsSol.llh.altCm * 10) : 0,
        hasFix ? gpsSol.acc.hAcc : UINT32_MAX,
        hasFix ? gpsSol.acc.vAcc : UINT32_MAX,
        hasFix ? gpsSol.acc.sAcc : UINT32_MAX,
        UINT32_MAX,
        0);
    mavlinkSendMavMsg(true);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 4, transmitCounter);  //!< GPS Raw TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static uint16_t getHeadingCentidegrees(void)
{
    int32_t hdg = (int32_t)attitude.values.yaw * 10;
    hdg %= 36000;
    if (hdg < 0) {
        hdg += 36000;
    }
    return (uint16_t)hdg;
}

static void mavlinkSendGpsGlobalPosition(void)
{
    if (!sensors(SENSOR_GPS)) {
        return;
    }

    const bool hasFix = STATE(GPS_FIX);
    mavlink_msg_global_position_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(),
        hasFix ? gpsSol.llh.lat : 0,
        hasFix ? gpsSol.llh.lon : 0,
        hasFix ? (gpsSol.llh.altCm * 10) : 0,
        getEstimatedAltitudeCm() * 10,
        hasFix ? gpsSol.velned.velN : 0,
        hasFix ? gpsSol.velned.velE : 0,
        hasFix ? gpsSol.velned.velD : 0,
        getHeadingCentidegrees()
    );
    mavlinkSendMavMsg(true);
}

static void mavlinkSendGpsGlobalOrigin(void)
{
    if (!sensors(SENSOR_GPS) || !STATE(GPS_FIX_HOME)) {
        return;
    }

    mavlink_msg_gps_global_origin_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        GPS_home_llh.lat,
        GPS_home_llh.lon,
        GPS_home_llh.altCm * 10,
        micros());
    mavlinkSendMavMsg(true);
}

static void mavlinkSendHomePosition(void)
{
    if (!STATE(GPS_FIX_HOME)) {
        return;
    }

    static const float identityQuat[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
    mavlink_msg_home_position_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        GPS_home_llh.lat,
        GPS_home_llh.lon,
        GPS_home_llh.altCm * 10,
        0.0f, 0.0f, 0.0f,
        identityQuat,
        0.0f, 0.0f, 0.0f,
        micros());
    mavlinkSendMavMsg(true);
}
#endif

static void mavlinkSendAttitude(void)
{
    mavlink_msg_attitude_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(),
        DECIDEGREES_TO_RADIANS(attitude.values.roll),
        DECIDEGREES_TO_RADIANS(-attitude.values.pitch),
        DECIDEGREES_TO_RADIANS(attitude.values.yaw),
        0,
        0,
        0);
    mavlinkSendMavMsg(true);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 5, transmitCounter);  //!< Attitude TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static bool mavlinkSendHeartbeatBypass = false;

static void mavlinkSendHeartbeat(void)
{
    uint8_t mavModes = MAV_MODE_MANUAL_DISARMED;
    if (ARMING_FLAG(ARMED))
        mavModes |= MAV_MODE_MANUAL_ARMED;

    uint8_t mavSystemType;
    switch (mixerConfig()->mixerMode)
    {
        case MIXER_TRI:
            mavSystemType = MAV_TYPE_TRICOPTER;
            break;
        case MIXER_QUADP:
        case MIXER_QUADX:
        case MIXER_Y4:
        case MIXER_VTAIL4:
            mavSystemType = MAV_TYPE_QUADROTOR;
            break;
        case MIXER_Y6:
        case MIXER_HEX6:
        case MIXER_HEX6X:
            mavSystemType = MAV_TYPE_HEXAROTOR;
            break;
        case MIXER_OCTOX8:
        case MIXER_OCTOX8P:
        case MIXER_OCTOFLATP:
        case MIXER_OCTOFLATX:
            mavSystemType = MAV_TYPE_OCTOROTOR;
            break;
        case MIXER_FLYING_WING:
        case MIXER_AIRPLANE:
        case MIXER_CUSTOM_AIRPLANE:
            mavSystemType = MAV_TYPE_FIXED_WING;
            break;
        case MIXER_HELI_120_CCPM:
        case MIXER_HELI_90_DEG:
            mavSystemType = MAV_TYPE_HELICOPTER;
            break;
        default:
            mavSystemType = MAV_TYPE_GENERIC;
            break;
    }

    const uint32_t mavCustomMode = mavlinkComputeCustomMode();
    if (mavCustomMode != BF_MAV_MODE_ACRO) {
        mavModes |= MAV_MODE_FLAG_STABILIZE_ENABLED;
    }

    uint8_t mavSystemState = 0;
    if (ARMING_FLAG(ARMED)) {
        if (failsafeIsActive()) {
            mavSystemState = MAV_STATE_CRITICAL;
        }
        else {
            mavSystemState = MAV_STATE_ACTIVE;
        }
    }
    else {
        mavSystemState = MAV_STATE_STANDBY;
    }

    mavlink_msg_heartbeat_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        mavSystemType,
        MAV_AUTOPILOT_GENERIC,
        mavModes,
        mavCustomMode,
        mavSystemState);
    if (mavlinkSendHeartbeatBypass) {
        const uint16_t length = mavlink_msg_to_send_buffer(mavBuffer, &mavMsg);
        if (serialTxBytesFree(mavlinkPort) >= length) {
            for (uint16_t i = 0; i < length; i++) {
                serialWrite(mavlinkPort, mavBuffer[i]);
            }
            lastTelemetrySendOk = true;
        } else {
            lastTelemetrySendOk = false;
        }
    } else {
        mavlinkSendMavMsg(true);
    }

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 6, transmitCounter);  //!< Heartbeat TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

static void mavlinkSendHUD(void)
{
    float mavAltitude = 0;
    float mavGroundSpeed = 0;
    float mavAirSpeed = 0;
    float mavClimbRate = 0;

#if defined(USE_GPS)
    if (sensors(SENSOR_GPS) && STATE(GPS_FIX)) {
        mavGroundSpeed = gpsSol.groundSpeed / 100.0f;
    }
#endif

    mavAltitude = getEstimatedAltitudeCm() / 100.0f;

    mavlink_msg_vfr_hud_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        mavAirSpeed,
        mavGroundSpeed,
        headingOrScaledMilliAmpereHoursDrawn(),
        scaleRangef(constrainf(rcGetChannel(THROTTLE), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX, 0, 100),
        mavAltitude,
        mavClimbRate);
    mavlinkSendMavMsg(true);
}

static void mavlinkSendBatteryStatus(void)
{
    uint16_t voltages[MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN];
    uint16_t voltagesExt[MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN];
    memset(voltages, 0xff, sizeof(voltages));
    memset(voltagesExt, 0, sizeof(voltagesExt));

    int16_t batteryAmperage = -1;
    int32_t amperageConsumed = -1;
    int8_t batteryRemaining = -1;

    if (getBatteryState() < BATTERY_NOT_PRESENT) {
        if (isBatteryVoltageConfigured()) {
            const uint8_t batteryCellCount = getBatteryCellCount();
            if (batteryCellCount > 0 && telemetryConfig()->report_cell_voltage) {
                const uint32_t cellMv = (uint32_t)getBatteryAverageCellVoltage() * 10U;
                const uint16_t clampedCellMv = (cellMv >= UINT16_MAX) ? (UINT16_MAX - 1U) : (uint16_t)cellMv;
                for (int cell = 0; cell < batteryCellCount && cell < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN + MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN; cell++) {
                    if (cell < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN) {
                        voltages[cell] = clampedCellMv;
                    } else {
                        voltagesExt[cell - MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN] = clampedCellMv;
                    }
                }
            } else {
                const uint32_t totalMv = (uint32_t)getBatteryVoltage() * 10U;
                voltages[0] = (totalMv >= UINT16_MAX) ? (UINT16_MAX - 1U) : (uint16_t)totalMv;
            }
            const uint8_t remaining = calculateBatteryPercentageRemaining();
            batteryRemaining = (remaining > 100U) ? 100 : (int8_t)remaining;
        }
        if (isAmperageConfigured()) {
            const int32_t currentCa = getAmperage();
            batteryAmperage = (currentCa < 0) ? 0 : ((currentCa > INT16_MAX) ? INT16_MAX : (int16_t)currentCa);
            amperageConsumed = getMAhDrawn();
        }
    }

    int16_t temperature = INT16_MAX;

    mavlink_msg_battery_status_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &mavMsg,
        0,
        0,
        0,
        temperature,
        voltages,
        batteryAmperage,
        amperageConsumed,
        -1,
        batteryRemaining,
        0,
        MAV_BATTERY_CHARGE_STATE_UNDEFINED,
        voltagesExt,
        0,
        0
    );

    mavlinkSendMavMsg(true);

    // Packets transmit counter to debug actual data rate
    static uint32_t transmitCounter = 0;
    DEBUG_SET(DEBUG_MAVLINK_TELEMETRY, 7, transmitCounter);  //!< Battery Status TX Count
    transmitCounter = (transmitCounter + 1) % 100;
}

#ifdef USE_ARIES_MAVLINK_GROUND_LOG
static void mavlinkSendGroundLogImu(void)
{
    const bool haveAcc = sensors(SENSOR_ACC) && acc.dev.acc_1G != 0;
    const bool haveGyro = sensors(SENSOR_GYRO);
    if (!haveAcc && !haveGyro) {
        return;
    }

    const float accToMps2 = haveAcc ? acc.dev.acc_1G_rec * 9.80665f : 0.0f;
    const float dpsToRad = 0.01745329252f;
    const uint16_t valid = (haveAcc ? HIGHRES_IMU_UPDATED_XACC | HIGHRES_IMU_UPDATED_YACC | HIGHRES_IMU_UPDATED_ZACC : 0)
        | (haveGyro ? HIGHRES_IMU_UPDATED_XGYRO | HIGHRES_IMU_UPDATED_YGYRO | HIGHRES_IMU_UPDATED_ZGYRO : 0);
    mavlink_msg_highres_imu_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        (uint64_t)millis() * 1000U,
        haveAcc ? acc.accADC.x * accToMps2 : 0.0f,
        haveAcc ? acc.accADC.y * accToMps2 : 0.0f,
        haveAcc ? acc.accADC.z * accToMps2 : 0.0f,
        haveGyro ? gyro.gyroADC[X] * dpsToRad : 0.0f,
        haveGyro ? gyro.gyroADC[Y] * dpsToRad : 0.0f,
        haveGyro ? gyro.gyroADC[Z] * dpsToRad : 0.0f,
        0, 0, 0, 0, 0, 0, 0, valid, 0);
    mavlinkSendMavMsg(true);
}

static void mavlinkSendGroundLogMotors(void)
{
    mavlink_msg_servo_output_raw_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        micros(), 0,
        ariesPwmMotorCommandUs(0), ariesPwmMotorCommandUs(1),
        ariesPwmMotorCommandUs(2), ariesPwmMotorCommandUs(3),
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    mavlinkSendMavMsg(true);
}

static void mavlinkSendGroundLogFailsafe(void)
{
    static const char name[10] = "failsafe";
    mavlink_msg_named_value_int_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &mavMsg,
        millis(), name, failsafePhase());
    mavlinkSendMavMsg(true);
}
#endif

/* MAVLink telemetry output data messages
* updateInterval values are UINT32_MAX-initialized and populated from CLI settings via configureMAVLinkOutputMessagesIntervals()
* The CLI commands set rates for the messages streams groups
* The MAV_CMD_SET_MESSAGE_INTERVAL handler will set the update time for any message individually by message id from the GCS command
*/
static mavlinkTelemetryOutputMessage_t mavTelemetryOutputMessages[] = {
    {
        .id = MAVLINK_MSG_ID_SYS_STATUS,
        .stream = MAV_DATA_STREAM_EXTENDED_STATUS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendSystemStatus,
    },
    {
        .id = MAVLINK_MSG_ID_RC_CHANNELS_RAW,
        .stream = MAV_DATA_STREAM_RC_CHANNELS,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendRCChannelsAndRSSI,
    },
#ifdef USE_GPS
    {
        .id = MAVLINK_MSG_ID_GPS_RAW_INT,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsRaw,
    },
    {
        .id = MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsGlobalPosition,
    },
    {
        .id = MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendGpsGlobalOrigin,
    },
    {
        .id = MAVLINK_MSG_ID_HOME_POSITION,
        .stream = MAV_DATA_STREAM_POSITION,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHomePosition,
    },
#endif
    {
        .id = MAVLINK_MSG_ID_ATTITUDE,
        .stream = MAV_DATA_STREAM_EXTRA1,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendAttitude,
    },
    {
        .id = MAVLINK_MSG_ID_HEARTBEAT,
        .stream = MAV_DATA_STREAM_EXTRA2,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHeartbeat,
    },
    {
        .id = MAVLINK_MSG_ID_VFR_HUD,
        .stream = MAV_DATA_STREAM_EXTRA2,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendHUD,
    },
    {
        .id = MAVLINK_MSG_ID_BATTERY_STATUS,
        .stream = MAV_DATA_STREAM_EXTRA3,
        .updateInterval = UINT32_MAX,
        .updateTime = 0,
        .sendMessageFunc = mavlinkSendBatteryStatus,
    },
#ifdef USE_ARIES_MAVLINK_GROUND_LOG
    {
        .id = MAVLINK_MSG_ID_HIGHRES_IMU,
        .stream = MAV_DATA_STREAM_RAW_SENSORS,
        .updateInterval = UINT32_MAX,
        .sendMessageFunc = mavlinkSendGroundLogImu,
    },
    {
        .id = MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
        .stream = MAV_DATA_STREAM_RAW_SENSORS,
        .updateInterval = UINT32_MAX,
        .sendMessageFunc = mavlinkSendGroundLogMotors,
    },
    {
        .id = MAVLINK_MSG_ID_NAMED_VALUE_INT,
        .stream = MAV_DATA_STREAM_RAW_SENSORS,
        .updateInterval = UINT32_MAX,
        .sendMessageFunc = mavlinkSendGroundLogFailsafe,
    },
#endif
};
#define TELEMETRIES_OUTPUT_MESSAGES_COUNT ARRAYLEN(mavTelemetryOutputMessages)

static uint32_t getConfigStreamUpdateInterval(uint8_t stream) {
    uint32_t rate = 0;
    uint32_t updateInterval;

    switch (stream) {
#ifdef USE_ARIES_MAVLINK_GROUND_LOG
    case MAV_DATA_STREAM_RAW_SENSORS:
        rate = 10;
        break;
#endif
    case MAV_DATA_STREAM_EXTENDED_STATUS:
        rate = telemetryConfig()->mavlink_extended_status_rate;
        break;
    case MAV_DATA_STREAM_RC_CHANNELS:
        rate = telemetryConfig()->mavlink_rc_channels_rate;
        break;
    case MAV_DATA_STREAM_EXTRA1:
        rate = telemetryConfig()->mavlink_extra1_rate;
        break;
    case MAV_DATA_STREAM_EXTRA2:
        rate = telemetryConfig()->mavlink_extra2_rate;
        break;
    case MAV_DATA_STREAM_EXTRA3:
        rate = telemetryConfig()->mavlink_extra3_rate;
        break;
    case MAV_DATA_STREAM_POSITION:
        rate = telemetryConfig()->mavlink_position_rate;
        break;
    }

    if (rate != 0) {
        updateInterval = 1000 / rate;
        if (updateInterval < MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS) {
            updateInterval = MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS;
        }
    } else {
        updateInterval = UINT32_MAX;
    }

    return updateInterval;
}

static void configureMAVLinkOutputMessagesIntervals(void)
{
    // Seed timers to avoid burst on enable
    timeMs_t nowMs = millis();

    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        mavTelemetryOutputMessages[i].updateInterval = getConfigStreamUpdateInterval(mavTelemetryOutputMessages[i].stream);
#if defined(ARIES)
        if (mavTelemetryOutputMessages[i].id == MAVLINK_MSG_ID_HEARTBEAT &&
            mavTelemetryOutputMessages[i].updateInterval == UINT32_MAX) {
            // BEHAVIOR_FIX(HD3-08): was silencing HEARTBEAT permanently when mavlink_extra2_rate==0; revert this commit to restore
            mavTelemetryOutputMessages[i].updateInterval = 1000U;
        }
#endif
        // Phase offset (3*i) staggers transmissions across ~15ms to reduce TX buffer spikes
        if (mavTelemetryOutputMessages[i].updateInterval != UINT32_MAX) {
            mavTelemetryOutputMessages[i].updateTime =  nowMs + mavTelemetryOutputMessages[i].updateInterval + 3 * i;
        }
    }
}

// A return value of -1 indicates this stream is disabled, 0 indicates it is not available, > 0 indicates the interval at which it is sent.
static int32_t getMessageUpdateInterval(uint32_t messageId)
{
    int32_t updateIntervalUs = 0;
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        if (mavTelemetryOutputMessages[i].id == messageId) {
            const uint32_t updateIntervalMs = mavTelemetryOutputMessages[i].updateInterval;
            if (updateIntervalMs == UINT32_MAX) {
                updateIntervalUs = -1;
            } else if (updateIntervalMs > (uint32_t)(INT32_MAX / 1000)) {
                updateIntervalUs = INT32_MAX;
            } else {
                updateIntervalUs = (int32_t)(updateIntervalMs * 1000U);
            }
            break;
        }
    }
    return updateIntervalUs;
}

// Set intervalMs update interval for MAVLink message
// If intervalMs == 0, then set default value from config
// If intervalMs == UINT32_MAX, then switch off message send
static bool setMessageUpdateInterval(uint32_t messageId, uint32_t intervalMs)
{
    for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
        if (mavTelemetryOutputMessages[i].id == messageId) {
            if (intervalMs == 0) { // Set default value
                intervalMs = getConfigStreamUpdateInterval(mavTelemetryOutputMessages[i].stream);
            }
            if(intervalMs < MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS) {
                intervalMs = MIN_MAVLINK_TELEMETRY_UPDATE_INTERVAL_MS;
            }
            mavTelemetryOutputMessages[i].updateInterval = intervalMs;
            return true;
        }
    }
    return false;
}

static void processMAVLinkTelemetry(void)
{
    const timeMs_t currentTimeMs = millis();
    const uint16_t start = nextTelemetryIndex;
    for (uint16_t step = 0; step < TELEMETRIES_OUTPUT_MESSAGES_COUNT; step++) {
        const uint16_t i = (uint16_t)((start + step) % TELEMETRIES_OUTPUT_MESSAGES_COUNT);
        if (mavTelemetryOutputMessages[i].updateInterval != UINT32_MAX && mavTelemetryOutputMessages[i].sendMessageFunc != NULL) {
            if (cmpTimeMs(currentTimeMs, mavTelemetryOutputMessages[i].updateTime) >= 0) {
                lastTelemetrySendOk = true;
                mavTelemetryOutputMessages[i].sendMessageFunc();
                nextTelemetryIndex = (uint16_t)((i + 1U) % TELEMETRIES_OUTPUT_MESSAGES_COUNT);
                if (!lastTelemetrySendOk) {
                    // Defer remaining periodic telemetry to next tick without advancing schedule.
                    break;
                }
                mavTelemetryOutputMessages[i].updateTime = currentTimeMs + mavTelemetryOutputMessages[i].updateInterval;
            }
        }
    }
}

// A MAVLink receiver link is bidirectional, so telemetry rides on the RX port
// without a provider slot, as CRSF does; a configured provider still wins.
static bool mavlinkTelemetryOnRxPort(void)
{
#ifdef USE_SERIALRX_MAVLINK
    if (telemetryPort == SERIAL_PORT_NONE && rxRuntimeState.serialrxProvider == SERIALRX_MAVLINK) {
        return true;
    }
#endif
    return telemetryPort != SERIAL_PORT_NONE && telemetryCheckRxPortShared(telemetryPort, rxRuntimeState.serialrxProvider);
}

void checkMAVLinkTelemetryState(void)
{
    if (mavlinkTelemetryOnRxPort()) {
        if (!mavlinkTelemetryEnabled && telemetrySharedPort != NULL) {
            mavlinkPort = telemetrySharedPort;
            lastArmingDisableFlags = 0;
            mavlinkPortOwned = false;
            mavlinkTelemetryEnabled = true;
            configureMAVLinkOutputMessagesIntervals();
        }
    } else {
        bool newTelemetryEnabledValue = telemetryDetermineEnabledState(mavlinkPortSharing);

        if (newTelemetryEnabledValue == mavlinkTelemetryEnabled) {
            return;
        }

        if (newTelemetryEnabledValue) {
            configureMAVLinkTelemetryPort();
            configureMAVLinkOutputMessagesIntervals();
        } else {
            freeMAVLinkTelemetryPort();
        }
    }
}

void handleMAVLinkTelemetry(void)
{
    if (!mavlinkTelemetryEnabled || !mavlinkPort) {
        return;
    }

    mavlinkFlushTxQueue();

#ifndef USE_SERIALRX_MAVLINK
    mavlinkProcessIncoming();
#else
    if (telemetrySharedPort != NULL && rxRuntimeState.serialrxProvider == SERIALRX_MAVLINK) {
        mavlinkProcessQueueMessages();
    } else {
        mavlinkProcessIncoming();
    }
#endif
#if ENABLE_TELEMETRY_MAVLINK_MISSION
    mavMissionUpdate(millis());
#endif
#if ENABLE_TELEMETRY_MAVLINK_LOG
    mavLogUpdate(millis());
#endif

    if (mavTxQueueUsed() > 0U) {
        mavlinkFlushTxQueue();
        if (mavTxQueueUsed() > 0U) {
            // Keep heartbeat alive directly when a bulk frame is backpressured at queue head (RT2-05).
            const timeMs_t currentTimeMs = millis();
            for (uint16_t i = 0; i < TELEMETRIES_OUTPUT_MESSAGES_COUNT; i++) {
                if (mavTelemetryOutputMessages[i].id == MAVLINK_MSG_ID_HEARTBEAT &&
                    mavTelemetryOutputMessages[i].updateInterval != UINT32_MAX &&
                    cmpTimeMs(currentTimeMs, mavTelemetryOutputMessages[i].updateTime) >= 0) {
                    mavlinkSendHeartbeatBypass = true;
                    mavlinkSendHeartbeat();
                    mavlinkSendHeartbeatBypass = false;
                    if (lastTelemetrySendOk) {
                        mavTelemetryOutputMessages[i].updateTime = currentTimeMs + mavTelemetryOutputMessages[i].updateInterval;
                    }
                    break;
                }
            }
            return;
        }
    }

    bool shouldSendTelemetry = false;
    uint32_t now = micros();
    if (isValidMavlinkTxBuffer()) {
        shouldSendTelemetry = shouldSendMavlinkTelemetry();
    } else if ((now - lastMavlinkMessageTime) >= TELEMETRY_MAVLINK_DELAY) {
        shouldSendTelemetry = true;
    }

    if (shouldSendTelemetry) {
        processMAVLinkTelemetry();
        mavlinkProcessArmingStatusText();
        lastMavlinkMessageTime = now;
    }
}

#endif
