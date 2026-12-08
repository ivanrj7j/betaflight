/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

extern "C" {
    #include "platform.h"

    #include "fc/runtime_config.h"
    #include "io/gps.h"
    #include "pg/autopilot.h"
    // flight_plan.h uses the C11 spelling, which g++ does not accept in C++.
    #define _Static_assert static_assert
    #include "pg/flight_plan.h"
    #undef _Static_assert
    #include "flight/flight_plan_nav.h"
    #include "telemetry/mavlink_mission.h"

    uint16_t flightModeFlags = 0;
    uint8_t stateFlags = 0;
    gpsLocation_t GPS_home_llh;
    gpsSolutionData_t gpsSol;

    // Executor mock state, driven by the tests.
    static bool s_navActive = false;
    static bool s_navInjected = false;
    static flightPlanNavState_e s_navState = FP_NAV_IDLE;
    static uint8_t s_navIndex = 0;
    static int s_setCurrentArg = -1;
    static int s_saveCalls = 0;
    static uint32_t s_millis = 0;
    static flightPlanWaypointReachedFn s_reachedListener = nullptr;

    bool flightPlanNavIsActive(void) { return s_navActive; }
    bool flightPlanNavIsInjectedPlanActive(void) { return s_navInjected; }
    flightPlanNavState_e flightPlanNavGetState(void) { return s_navState; }
    uint8_t flightPlanNavGetCurrentIndex(void) { return s_navIndex; }
    bool flightPlanNavSetCurrentIndex(uint8_t index) { s_setCurrentArg = index; return true; }
    void flightPlanNavSetReachedListener(flightPlanWaypointReachedFn fn) { s_reachedListener = fn; }

    // Fixed orbit period so LOITER_TURNS <-> ORBIT conversion is deterministic.
    uint16_t flightPlanNavOrbitPeriodDs(uint16_t) { return 250; }
#ifdef USE_WING
    float autopilotWingLoiterRadiusM(void) { return 60.0f; }
#endif

    void saveConfigAndNotify(void) { s_saveCalls++; }
    uint32_t millis(void) { return s_millis; }

    // Capture every message the module transmits.
    static std::vector<mavlink_message_t> *s_sent = nullptr;
    void mavlinkSendMessage(mavlink_message_t *msg) { if (s_sent) { s_sent->push_back(*msg); } }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// GCS identity for messages fed to the module.
static const uint8_t GCS_SYS = 255;
static const uint8_t GCS_COMP = 190;

class MavlinkMissionTest : public ::testing::Test {
protected:
    std::vector<mavlink_message_t> sent;

    void SetUp() override {
        flightModeFlags = 0;
        stateFlags = 0;
        memset(&GPS_home_llh, 0, sizeof(GPS_home_llh));
        GPS_home_llh.altCm = 10000;
        ENABLE_STATE(GPS_FIX_HOME);
        memset(&gpsSol, 0, sizeof(gpsSol));

        autopilotConfig_t *cfg = autopilotConfigMutable();
        memset(cfg, 0, sizeof(*cfg));
        cfg->waypointHoldRadius = 800; // 8 m

        flightPlanConfig_t *plan = flightPlanConfigMutable();
        memset(plan, 0, sizeof(*plan));

        s_navActive = false;
        s_navInjected = false;
        s_navState = FP_NAV_IDLE;
        s_navIndex = 0;
        s_setCurrentArg = -1;
        s_saveCalls = 0;
        s_millis = 0;
        s_reachedListener = nullptr;

        sent.clear();
        s_sent = &sent;

        mavMissionInit();
    }

    void feed(const mavlink_message_t &msg, uint8_t system = GCS_SYS, uint8_t component = GCS_COMP) {
        mavlink_message_t copy = msg;
        copy.sysid = system;
        copy.compid = component;
        mavMissionHandleMessage(&copy);
    }

    const mavlink_message_t *lastOfType(uint32_t msgid) const {
        for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
            if (it->msgid == msgid) {
                return &(*it);
            }
        }
        return nullptr;
    }

    int countOfType(uint32_t msgid) const {
        int n = 0;
        for (const auto &m : sent) {
            if (m.msgid == msgid) { n++; }
        }
        return n;
    }

    // Drive one upload item and return the resulting item write.
    void sendItem(uint16_t seq, uint16_t command, uint16_t total,
                  float param1 = 0.0f, int32_t lat = 0, int32_t lon = 0, float alt = 0.0f,
                  float param4 = 0.0f, uint8_t frame = MAV_FRAME_GLOBAL_INT,
                  uint8_t missionType = MAV_MISSION_TYPE_MISSION, float param2 = 0.0f,
                  float param3 = 0.0f) {
        mavlink_message_t msg;
        mavlink_msg_mission_item_int_pack(GCS_SYS, GCS_COMP, &msg,
            1, 0, seq, frame, command, /*current*/ 0, /*autocontinue*/ 1,
            param1, param2, param3, param4, lat, lon, alt, missionType);
        (void)total;
        feed(msg);
    }

    void sendCount(uint16_t count) {
        mavlink_message_t msg;
        mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP, &msg,
            1, 0, count, MAV_MISSION_TYPE_MISSION, 0);
        feed(msg);
    }

    void expectMissionAck(uint8_t result) const {
        const auto *message = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
        ASSERT_NE(message, nullptr);
        mavlink_mission_ack_t ack{};
        mavlink_msg_mission_ack_decode(message, &ack);
        EXPECT_EQ(ack.target_system, GCS_SYS);
        EXPECT_EQ(ack.target_component, GCS_COMP);
        EXPECT_EQ(ack.mission_type, MAV_MISSION_TYPE_MISSION);
        EXPECT_EQ(ack.type, result);
    }

    void expectRequestedItem(uint16_t sequence) const {
        const auto *message = lastOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT);
        ASSERT_NE(message, nullptr);
        mavlink_mission_request_int_t request{};
        mavlink_msg_mission_request_int_decode(message, &request);
        EXPECT_EQ(request.target_system, GCS_SYS);
        EXPECT_EQ(request.target_component, GCS_COMP);
        EXPECT_EQ(request.mission_type, MAV_MISSION_TYPE_MISSION);
        EXPECT_EQ(request.seq, sequence);
    }

    void requestList() {
        mavlink_message_t message{};
        mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &message, 1, 0, MAV_MISSION_TYPE_MISSION);
        feed(message);
    }

    void requestItem(uint16_t seq, uint8_t component = GCS_COMP) {
        mavlink_message_t message{};
        mavlink_msg_mission_request_int_pack(GCS_SYS, component, &message, 1, 0, seq, MAV_MISSION_TYPE_MISSION);
        feed(message, GCS_SYS, component);
    }
};

TEST_F(MavlinkMissionTest, UploadWritesWaypointsToConfig)
{
    sendCount(3);
    // COUNT is answered with REQUEST_INT(0).
    const mavlink_message_t *req = lastOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT);
    ASSERT_NE(req, nullptr);
    mavlink_mission_request_int_t r;
    mavlink_msg_mission_request_int_decode(req, &r);
    EXPECT_EQ(r.seq, 0);

    sendItem(0, MAV_CMD_NAV_TAKEOFF, 3, 0.0f, 100, 200, 12.0f);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 3, 0.0f, 300, 400, 20.0f);
    sendItem(2, MAV_CMD_NAV_LAND, 3, 0.0f, 500, 600, 0.0f);

    // Final item is acked and the config is persisted.
    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_ACCEPTED);
    EXPECT_EQ(s_saveCalls, 1);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 3);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_TAKEOFF);
    EXPECT_EQ(plan->waypoints[1].type, WAYPOINT_TYPE_FLYBY);
    EXPECT_EQ(plan->waypoints[1].latitude, 300);
    EXPECT_EQ(plan->waypoints[1].longitude, 400);
    EXPECT_EQ(plan->waypoints[2].type, WAYPOINT_TYPE_LAND);
}

TEST_F(MavlinkMissionTest, UploadWaypointAcceptsNanYaw)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::quiet_NaN());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].type, WAYPOINT_TYPE_FLYBY);
}

TEST_F(MavlinkMissionTest, UploadWaypointRejectsInfiniteYaw)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 300, 400, 20.0f,
        std::numeric_limits<float>::infinity());

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadWaypointStillRejectsOtherNanParameters)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1,
        std::numeric_limits<float>::quiet_NaN(), 300, 400, 20.0f);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t result;
    mavlink_msg_mission_ack_decode(ack, &result);
    EXPECT_EQ(result.type, MAV_MISSION_INVALID);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
}

TEST_F(MavlinkMissionTest, UploadMapsLoiterTurnsToOrbitHold)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TURNS, 1, /*turns*/ 3.0f, 100, 200, 15.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(plan->waypoints[0].pattern, WAYPOINT_PATTERN_ORBIT);
    // 3 turns * 250 ds/turn (mocked orbit period) = 750 ds.
    EXPECT_EQ(plan->waypoints[0].duration, 750);
}

TEST_F(MavlinkMissionTest, UploadDefaultsPatternToNone)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_LOITER_TIME, 1, /*seconds*/ 5.0f, 100, 200, 15.0f);

    const flightPlanConfig_t *plan = flightPlanConfig();
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].type, WAYPOINT_TYPE_HOLD);
    EXPECT_EQ(plan->waypoints[0].pattern, WAYPOINT_PATTERN_NONE);
}

TEST_F(MavlinkMissionTest, UploadRejectedWhileAutopilotActive)
{
    flightModeFlags = AUTOPILOT_MODE;
    sendCount(2);

    const mavlink_message_t *ack = lastOfType(MAVLINK_MSG_ID_MISSION_ACK);
    ASSERT_NE(ack, nullptr);
    mavlink_mission_ack_t a;
    mavlink_msg_mission_ack_decode(ack, &a);
    EXPECT_EQ(a.type, MAV_MISSION_DENIED);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 0);
}

TEST_F(MavlinkMissionTest, AuditTel4_TerminalRtlCannotSilentlyCommitAPartialPlan)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0].latitude = 900;
    const auto saved = *plan;

    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 12.0f);
    ASSERT_NO_FATAL_FAILURE(expectRequestedItem(1));
    sendItem(1, MAV_CMD_NAV_RETURN_TO_LAUNCH, 2);

    expectMissionAck(MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(memcmp(plan, &saved, sizeof(saved)), 0);
}

TEST_F(MavlinkMissionTest, AuditTel4_RtlOnlyCannotClearTheSavedPlan)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0].latitude = 900;

    sendCount(1);
    sendItem(0, MAV_CMD_NAV_RETURN_TO_LAUNCH, 1);

    expectMissionAck(MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 900);
}

TEST_F(MavlinkMissionTest, AuditTel5_FinalItemAfterModeEntryPreservesTheActivePlan)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0].latitude = 900;
    const auto saved = *plan;
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 100, 200, 12.0f);
    ASSERT_NO_FATAL_FAILURE(expectRequestedItem(1));
    ASSERT_EQ(s_saveCalls, 0);

    flightModeFlags = AUTOPILOT_MODE;
    s_navActive = true;
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0.0f, 300, 400, 20.0f);

    expectMissionAck(MAV_MISSION_DENIED);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(memcmp(plan, &saved, sizeof(saved)), 0);
    EXPECT_EQ(s_setCurrentArg, -1);

    flightModeFlags = 0;
    s_navActive = false;
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0.0f, 700, 800, 15.0f);
    expectMissionAck(MAV_MISSION_ACCEPTED);
    EXPECT_EQ(s_saveCalls, 1);
    ASSERT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 700);
}

static waypoint_t makeWaypoint(int32_t lat, int32_t lon, int32_t altCm, uint8_t type,
                               uint8_t pattern = WAYPOINT_PATTERN_NONE, uint16_t durationDs = 0)
{
    waypoint_t wp = {};
    wp.latitude = lat;
    wp.longitude = lon;
    wp.altitude = altCm;
    wp.duration = durationDs;
    wp.type = type;
    wp.pattern = pattern;
    return wp;
}

TEST_F(MavlinkMissionTest, Phase8_FiveItems_PublishAndPersistOnlyAfterFinalItem)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    sendCount(5);
    for (uint16_t seq = 0; seq < 5; ++seq) {
        SCOPED_TRACE(seq);
        expectRequestedItem(seq);
        EXPECT_EQ(plan->waypointCount, 1);
        EXPECT_EQ(plan->waypoints[0].latitude, 123);
        EXPECT_EQ(s_saveCalls, 0);
        EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ACK), 0);
        sendItem(seq, MAV_CMD_NAV_WAYPOINT, 5, 0, -470000000 + seq, 810000000 + seq, 20 + seq);
    }
    expectMissionAck(MAV_MISSION_ACCEPTED);
    ASSERT_EQ(plan->waypointCount, 5);
    EXPECT_EQ(s_saveCalls, 1);
    for (uint16_t seq = 0; seq < 5; ++seq) {
        EXPECT_EQ(plan->waypoints[seq].latitude, -470000000 + seq);
        EXPECT_EQ(plan->waypoints[seq].longitude, 810000000 + seq);
    }
}

TEST_F(MavlinkMissionTest, Phase8_LastItemInvalid_RetainsEntireCommittedMission)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0, 900000001, 200, 19);

    expectMissionAck(MAV_MISSION_INVALID_PARAM5_X);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 123);
    EXPECT_EQ(plan->waypoints[0].longitude, -456);
    EXPECT_EQ(plan->waypoints[0].altitude, 900);
}

TEST_F(MavlinkMissionTest, Phase8_OverCapacity_DeniesWithoutChangingCommittedMission)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    sendCount(MAX_WAYPOINTS + 1);
    expectMissionAck(MAV_MISSION_NO_SPACE);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 0);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 123);
}

TEST_F(MavlinkMissionTest, Phase8_ExactlyCapacity_AcceptsAllSignedCoordinateLimits)
{
    sendCount(MAX_WAYPOINTS);
    for (uint16_t seq = 0; seq < MAX_WAYPOINTS; ++seq) {
        SCOPED_TRACE(seq);
        expectRequestedItem(seq);
        const int sign = seq % 2 ? -1 : 1;
        sendItem(seq, MAV_CMD_NAV_WAYPOINT, MAX_WAYPOINTS, 0,
            sign * 900000000, -sign * 1800000000, 19);
    }
    expectMissionAck(MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, MAX_WAYPOINTS);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].longitude, -1800000000);
    EXPECT_EQ(flightPlanConfig()->waypoints[1].longitude, 1800000000);
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, Phase8_WrongTarget_IsSilentAndDoesNotChangeCommittedMission)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    mavlink_message_t message{};
    mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP, &message,
        2, 0, 0, MAV_MISSION_TYPE_MISSION, 0);
    feed(message);
    mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP, &message,
        1, MAV_COMP_ID_AUTOPILOT1 + 1, 0, MAV_MISSION_TYPE_MISSION, 0);
    feed(message);

    EXPECT_TRUE(sent.empty());
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 123);
}

TEST_F(MavlinkMissionTest, Phase8_FutureAndDuplicateItems_RequestExpectedSequence)
{
    sendCount(2);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 2);
    expectRequestedItem(0);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 300, 400, 21);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ACK), 0);
    expectRequestedItem(1);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0, 500, 600, 22);
    expectMissionAck(MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 2);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].latitude, 100);
    EXPECT_EQ(flightPlanConfig()->waypoints[1].latitude, 500);
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, Phase8_RivalPeerCannotReplaceActiveUpload)
{
    sendCount(2);
    mavlink_message_t rival{};
    mavlink_msg_mission_count_pack(GCS_SYS, GCS_COMP + 1, &rival,
        1, 0, 1, MAV_MISSION_TYPE_MISSION, 0);
    feed(rival, GCS_SYS, GCS_COMP + 1);

    // A competing sender may receive BUSY/DENIED or be ignored. The original
    // sender must still own the upload and receive its own requests and ACK.
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);
    expectRequestedItem(1);
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0, 300, 400, 21);
    expectMissionAck(MAV_MISSION_ACCEPTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 2);
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, Phase8_RetryBudgetAcrossClockWrap_AbortsWithoutLosingCommittedMission)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    const uint32_t startMs = UINT32_MAX - 500;
    s_millis = startMs;
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);

    mavMissionUpdate(startMs + 1499U);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 2);
    for (uint32_t attempt = 1; attempt <= 5; ++attempt) {
        mavMissionUpdate(startMs + attempt * 1500U);
        expectRequestedItem(1);
        EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 2 + static_cast<int>(attempt));
    }
    mavMissionUpdate(startMs + 9000U);
    expectMissionAck(MAV_MISSION_OPERATION_CANCELLED);
    EXPECT_EQ(s_saveCalls, 0);
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 123);
}

TEST_F(MavlinkMissionTest, DownloadEncodesWaypointsRoundTrip)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 3;
    plan->waypoints[0] = makeWaypoint(100, 200, 1200, WAYPOINT_TYPE_TAKEOFF);
    plan->waypoints[1] = makeWaypoint(300, 400, 2000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 300 /* 30 s */);
    plan->waypoints[2] = makeWaypoint(500, 600, 0, WAYPOINT_TYPE_LAND);

    // REQUEST_LIST -> COUNT.
    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    const mavlink_message_t *cnt = lastOfType(MAVLINK_MSG_ID_MISSION_COUNT);
    ASSERT_NE(cnt, nullptr);
    mavlink_mission_count_t mc;
    mavlink_msg_mission_count_decode(cnt, &mc);
    EXPECT_EQ(mc.count, 3);

    auto requestItem = [&](uint16_t seq) -> uint16_t {
        mavlink_message_t req;
        mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, seq, MAV_MISSION_TYPE_MISSION);
        feed(req);
        const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
        EXPECT_NE(item, nullptr);
        mavlink_mission_item_int_t it;
        mavlink_msg_mission_item_int_decode(item, &it);
        EXPECT_EQ(it.seq, seq);
        return it.command;
    };

    EXPECT_EQ(requestItem(0), MAV_CMD_NAV_TAKEOFF);
    EXPECT_EQ(requestItem(1), MAV_CMD_NAV_LOITER_TURNS); // ORBIT hold -> LOITER_TURNS
    EXPECT_EQ(requestItem(2), MAV_CMD_NAV_LAND);
}

TEST_F(MavlinkMissionTest, Phase8_InvalidCoordinatesAltitudeFrameAndCommand_RejectWithoutSaving)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const struct {
        int32_t lat;
        int32_t lon;
        float altitude;
        uint8_t frame;
        uint16_t command;
        uint8_t result;
    } cases[] = {
        {-900000001, 0, 10, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM5_X},
        {900000001, 0, 10, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM5_X},
        {0, -1800000001, 10, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM6_Y},
        {0, 1800000001, 10, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM6_Y},
        {0, 0, nan, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM7},
        {0, 0, inf, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM7},
        {0, 0, -inf, MAV_FRAME_GLOBAL_INT, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_INVALID_PARAM7},
        {0, 0, 10, MAV_FRAME_LOCAL_NED, MAV_CMD_NAV_WAYPOINT, MAV_MISSION_UNSUPPORTED_FRAME},
        {0, 0, 10, MAV_FRAME_GLOBAL_INT, UINT16_MAX, MAV_MISSION_UNSUPPORTED},
    };
    for (const auto &entry : cases) {
        SCOPED_TRACE(&entry - cases);
        sent.clear();
        sendCount(1);
        expectRequestedItem(0);
        sendItem(0, entry.command, 1, 0, entry.lat, entry.lon, entry.altitude, 0, entry.frame);
        expectMissionAck(entry.result);
        EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
        EXPECT_EQ(s_saveCalls, 0);
    }
}

TEST_F(MavlinkMissionTest, Phase8_RelativeAltitude_RequiresHomeAndAddsSignedOffsetOnce)
{
    DISABLE_STATE(GPS_FIX_HOME);
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0, 100, -200, -2.5f, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    expectMissionAck(MAV_MISSION_INVALID);
    EXPECT_EQ(s_saveCalls, 0);

    sent.clear();
    ENABLE_STATE(GPS_FIX_HOME);
    GPS_home_llh.altCm = 10000;
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0, 100, -200, -2.5f, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    expectMissionAck(MAV_MISSION_ACCEPTED);
    ASSERT_EQ(flightPlanConfig()->waypointCount, 1);
    EXPECT_EQ(flightPlanConfig()->waypoints[0].altitude, 9750);
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, Phase8_ZeroCount_ProducesEmptyDownloadAndNoExtraSave)
{
    flightPlanConfigMutable()->waypointCount = 1;
    sendCount(0);
    expectMissionAck(MAV_MISSION_ACCEPTED);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_REQUEST_INT), 0);
    EXPECT_EQ(s_saveCalls, 1);

    sent.clear();
    requestList();
    const auto *message = lastOfType(MAVLINK_MSG_ID_MISSION_COUNT);
    ASSERT_NE(message, nullptr);
    mavlink_mission_count_t count{};
    mavlink_msg_mission_count_decode(message, &count);
    EXPECT_EQ(count.count, 0);
    EXPECT_EQ(count.target_system, GCS_SYS);
    EXPECT_EQ(count.target_component, GCS_COMP);
    EXPECT_EQ(count.mission_type, MAV_MISSION_TYPE_MISSION);
    requestItem(0);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 0);
    EXPECT_EQ(s_saveCalls, 1);
}

TEST_F(MavlinkMissionTest, Phase8_Download_ResendsSameItemAndIgnoresWrongPeer)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 2;
    plan->waypoints[0] = makeWaypoint(-188, 211, -325, WAYPOINT_TYPE_FLYBY);
    plan->waypoints[1] = makeWaypoint(250, -420, 1100, WAYPOINT_TYPE_FLYBY);
    requestList();

    requestItem(0, GCS_COMP + 1);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 0);
    for (uint16_t seq : {0, 0, 1}) {
        sent.clear();
        requestItem(seq);
        ASSERT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 1);
        mavlink_mission_item_int_t item{};
        mavlink_msg_mission_item_int_decode(lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), &item);
        EXPECT_EQ(item.seq, seq);
        EXPECT_EQ(item.target_system, GCS_SYS);
        EXPECT_EQ(item.target_component, GCS_COMP);
        EXPECT_EQ(item.x, plan->waypoints[seq].latitude);
        EXPECT_EQ(item.y, plan->waypoints[seq].longitude);
        EXPECT_NEAR(item.z, static_cast<float>(plan->waypoints[seq].altitude) / 100.0f, 0.001f);
    }
    EXPECT_EQ(s_saveCalls, 0);
}

TEST_F(MavlinkMissionTest, Phase8_DownloadIdleExpiry_AllowsFreshRequestListAcrossClockWrap)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(101, 201, 321, WAYPOINT_TYPE_FLYBY);
    const uint32_t start = UINT32_MAX - 2000;
    s_millis = start;
    requestList();

    s_millis = start + 4999U;
    mavMissionUpdate(s_millis);
    requestItem(0);
    ASSERT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 1);

    s_millis += 5000U;
    mavMissionUpdate(s_millis);
    requestItem(0);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 1);
    requestList();
    requestItem(0);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT), 2);
    EXPECT_EQ(s_saveCalls, 0);
}

TEST_F(MavlinkMissionTest, Phase8_CancelledUpload_DoesNotAcceptLateItemOrLosePriorMission)
{
    auto *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(123, -456, 900, WAYPOINT_TYPE_FLYBY);
    sendCount(2);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 2, 0, 100, 200, 19);
    mavlink_message_t cancellation{};
    mavlink_msg_mission_ack_pack(GCS_SYS, GCS_COMP, &cancellation,
        1, 0, MAV_MISSION_OPERATION_CANCELLED, MAV_MISSION_TYPE_MISSION, 0);
    feed(cancellation);
    sent.clear();
    sendItem(1, MAV_CMD_NAV_WAYPOINT, 2, 0, 300, 400, 20);

    EXPECT_TRUE(sent.empty());
    EXPECT_EQ(plan->waypointCount, 1);
    EXPECT_EQ(plan->waypoints[0].latitude, 123);
    EXPECT_EQ(s_saveCalls, 0);
}

TEST_F(MavlinkMissionTest, Phase8_UnexpectedMissionType_DoesNotCommitOrPublish)
{
    sendCount(1);
    sendItem(0, MAV_CMD_NAV_WAYPOINT, 1, 0, 100, 200, 19, 0,
             MAV_FRAME_GLOBAL_INT, MAV_MISSION_TYPE_RALLY);
    expectMissionAck(MAV_MISSION_UNSUPPORTED);
    EXPECT_EQ(flightPlanConfig()->waypointCount, 0);
    EXPECT_EQ(s_saveCalls, 0);
}

TEST_F(MavlinkMissionTest, Phase8_CurrentMessage_ReportsEmptyReadyActiveAndCompleteAtOneHertz)
{
    struct State {
        uint8_t count;
        bool active;
        flightPlanNavState_e navState;
        uint8_t index;
        uint8_t reportedState;
        uint16_t reportedSequence;
    };
    const State states[] = {
        {0, false, FP_NAV_IDLE, 0, MISSION_STATE_NO_MISSION, 0},
        {5, false, FP_NAV_IDLE, 3, MISSION_STATE_NOT_STARTED, 0},
        {5, true, FP_NAV_TARGETING, 2, MISSION_STATE_ACTIVE, 2},
        {5, true, FP_NAV_COMPLETE, 4, MISSION_STATE_COMPLETE, 4},
    };
    for (const auto &state : states) {
        SCOPED_TRACE(state.reportedState);
        flightPlanConfigMutable()->waypointCount = state.count;
        s_navActive = state.active;
        s_navState = state.navState;
        s_navIndex = state.index;
        sent.clear();
        mavMissionUpdate(s_millis + 999);
        EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_CURRENT), 0);
        s_millis += 1000;
        mavMissionUpdate(s_millis);
        mavMissionUpdate(s_millis);
        ASSERT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_CURRENT), 1);
        mavlink_mission_current_t current{};
        mavlink_msg_mission_current_decode(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), &current);
        EXPECT_EQ(current.seq, state.reportedSequence);
        EXPECT_EQ(current.total, state.count);
        EXPECT_EQ(current.mission_state, state.reportedState);
        EXPECT_EQ(current.mission_mode, state.active ? 1 : 2);
    }
}

TEST_F(MavlinkMissionTest, DownloadGivesTheRadiusTheOrbitIsFlownAt)
{
    flightPlanConfig_t *plan = flightPlanConfigMutable();
    plan->waypointCount = 1;
    plan->waypoints[0] = makeWaypoint(300, 400, 2000, WAYPOINT_TYPE_HOLD, WAYPOINT_PATTERN_ORBIT, 500);

    mavlink_message_t list;
    mavlink_msg_mission_request_list_pack(GCS_SYS, GCS_COMP, &list, 1, 0, MAV_MISSION_TYPE_MISSION);
    feed(list);
    mavlink_message_t req;
    mavlink_msg_mission_request_int_pack(GCS_SYS, GCS_COMP, &req, 1, 0, 0, MAV_MISSION_TYPE_MISSION);
    feed(req);
    const mavlink_message_t *item = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_INT);
    ASSERT_NE(item, nullptr);
    mavlink_mission_item_int_t it;
    mavlink_msg_mission_item_int_decode(item, &it);
    EXPECT_EQ(it.command, MAV_CMD_NAV_LOITER_TURNS);
    EXPECT_FLOAT_EQ(2.0f, it.param1);       // 500 ds at 250 ds a turn
#ifdef USE_WING
    EXPECT_FLOAT_EQ(60.0f, it.param3);      // a wing loiters, at the loiter radius
#else
    EXPECT_FLOAT_EQ(8.0f, it.param3);
#endif
}

TEST_F(MavlinkMissionTest, MissionItemReachedEmitted)
{
    ASSERT_NE(s_reachedListener, nullptr);
    s_reachedListener(2);

    mavMissionUpdate(0); // time 0 avoids a coincident MISSION_CURRENT
    const mavlink_message_t *reached = lastOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED);
    ASSERT_NE(reached, nullptr);
    mavlink_mission_item_reached_t mr;
    mavlink_msg_mission_item_reached_decode(reached, &mr);
    EXPECT_EQ(mr.seq, 2);

    // Latched index is one-shot: a second update does not re-emit.
    sent.clear();
    mavMissionUpdate(0);
    EXPECT_EQ(countOfType(MAVLINK_MSG_ID_MISSION_ITEM_REACHED), 0);
}

TEST_F(MavlinkMissionTest, MissionCurrentReflectsExecutorState)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navState = FP_NAV_TARGETING;
    s_navIndex = 1;

    mavMissionUpdate(1000);
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    EXPECT_EQ(mc.seq, 1);
    EXPECT_EQ(mc.total, 3);
    EXPECT_EQ(mc.mission_state, MISSION_STATE_ACTIVE);
}

TEST_F(MavlinkMissionTest, MissionCurrentSuppressedForInjectedPlan)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navInjected = true;
    s_navIndex = 2;

    mavMissionUpdate(1000);
    const mavlink_message_t *cur = lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT);
    ASSERT_NE(cur, nullptr);
    mavlink_mission_current_t mc;
    mavlink_msg_mission_current_decode(cur, &mc);
    // An injected runtime plan owns its own sequencing; the uploaded-mission
    // cursor stays at 0 for the tracking GCS.
    EXPECT_EQ(mc.seq, 0);
}

TEST_F(MavlinkMissionTest, SetCurrentDispatchesAndEchoesCursor)
{
    flightPlanConfigMutable()->waypointCount = 3;
    s_navActive = true;
    s_navIndex = 2;

    mavlink_message_t sc;
    mavlink_msg_mission_set_current_pack(GCS_SYS, GCS_COMP, &sc, 1, 0, 2);
    feed(sc);

    EXPECT_EQ(s_setCurrentArg, 2);
    EXPECT_NE(lastOfType(MAVLINK_MSG_ID_MISSION_CURRENT), nullptr);
}
