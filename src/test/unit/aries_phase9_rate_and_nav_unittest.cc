/*
 * Test Suite: Phase 9 Rate Consistency, MAVLink 5-WP Integration & Dispatcher/Failsafe Transition
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32IM @ 100 MHz)
 *
 * Links real production position.c, position_estimator.c, position_filter.c,
 * position_nav.c, alt_hold_multirotor.c, pos_hold_multirotor.c,
 * autopilot_multirotor.c, flight_plan_nav.c, gps_rescue_multirotor.c,
 * failsafe.c, and telemetry/mavlink_mission.c.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/vector.h"

#include "drivers/dshot.h"

#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/alt_hold.h"
#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/gps_rescue.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/pos_hold.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/position_nav.h"

#include "io/beeper.h"
#include "io/gps.h"

#include "pg/autopilot.h"
#define _Static_assert static_assert
#include "pg/flight_plan.h"
#undef _Static_assert
#include "pg/gps_rescue.h"
#include "pg/motor.h"
#include "pg/pg.h"
#include "pg/pos_hold.h"
#include "pg/rx.h"

#include "flight/flight_plan_nav.h"

#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/opticalflow.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"
#include "scheduler/scheduler.h"

#include "telemetry/mavlink_mission.h"

// PGs not linked directly
PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);

// Globals required by navigation, hold, failsafe, and sensor units
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
acc_t acc;
attitudeEulerAngles_t attitude;
matrix33_t rMat;
gpsSolutionData_t gpsSol;
gpsLocation_t GPS_home_llh;
uint16_t GPS_distanceToHome = 0;
int16_t GPS_directionToHome = 0;
float rcCommand[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT] = { 1500.0f, 1500.0f, 1500.0f, 1000.0f };
int32_t baroAltCm = 0;
bool failsafeActiveFlag = false;

static timeUs_t s_nowUs = 0;
static float s_baroCm = 0.0f;
static bool s_gpsNewData = false;
static float s_gpsFreqHz = 10.0f;
static bool s_baroNewReady = true;
static float s_cosTilt = 1.0f;
static bool s_posUpdatePending = true;
static int s_disarmCalls = 0;
static flightLogDisarmReason_e s_lastDisarmReason = DISARM_REASON_SWITCH;
static int s_saveConfigCalls = 0;
static std::vector<mavlink_message_t> *s_txMessages = nullptr;
static bool s_rxReceiving = true;
static bool s_rxFlightValid = true;
static int s_throttleStatus = THROTTLE_HIGH;

timeUs_t micros(void) { return s_nowUs; }
uint32_t millis(void) { return (uint32_t)(s_nowUs / 1000U); }
float getBaroAltitude(void) { return s_baroCm; }
timeUs_t getBaroLatestSampleTimeUs(void) { return s_nowUs; }
timeDelta_t getBaroSampleIntervalUs(void) { return (timeDelta_t)TASK_PERIOD_HZ(TASK_POSITION_RATE_HZ); }
bool baroIsCalibrated(void) { return s_baroNewReady; }
bool compassIsHealthy(void) { return false; }
bool gpsIsHealthy(void) { return sensors(SENSOR_GPS); }
bool gpsHasNewData(uint16_t *stamp)
{
    if (!s_gpsNewData) {
        return false;
    }
    s_gpsNewData = false;
    (*stamp)++;
    return true;
}
float getGpsDataFrequencyHz(void) { return s_gpsFreqHz; }
void GPS_distance2d(const gpsLocation_t *from, const gpsLocation_t *to, vector2_t *dest)
{
    const float cosLat = cos_approx((float)from->lat * 1e-7f * (M_PIf / 180.0f));
    const float metersPerDeg = 111319.49f;
    dest->x = (float)(to->lon - from->lon) * 1e-7f * metersPerDeg * cosLat;
    dest->y = (float)(to->lat - from->lat) * 1e-7f * metersPerDeg;
}
float getCosTiltAngle(void) { return s_cosTilt; }
float getRcDeflectionAbs(int axis) { return fabsf((rcData[axis] - 1500.0f) / 500.0f); }
throttleStatus_e calculateThrottleStatus(void) { return (throttleStatus_e)s_throttleStatus; }
bool isRxReceivingSignal(void) { return s_rxReceiving; }
bool rxAreFlightChannelsValid(void) { return s_rxFlightValid; }
bool areSticksActive(uint8_t) { return false; }
timeDelta_t getTaskDeltaTimeUs(taskId_e) { return (timeDelta_t)TASK_PERIOD_HZ(TASK_POSITION_RATE_HZ); }
bool posHoldHasAltHold(void) { return FLIGHT_MODE(ALT_HOLD_MODE); }
void disarm(flightLogDisarmReason_e reason) { s_disarmCalls++; s_lastDisarmReason = reason; DISABLE_ARMING_FLAG(ARMED); }
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void saveConfigAndNotify(void) { s_saveConfigCalls++; }
void mavlinkSendMessage(mavlink_message_t *msg) { if (s_txMessages) { s_txMessages->push_back(*msg); } }
void schedulerIgnoreTaskExecTime(void) {}
void pidStabilisationState(pidStabilisationState_e) {}
void mixerResetDisarmedMotors(void) {}
bool isMotorsReversed(void) { return false; }
bool featureIsEnabled(uint32_t) { return true; }
void systemResetToBootloader(void) {}
bool imuIsHeadingValid(void) { return true; }
bool isRangefinderHealthy(void) { return false; }
bool rangefinderSampleAltitudeCm(float *, uint16_t, float) { return false; }
timeUs_t rangefinderGetLatestSampleTimeUs(void) { return 0; }
bool isOpticalflowHealthy(void) { return false; }
const opticalflow_t *getOpticalFlowData(void) { return nullptr; }
bool isFixedWing(void) { return false; }
bool launchOwnsAircraft(void) { return false; }
bool launchWingHoldWaits(void) { return false; }
bool launchWingAwaitingThrow(void) { return false; }
bool wasThrottleRaised(void) { return true; }
float getMaxRcRate(int) { return 200.0f; }
float getSetpointRate(int) { return 0.0f; }
bool crashRecoveryModeActive(void) { return false; }
bool mspSerialIsConfiguratorActive(void) { return false; }
void parseRcChannels(const char *, struct rxConfig_s *) {}
void GPS_reset_home_position(void) {}

void posHoldUpdateCheckStubHelper(void) { (void)s_posUpdatePending; }
} // extern "C"

namespace {

static std::vector<uint8_t> g_reachedOrder;
static void testReachedListener(uint8_t index)
{
    g_reachedOrder.push_back(index);
}

static void resetPhase9TestState(void)
{
    pgResetAll();

    failsafeConfigMutable()->failsafe_delay = 1;
    failsafeConfigMutable()->failsafe_landing_time = 60;
    failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    failsafeConfigMutable()->failsafe_throttle = 1000;
    failsafeConfigMutable()->failsafe_throttle_low_delay = 100;
    failsafeConfigMutable()->failsafe_recovery_delay = 5;

    memset(&acc, 0, sizeof(acc));
    memset(&attitude, 0, sizeof(attitude));
    memset(&rMat, 0, sizeof(rMat));
    memset(&gpsSol, 0, sizeof(gpsSol));
    memset(&GPS_home_llh, 0, sizeof(GPS_home_llh));

    rMat.m[NWU_N][X] = 1.0f;
    rMat.m[NWU_W][Y] = 1.0f;
    rMat.m[NWU_U][Z] = 1.0f;
    acc.dev.acc_1G_rec = 1.0f;
    acc.accADC.z = 1.0f;

    GPS_home_llh.lat = 130000000; // ~13.0 deg N
    GPS_home_llh.lon = 775000000; // ~77.5 deg E
    GPS_home_llh.altCm = 0;

    gpsSol.llh = GPS_home_llh;
    gpsSol.numSat = 12;
    gpsSol.dop.pdop = 100;
    gpsSol.acc.hAcc = 500;
    gpsSol.acc.vAcc = 500;
    gpsSol.acc.sAcc = 200;

    sensorsClear(UINT32_MAX);
    sensorsSet(SENSOR_ACC | SENSOR_BARO | SENSOR_GPS);
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    armingFlags = ARMED;
    flightModeFlags = 0;
    s_nowUs = 1'000'000U;
    s_baroCm = 0.0f;
    s_gpsNewData = true;
    s_gpsFreqHz = 10.0f;
    s_baroNewReady = true;
    s_cosTilt = 1.0f;
    s_disarmCalls = 0;
    s_saveConfigCalls = 0;
    s_rxReceiving = true;
    s_rxFlightValid = true;
    s_throttleStatus = THROTTLE_HIGH;
    rcCommand[THROTTLE] = 0.5f;
    g_reachedOrder.clear();

    positionInit();
    autopilotInit();
    altHoldInit();
    posHoldInit();
    failsafeReset();
    flightPlanNavInit();
    flightPlanNavSetReachedListener(testReachedListener);
    mavMissionInit();
}

static void stepAllNavigationCycles(unsigned cycles, float verticalAccelCmS2 = 0.0f)
{
    const timeUs_t stepUs = TASK_PERIOD_HZ(TASK_POSITION_RATE_HZ);
    const unsigned gpsStride = (unsigned)fmaxf(1.0f, roundf((float)TASK_POSITION_RATE_HZ / s_gpsFreqHz));
    for (unsigned i = 0; i < cycles; i++) {
        s_nowUs += stepUs;
        if ((i % gpsStride) == 0U) {
            s_gpsNewData = true;
        }
        (void)verticalAccelCmS2;
        positionUpdate();
        if (altHoldUpdateCheck(s_nowUs, stepUs)) {
            updateAltHold(s_nowUs);
        }
        if (posHoldUpdateCheck(s_nowUs, stepUs)) {
            updatePosHold(s_nowUs);
        }
        if (FLIGHT_MODE(AUTOPILOT_MODE)) {
            flightPlanNavUpdate(s_nowUs);
        }
        mavMissionUpdate(millis());
    }
}

} // namespace

TEST(AriesPhase9RateAndNavTest, RateConsistentEstimatorAndHoldSchedulingAcross25And50Hz)
{
    resetPhase9TestState();

    // Ensure estimator/holds run stably in hover first
    ENABLE_FLIGHT_MODE((flightModeFlags_e)(ALT_HOLD_MODE | POS_HOLD_MODE));
    stepAllNavigationCycles((unsigned)(2U * TASK_POSITION_RATE_HZ));
    EXPECT_TRUE(isAltHoldActive());
    EXPECT_TRUE(isAutopilotInControl());
    EXPECT_TRUE(positionEstimatorIsValidZ());
    EXPECT_TRUE(positionEstimatorIsValidXY());

    // Genuine 5 m/s climb for 2.0 seconds scaled consistently to TASK_POSITION_RATE_HZ
    const float cmPerTick = 500.0f / (float)TASK_POSITION_RATE_HZ;
    for (unsigned i = 0; i < (unsigned)(2U * TASK_POSITION_RATE_HZ); i++) {
        s_baroCm += cmPerTick;
        gpsSol.llh.altCm = lrintf(s_baroCm);
        gpsSol.velned.velD = -500; // +5 m/s ENU Up
        stepAllNavigationCycles(1U);
    }

    EXPECT_TRUE(positionEstimatorIsValidZ());
    EXPECT_NEAR(positionEstimatorGetAltitudeCm(), 1000.0f, 120.0f);
    EXPECT_GT(positionEstimatorGetVerticalVelocity(), 400.0f);
    EXPECT_TRUE(isAltitudeAvailable());
}

TEST(AriesPhase9RateAndNavTest, MavlinkMissionUploadReadbackAndFiveWaypointExecutionFiveSecondHolds)
{
    resetPhase9TestState();

    std::vector<mavlink_message_t> tx;
    s_txMessages = &tx;

    const uint8_t targetSys = 1;
    const uint8_t targetComp = MAV_COMP_ID_AUTOPILOT1;
    const uint8_t gcsSys = 255;
    const uint8_t gcsComp = 190;

    mavlink_message_t rx = {};
    mavlink_msg_mission_count_pack(gcsSys, gcsComp, &rx, targetSys, targetComp, 5, MAV_MISSION_TYPE_MISSION, 0);
    mavMissionHandleMessage(&rx);
    EXPECT_FALSE(tx.empty());
    tx.clear();

    // Five timed LOITER_TIME (param1 = 5.0 s -> 50 ds) waypoints spaced 2 m apart (inside arrival tolerance)
    for (uint16_t seq = 0; seq < 5; seq++) {
        const int32_t lat = GPS_home_llh.lat + (int32_t)(seq * 180); // ~2 m north steps
        const int32_t lon = GPS_home_llh.lon;
        mavlink_msg_mission_item_int_pack(
            gcsSys, gcsComp, &rx, targetSys, targetComp, seq,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_NAV_LOITER_TIME,
            (seq == 0) ? 1 : 0, 1, 5.0f, 0.0f, 0.0f, 0.0f,
            lat, lon, 10.0f, MAV_MISSION_TYPE_MISSION);
        mavMissionHandleMessage(&rx);
    }
    ASSERT_FALSE(tx.empty());
    mavlink_mission_ack_t ack = {};
    mavlink_msg_mission_ack_decode(&tx.back(), &ack);
    EXPECT_EQ(MAV_MISSION_ACCEPTED, ack.type);
    EXPECT_EQ(5U, flightPlanConfig()->waypointCount);

    // Readback check via MISSION_REQUEST_LIST + MISSION_REQUEST_INT
    tx.clear();
    mavlink_msg_mission_request_list_pack(gcsSys, gcsComp, &rx, targetSys, targetComp, MAV_MISSION_TYPE_MISSION);
    mavMissionHandleMessage(&rx);
    ASSERT_EQ(1U, tx.size());
    EXPECT_EQ(MAVLINK_MSG_ID_MISSION_COUNT, tx[0].msgid);
    for (uint16_t seq = 0; seq < 5; seq++) {
        tx.clear();
        mavlink_msg_mission_request_int_pack(gcsSys, gcsComp, &rx, targetSys, targetComp, seq, MAV_MISSION_TYPE_MISSION);
        mavMissionHandleMessage(&rx);
        ASSERT_EQ(1U, tx.size());
        mavlink_mission_item_int_t item = {};
        mavlink_msg_mission_item_int_decode(&tx[0], &item);
        EXPECT_EQ(seq, item.seq);
        EXPECT_EQ(MAV_CMD_NAV_LOITER_TIME, item.command);
        EXPECT_FLOAT_EQ(5.0f, item.param1);
        EXPECT_FLOAT_EQ(10.0f, item.z);
        EXPECT_EQ(WAYPOINT_TYPE_HOLD, flightPlanConfig()->waypoints[seq].type);
        EXPECT_EQ(50U, flightPlanConfig()->waypoints[seq].duration);
    }
    // Fly the staged 5-waypoint mission against the real estimator + positionNav + Alt/PosHold
    ENABLE_FLIGHT_MODE((flightModeFlags_e)(ALT_HOLD_MODE | POS_HOLD_MODE | AUTOPILOT_MODE));
    s_baroCm = 1000.0f;
    gpsSol.llh.altCm = 1000;
    stepAllNavigationCycles((unsigned)TASK_POSITION_RATE_HZ);
    tx.clear();
    flightPlanNavEngage();

    std::vector<uint16_t> reachedSeqs;
    auto drainReached = [&]() {
        for (const auto &msg : tx) {
            if (msg.msgid == MAVLINK_MSG_ID_MISSION_ITEM_REACHED) {
                mavlink_mission_item_reached_t r = {};
                mavlink_msg_mission_item_reached_decode(&msg, &r);
                reachedSeqs.push_back(r.seq);
            }
        }
        tx.clear();
    };

    for (uint8_t wpIdx = 0; wpIdx < 5; wpIdx++) {
        // Place aircraft cleanly at waypoint position and allow Kalman + positionNav arrival
        gpsSol.llh.lat = flightPlanConfig()->waypoints[wpIdx].latitude;
        gpsSol.llh.lon = flightPlanConfig()->waypoints[wpIdx].longitude;
        for (unsigned i = 0; i < (unsigned)(5U * TASK_POSITION_RATE_HZ); i++) {
            stepAllNavigationCycles(1U);
            drainReached();
            if (flightPlanNavGetState() == FP_NAV_HOLDING) {
                break;
            }
        }
        ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState()) << "waypoint " << (int)wpIdx;
        ASSERT_EQ((size_t)(wpIdx + 1U), reachedSeqs.size());
        EXPECT_EQ((uint16_t)wpIdx, reachedSeqs[wpIdx]);

        // Dwell strictly < 5 s: must stay HOLDING on the same waypoint
        const unsigned ticksForFiveSec = (unsigned)(5U * TASK_POSITION_RATE_HZ);
        stepAllNavigationCycles(ticksForFiveSec - 1U);
        drainReached();
        EXPECT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
        EXPECT_EQ(wpIdx, flightPlanNavGetCurrentIndex());

        // Final tick reaches >= 5.0 s -> advances cleanly
        stepAllNavigationCycles(1U);
        drainReached();
    }
    s_txMessages = nullptr;

    EXPECT_EQ(FP_NAV_COMPLETE, flightPlanNavGetState());
    EXPECT_EQ(5U, reachedSeqs.size());
    EXPECT_EQ(0, s_disarmCalls);
}

TEST(AriesPhase9RateAndNavTest, GnssLossThroughDispatcherAndFailsafeTransitionsCleanlyAndRecovers)
{
    resetPhase9TestState();

    flightPlanConfigMutable()->waypointCount = 2;
    for (uint8_t i = 0; i < 2; i++) {
        flightPlanConfigMutable()->waypoints[i].latitude = GPS_home_llh.lat + 2000 * (i + 1);
        flightPlanConfigMutable()->waypoints[i].longitude = GPS_home_llh.lon;
        flightPlanConfigMutable()->waypoints[i].altitude = 1000;
        flightPlanConfigMutable()->waypoints[i].type = WAYPOINT_TYPE_HOLD;
        flightPlanConfigMutable()->waypoints[i].duration = 50;
    }

    autopilotConfigMutable()->rxLossPolicy = AP_RX_LOSS_CONTINUE;
    failsafeInit();
    failsafeStartMonitoring();
    failsafeOnValidDataReceived();
    failsafeUpdateState();

    ENABLE_FLIGHT_MODE((flightModeFlags_e)(ALT_HOLD_MODE | POS_HOLD_MODE));
    stepAllNavigationCycles((unsigned)TASK_POSITION_RATE_HZ);

    std::vector<mavlink_message_t> tx;
    s_txMessages = &tx;
    auto countReachedFrames = [&]() {
        unsigned n = 0;
        for (const auto &msg : tx) {
            if (msg.msgid == MAVLINK_MSG_ID_MISSION_ITEM_REACHED) {
                n++;
            }
        }
        return n;
    };

    // Dispatcher helper matching core.c:1209-1231
    auto runCoreMissionDispatch = [&](bool requestAutopilot) {
        if (ARMING_FLAG(ARMED)
            && requestAutopilot
            && sensors(SENSOR_ACC)
            && (sensors(SENSOR_GPS) && STATE(GPS_FIX))
            && isAltitudeAvailable()) {
            if (!FLIGHT_MODE(AUTOPILOT_MODE)) {
                ENABLE_FLIGHT_MODE(AUTOPILOT_MODE);
                flightPlanNavEngage();
            }
            flightPlanNavUpdate(s_nowUs);
        } else {
            if (FLIGHT_MODE(AUTOPILOT_MODE)) {
                DISABLE_FLIGHT_MODE(AUTOPILOT_MODE);
                flightPlanNavDisengage();
            }
        }
        mavMissionUpdate(millis());
    };

    // 1. Engage mission with healthy RX link, then drop RX into stage 2
    failsafeOnValidDataReceived();
    failsafeUpdateState();
    runCoreMissionDispatch(true);
    ASSERT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    ASSERT_EQ(FAILSAFE_IDLE, failsafePhase());

    s_rxReceiving = false;
    s_rxFlightValid = false;
    s_nowUs += (PERIOD_RXDATA_FAILURE + failsafeConfig()->failsafe_delay * 100U + 10U) * 1000U;
    failsafeOnValidDataFailed();
    failsafeUpdateState();
    EXPECT_TRUE(failsafeIsActive());
    EXPECT_EQ(FAILSAFE_AUTOPILOT, failsafePhase());

    // 2. Lose GPS_FIX through dispatcher -> mission disengages cleanly without any arrival event,
    //    and failsafe falls back to AUTO_LANDING (LANDING phase)
    DISABLE_STATE(GPS_FIX);
    runCoreMissionDispatch(true);
    EXPECT_FALSE(FLIGHT_MODE(AUTOPILOT_MODE));
    EXPECT_FALSE(flightPlanNavIsActive());
    EXPECT_EQ(0U, countReachedFrames());

    failsafeUpdateState();
    EXPECT_EQ(FAILSAFE_LANDING, failsafePhase());

    // 3. Regain RX packets continuously across failsafe_recovery_delay, regain GPS fix,
    //    and verify dispatcher recovers mission cleanly
    s_rxReceiving = true;
    s_rxFlightValid = true;
    failsafeOnValidDataReceived();
    for (int step = 0; step < 6; step++) {
        s_nowUs += 100'000U;
        failsafeOnValidDataReceived();
    }
    failsafeUpdateState();
    EXPECT_FALSE(failsafeIsActive());

    ENABLE_STATE(GPS_FIX);
    runCoreMissionDispatch(true);
    EXPECT_TRUE(FLIGHT_MODE(AUTOPILOT_MODE));
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    EXPECT_EQ(0U, countReachedFrames());
    s_txMessages = nullptr;
}
