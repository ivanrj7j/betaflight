/*
 * Optimization Phase 8 telemetry and command verification. The production
 * MAVLink module exchanges bytes with an in-memory serial port. All flight
 * actions, clock inputs and sensor readings are host mocks.
 */

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/mavlink.h"
#include "build/debug.h"
#include "drivers/motor.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "io/gps.h"
#include "io/serial.h"
#include "rx/rx.h"
#include "sensors/battery.h"
#include "sensors/sensors.h"
#include "telemetry/mavlink.h"
#include "telemetry/telemetry.h"
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
#include "io/serial_usb_mux.h"
#endif
}

namespace {

constexpr uint8_t gcsSystem = 255;
constexpr uint8_t gcsComponent = 190;
constexpr uint8_t autopilot = MAV_COMP_ID_AUTOPILOT1;
serialPort_t port{};
std::deque<uint8_t> rx;
std::vector<uint8_t> tx;
uint32_t nowMs;
uint32_t sensorMask;
uint16_t batteryCv;
int32_t batteryCa;
uint8_t batteryPercent;
batteryState_e batteryState;
bool batteryConfigured;
bool currentConfigured;
bool failsafeActive;
int32_t relativeAltCm;
unsigned disarms;
unsigned overrideClears;
std::vector<boxId_e> overrides;
serialPortIdentifier_e requestedPort;
uint32_t requestedBaud;
portMode_e requestedMode;
bool portAvailable;
bool telemetryEnabled;
size_t txAllowance;
unsigned droppedTxBytes;
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
bool useUsbMux;
#endif

using Frames = std::vector<mavlink_message_t>;

class Phase8MavlinkTest : public testing::Test {
protected:
    void SetUp() override
    {
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
        useUsbMux = false;
#endif
        requestedPort = SERIAL_PORT_NONE;
        requestedBaud = 0;
        requestedMode = MODE_RX;
        portAvailable = true;
        telemetryEnabled = true;
        txAllowance = std::numeric_limits<size_t>::max();
        droppedTxBytes = 0;
        nowMs = 1000;
        rx.clear();
        tx.clear();
        attitude = {};
        gpsSol = {};
        GPS_home_llh = {};
        stateFlags = 0;
        armingFlags = 0;
        flightModeFlags = 0;
        sensorMask = 0;
        failsafeActive = false;
        relativeAltCm = 0;
        batteryCv = 0;
        batteryCa = 0;
        batteryPercent = 0;
        batteryState = BATTERY_NOT_PRESENT;
        batteryConfigured = false;
        currentConfigured = false;
        disarms = 0;
        overrides.clear();
        overrideClears = 0;
        *telemetryConfigMutable() = {};
        mixerConfigMutable()->mixerMode = MIXER_QUADX;
        mavlink_reset_channel_status(MAVLINK_COMM_0);

        initMAVLinkTelemetry();
        checkMAVLinkTelemetryState();
        ASSERT_EQ(requestedPort, SERIAL_PORT_USART1);
        EXPECT_EQ(requestedBaud, 57600U);
        EXPECT_EQ(requestedMode, MODE_RXTX);
    }

    void TearDown() override
    {
        freeMAVLinkTelemetryPort();
    }

    Frames output()
    {
        Frames frames;
        mavlink_message_t parser{}, message{};
        mavlink_status_t status{}, result{};
        status.parse_state = MAVLINK_PARSE_STATE_IDLE;
        for (uint8_t byte : tx) {
            const auto framing = mavlink_frame_char_buffer(&parser, &status, byte, &message, &result);
            if (framing == MAVLINK_FRAMING_OK) {
                EXPECT_EQ(message.magic, MAVLINK_STX);
                EXPECT_EQ(message.sysid, 1);
                EXPECT_EQ(message.compid, autopilot);
                frames.push_back(message);
            } else {
                EXPECT_EQ(framing, MAVLINK_FRAMING_INCOMPLETE);
            }
        }
        EXPECT_EQ(status.parse_state, MAVLINK_PARSE_STATE_IDLE);
        tx.clear();
        return frames;
    }

    std::vector<uint8_t> command(uint16_t id, float param1 = 0, float param2 = 0,
                                 uint8_t targetSystem = 1, uint8_t targetComponent = autopilot,
                                 uint8_t confirmation = 0)
    {
        mavlink_message_t message{};
        mavlink_msg_command_long_pack(gcsSystem, gcsComponent, &message, targetSystem, targetComponent,
            id, confirmation, param1, param2, 0, 0, 0, 0, 0);
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const uint16_t size = mavlink_msg_to_send_buffer(bytes, &message);
        return {bytes, bytes + size};
    }

    Frames inject(const std::vector<uint8_t> &bytes)
    {
        rx.insert(rx.end(), bytes.begin(), bytes.end());
        handleMAVLinkTelemetry();
        return output();
    }

    void expectAck(const Frames &frames, uint16_t id, uint8_t result)
    {
        unsigned count = 0;
        for (const auto &message : frames) {
            if (message.msgid != MAVLINK_MSG_ID_COMMAND_ACK) {
                continue;
            }
            ++count;
            mavlink_command_ack_t ack{};
            mavlink_msg_command_ack_decode(&message, &ack);
            EXPECT_EQ(ack.command, id);
            EXPECT_EQ(ack.result, result);
            EXPECT_EQ(ack.target_system, gcsSystem);
            EXPECT_EQ(ack.target_component, gcsComponent);
        }
        EXPECT_EQ(count, 1U);
    }

    Frames scheduledTelemetry()
    {
        auto *config = telemetryConfigMutable();
        config->mavlink_extended_status_rate = 10;
        config->mavlink_position_rate = 10;
        config->mavlink_extra1_rate = 10;
        config->mavlink_extra2_rate = 10;
        freeMAVLinkTelemetryPort();
        checkMAVLinkTelemetryState();
        nowMs += 200;
        handleMAVLinkTelemetry();
        return output();
    }
};

TEST_F(Phase8MavlinkTest, ReceiveEverySplitBoundary_DispatchesOnlyAfterCompleteFrame)
{
    const auto bytes = command(UINT16_MAX);
    for (size_t split = 1; split < bytes.size(); ++split) {
        SCOPED_TRACE(split);
        EXPECT_TRUE(inject({bytes.begin(), bytes.begin() + split}).empty());
        expectAck(inject({bytes.begin() + split, bytes.end()}), UINT16_MAX, MAV_RESULT_UNSUPPORTED);
    }
}

TEST_F(Phase8MavlinkTest, NoiseBadCrcAndUnsupportedFlag_RecoverForNextValidFrame)
{
    const auto valid = command(UINT16_MAX);
    auto badChecksum = valid;
    badChecksum.back() ^= 0x80;
    auto badFlag = valid;
    badFlag[2] = 0x80; // MAVLink 2 incompatibility bit outside the supported mask.
    EXPECT_TRUE(inject({0x00, 0x43, 0xff}).empty());
    EXPECT_TRUE(inject(badChecksum).empty());
    EXPECT_TRUE(inject(badFlag).empty());
    expectAck(inject(valid), UINT16_MAX, MAV_RESULT_UNSUPPORTED);
}

TEST_F(Phase8MavlinkTest, BurstReceive_LeavesWorkForLaterTicksAndEventuallyAcknowledgesEveryFrame)
{
    const auto bytes = command(UINT16_MAX);
    std::vector<uint8_t> burst;
    for (unsigned i = 0; i < 8; ++i) {
        burst.insert(burst.end(), bytes.begin(), bytes.end());
    }
    auto replies = inject(burst);
    EXPECT_FALSE(rx.empty());
    for (unsigned tick = 0; tick < 16 && !rx.empty(); ++tick) {
        auto next = inject({});
        replies.insert(replies.end(), next.begin(), next.end());
    }
    EXPECT_TRUE(rx.empty());
    EXPECT_EQ(std::count_if(replies.begin(), replies.end(), [](const auto &msg) {
        return msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK;
    }), 8);
}

TEST_F(Phase8MavlinkTest, CommandAddressFiltering_TargetComponentAndSystemAreIndependent)
{
    EXPECT_TRUE(inject(command(MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 2, autopilot)).empty());
    EXPECT_TRUE(inject(command(MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 1, autopilot + 1)).empty());
    EXPECT_EQ(disarms, 0U);
    expectAck(inject(command(UINT16_MAX, 0, 0, 0, 0)), UINT16_MAX, MAV_RESULT_UNSUPPORTED);
}

TEST_F(Phase8MavlinkTest, ArmParameterInvalid_NoDisarmSideEffect)
{
    for (float invalid : {-1.0f, 0.5f, 2.0f, std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity()}) {
        SCOPED_TRACE(invalid);
        expectAck(inject(command(MAV_CMD_COMPONENT_ARM_DISARM, invalid)),
                  MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_DENIED);
        EXPECT_EQ(disarms, 0U);
    }
}

TEST_F(Phase8MavlinkTest, ArmingAndDisarming_UseConfiguredSafetyPolicy)
{
    expectAck(inject(command(MAV_CMD_COMPONENT_ARM_DISARM, 1)),
              MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_UNSUPPORTED);
    EXPECT_EQ(disarms, 0U);
    expectAck(inject(command(MAV_CMD_COMPONENT_ARM_DISARM, 0)),
              MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(disarms, 1U);
}

TEST_F(Phase8MavlinkTest, ModeRequests_OnlyAcceptedModesChangeOverrides)
{
    constexpr uint16_t cmd = MAV_CMD_DO_SET_MODE;
    expectAck(inject(command(cmd, 1, 1)), cmd, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(overrides, (std::vector<boxId_e>{BOXANGLE}));

    for (const auto &params : {std::pair<float, float>{0, 2}, {1, 7}, {1, 8}, {1, 1.5f},
                               {1, std::numeric_limits<float>::quiet_NaN()}}) {
        expectAck(inject(command(cmd, params.first, params.second)), cmd, MAV_RESULT_DENIED);
        EXPECT_EQ(overrides, (std::vector<boxId_e>{BOXANGLE}));
        EXPECT_EQ(overrideClears, 1U);
    }
    expectAck(inject(command(cmd, 1, 0)), cmd, MAV_RESULT_ACCEPTED);
    EXPECT_TRUE(overrides.empty());
}

TEST_F(Phase8MavlinkTest, ModeRequests_AllSelectableOverridesReplaceThePreviousMode)
{
    const boxId_e expected[] = {BOXANGLE, BOXHORIZON, BOXALTHOLD, BOXPOSHOLD, BOXAUTOPILOT, BOXGPSRESCUE};
    for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        SCOPED_TRACE(i);
        expectAck(inject(command(MAV_CMD_DO_SET_MODE, 1, static_cast<float>(i + 1))),
                  MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
        EXPECT_EQ(overrides, (std::vector<boxId_e>{expected[i]}));
        EXPECT_EQ(overrideClears, i + 1);
    }
}

TEST_F(Phase8MavlinkTest, RtlDispatch_RejectsDisarmedThenRequestsOverrideWhenArmed)
{
    constexpr uint16_t cmd = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    expectAck(inject(command(cmd)), cmd, MAV_RESULT_TEMPORARILY_REJECTED);
    EXPECT_TRUE(overrides.empty());
    EXPECT_EQ(overrideClears, 0U);

    ENABLE_ARMING_FLAG(ARMED);
    expectAck(inject(command(cmd)), cmd, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(overrides, (std::vector<boxId_e>{BOXGPSRESCUE}));
    EXPECT_EQ(overrideClears, 1U);
}

TEST_F(Phase8MavlinkTest, Telemetry_FixedSensorFixturePreservesUnitsSignsAndStatus)
{
    sensorMask = SENSOR_GPS;
    ENABLE_STATE(GPS_FIX);
    ENABLE_ARMING_FLAG(ARMED);
    flightModeFlags = ANGLE_MODE;
    attitude.values.roll = -450;
    attitude.values.pitch = 300;
    attitude.values.yaw = 900;
    gpsSol.llh.lat = -451234567;
    gpsSol.llh.lon = 761234567;
    gpsSol.llh.altCm = -240;
    gpsSol.velned.velN = -345;
    gpsSol.velned.velE = 456;
    gpsSol.velned.velD = -123;
    gpsSol.numSat = 9;
    gpsSol.groundCourse = 1234;
    gpsSol.groundSpeed = 567;
    relativeAltCm = 1023;
    batteryCv = 1680;
    batteryCa = 124;
    batteryPercent = 72;
    batteryState = BATTERY_OK;
    batteryConfigured = currentConfigured = true;

    unsigned found = 0;
    for (const auto &message : scheduledTelemetry()) {
        switch (message.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
            mavlink_heartbeat_t hb{};
            mavlink_msg_heartbeat_decode(&message, &hb);
            EXPECT_EQ(hb.type, MAV_TYPE_QUADROTOR);
            EXPECT_EQ(hb.system_status, MAV_STATE_ACTIVE);
            EXPECT_NE(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED, 0U);
            EXPECT_EQ(hb.custom_mode, 1U);
            found |= 1;
            break;
        }
        case MAVLINK_MSG_ID_SYS_STATUS: {
            mavlink_sys_status_t status{};
            mavlink_msg_sys_status_decode(&message, &status);
            EXPECT_EQ(status.voltage_battery, 16800);
            EXPECT_EQ(status.current_battery, 124);
            EXPECT_EQ(status.battery_remaining, 72);
            found |= 2;
            break;
        }
        case MAVLINK_MSG_ID_ATTITUDE: {
            mavlink_attitude_t angles{};
            mavlink_msg_attitude_decode(&message, &angles);
            EXPECT_NEAR(angles.roll, -0.78539816f, 0.00001f);
            EXPECT_NEAR(angles.pitch, -0.52359878f, 0.00001f);
            EXPECT_NEAR(angles.yaw, 1.57079633f, 0.00001f);
            found |= 4;
            break;
        }
        case MAVLINK_MSG_ID_GPS_RAW_INT: {
            mavlink_gps_raw_int_t gps{};
            mavlink_msg_gps_raw_int_decode(&message, &gps);
            EXPECT_EQ(gps.fix_type, 3);
            EXPECT_EQ(gps.lat, -451234567);
            EXPECT_EQ(gps.lon, 761234567);
            EXPECT_EQ(gps.alt, -2400);
            EXPECT_EQ(gps.cog, 12340);
            EXPECT_EQ(gps.vel, 567);
            EXPECT_EQ(gps.satellites_visible, 9);
            found |= 8;
            break;
        }
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
            mavlink_global_position_int_t gps{};
            mavlink_msg_global_position_int_decode(&message, &gps);
            EXPECT_EQ(gps.time_boot_ms, nowMs);
            EXPECT_EQ(gps.relative_alt, 10230);
            EXPECT_EQ(gps.alt, -2400);
            EXPECT_EQ(gps.vx, -345);
            EXPECT_EQ(gps.vy, 456);
            EXPECT_EQ(gps.vz, -123);
            EXPECT_EQ(gps.hdg, 9000);
            found |= 16;
            break;
        }
        }
    }
    EXPECT_EQ(found, 31U);
}

TEST_F(Phase8MavlinkTest, MissingFixAndBattery_DoNotAdvertiseAUsableFixOrFullBattery)
{
    sensorMask = SENSOR_GPS;
    gpsSol.numSat = 9; // A stale solution can still have a satellite count.
    bool hasGps = false;
    bool hasBatteryStatus = false;
    for (const auto &message : scheduledTelemetry()) {
        if (message.msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
            mavlink_gps_raw_int_t gps{};
            mavlink_msg_gps_raw_int_decode(&message, &gps);
            EXPECT_LT(gps.fix_type, 2);
            hasGps = true;
        } else if (message.msgid == MAVLINK_MSG_ID_SYS_STATUS) {
            mavlink_sys_status_t status{};
            mavlink_msg_sys_status_decode(&message, &status);
            EXPECT_EQ(status.voltage_battery, UINT16_MAX);
            EXPECT_EQ(status.current_battery, -1);
            EXPECT_EQ(status.battery_remaining, -1);
            hasBatteryStatus = true;
        }
    }
    EXPECT_TRUE(hasGps);
    EXPECT_TRUE(hasBatteryStatus);
}

TEST_F(Phase8MavlinkTest, GpsFixTransitions_PublishTwoAndThreeDimensionalFixesAndLoss)
{
    sensorMask = SENSOR_GPS;
    ENABLE_STATE(GPS_FIX);
    const struct { uint8_t satellites; bool fix; uint8_t expected; } cases[] = {
        {3, true, 2}, {4, true, 3}, {9, false, 1},
    };
    for (const auto &entry : cases) {
        SCOPED_TRACE(entry.expected);
        gpsSol.numSat = entry.satellites;
        if (!entry.fix) {
            DISABLE_STATE(GPS_FIX);
        }
        const auto frames = scheduledTelemetry();
        const auto packet = std::find_if(frames.begin(), frames.end(), [](const auto &message) {
            return message.msgid == MAVLINK_MSG_ID_GPS_RAW_INT;
        });
        ASSERT_NE(packet, frames.end());
        mavlink_gps_raw_int_t gps{};
        mavlink_msg_gps_raw_int_decode(&*packet, &gps);
        EXPECT_EQ(gps.fix_type, entry.expected);
        EXPECT_EQ(gps.satellites_visible, entry.satellites);
    }
}

TEST_F(Phase8MavlinkTest, Heartbeat_PublishesEveryModeAndFailsafeHasPriority)
{
    const struct { uint16_t mode; uint32_t customMode; } cases[] = {
        {0, 0}, {ANGLE_MODE, 1}, {HORIZON_MODE, 2}, {ALT_HOLD_MODE, 3},
        {POS_HOLD_MODE, 4}, {AUTOPILOT_MODE, 5}, {GPS_RESCUE_MODE, 6},
        {static_cast<uint16_t>(FAILSAFE_MODE | GPS_RESCUE_MODE | ANGLE_MODE), 7},
    };
    for (const auto &entry : cases) {
        SCOPED_TRACE(entry.customMode);
        flightModeFlags = entry.mode;
        const bool failed = entry.customMode == 7;
        armingFlags = failed ? ARMED : 0;
        failsafeActive = failed;
        const auto frames = scheduledTelemetry();
        const auto heartbeat = std::find_if(frames.begin(), frames.end(), [](const auto &message) {
            return message.msgid == MAVLINK_MSG_ID_HEARTBEAT;
        });
        ASSERT_NE(heartbeat, frames.end());
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&*heartbeat, &hb);
        EXPECT_EQ(hb.custom_mode, entry.customMode);
        EXPECT_EQ(hb.system_status, failed ? MAV_STATE_CRITICAL : MAV_STATE_STANDBY);
        EXPECT_EQ((hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0, failed);
    }
}

TEST_F(Phase8MavlinkTest, LinkUnavailable_RetainsInputThenProcessesItAfterReopen)
{
    freeMAVLinkTelemetryPort();
    portAvailable = false;
    checkMAVLinkTelemetryState();
    const auto bytes = command(UINT16_MAX);
    EXPECT_TRUE(inject(bytes).empty());
    EXPECT_EQ(rx.size(), bytes.size());

    portAvailable = true;
    checkMAVLinkTelemetryState();
    expectAck(inject({}), UINT16_MAX, MAV_RESULT_UNSUPPORTED);
    EXPECT_TRUE(rx.empty());
}

TEST_F(Phase8MavlinkTest, RequestMessage_RejectsInvalidIdsAndReturnsVersionForSupportedRequest)
{
    constexpr uint16_t cmd = MAV_CMD_REQUEST_MESSAGE;
    for (float value : {-1.0f, 4294967296.0f, std::numeric_limits<float>::quiet_NaN()}) {
        expectAck(inject(command(cmd, value)), cmd, MAV_RESULT_DENIED);
    }
    const auto frames = inject(command(cmd, MAVLINK_MSG_ID_AUTOPILOT_VERSION));
    expectAck(frames, cmd, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(std::count_if(frames.begin(), frames.end(), [](const auto &message) {
        return message.msgid == MAVLINK_MSG_ID_AUTOPILOT_VERSION;
    }), 1);
}

TEST_F(Phase8MavlinkTest, TxBackpressure_DoesNotDropAnAckOrEmitAPartialFrame)
{
    // Zero free bytes models a UART ring still occupied by an earlier response.
    const auto bytes = command(UINT16_MAX);
    txAllowance = 0;
    EXPECT_TRUE(inject(bytes).empty());
    EXPECT_EQ(droppedTxBytes, 0U);
    EXPECT_EQ(disarms, 0U);

    // The next available tick sends the original reply without a GCS retry.
    txAllowance = MAVLINK_MAX_PACKET_LEN;
    nowMs += 20;
    expectAck(inject({}), UINT16_MAX, MAV_RESULT_UNSUPPORTED);
    EXPECT_EQ(droppedTxBytes, 0U);
}

TEST_F(Phase8MavlinkTest, MessageInterval_DisableAndResetAffectOnlySelectedMessage)
{
    constexpr uint16_t cmd = MAV_CMD_SET_MESSAGE_INTERVAL;
    scheduledTelemetry();
    expectAck(inject(command(cmd, MAVLINK_MSG_ID_ATTITUDE, -1)), cmd, MAV_RESULT_ACCEPTED);
    auto hasMessage = [](const Frames &frames, uint32_t id) {
        return std::any_of(frames.begin(), frames.end(), [id](const auto &message) { return message.msgid == id; });
    };
    nowMs += 200;
    auto disabled = inject({});
    EXPECT_FALSE(hasMessage(disabled, MAVLINK_MSG_ID_ATTITUDE));
    EXPECT_TRUE(hasMessage(disabled, MAVLINK_MSG_ID_HEARTBEAT));

    expectAck(inject(command(cmd, MAVLINK_MSG_ID_ATTITUDE, 0)), cmd, MAV_RESULT_ACCEPTED);
    nowMs += 200;
    EXPECT_TRUE(hasMessage(inject({}), MAVLINK_MSG_ID_ATTITUDE));
    expectAck(inject(command(cmd, 999999, 100000)), cmd, MAV_RESULT_DENIED);
}

} // namespace

extern "C" {
gpsLocation_t GPS_home_llh{};
gpsSolutionData_t gpsSol{};
attitudeEulerAngles_t attitude{};
uint8_t armingFlags;
uint16_t flightModeFlags;
uint8_t stateFlags;
uint16_t rssi;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
rxRuntimeState_t rxRuntimeState{};
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
mixerConfig_t mixerConfig_System{};
telemetryConfig_t telemetryConfig_System{};
serialPort_t *telemetrySharedPort = nullptr;
extern const uint32_t baudRates[BAUD_COUNT] = {0, 9600, 19200, 38400, 57600};

uint32_t millis(void) { return nowMs; }
uint32_t micros(void) { return nowMs * 1000U; }
bool sensors(uint32_t mask) { return (sensorMask & mask) != 0; }
bool failsafeIsActive(void) { return failsafeActive; }
armingDisableFlags_e getArmingDisableFlags(void) { return static_cast<armingDisableFlags_e>(0); }
const char *getArmingDisableFlagName(armingDisableFlags_e) { return nullptr; }
void disarm(flightLogDisarmReason_e) { ++disarms; }
void rcModeClearExternalOverrides(void) { ++overrideClears; overrides.clear(); }
void rcModeSetExternalOverride(boxId_e box, bool enabled) { if (enabled) { overrides.push_back(box); } }
void motorShutdown(void) { ADD_FAILURE() << "unexpected motor shutdown"; }
void systemReset(void) { ADD_FAILURE() << "unexpected reset"; }
void systemResetToBootloader(bootloaderRequestType_e) { ADD_FAILURE() << "unexpected bootloader request"; }
void GPS_reset_home_position(void) { ADD_FAILURE() << "unexpected home reset"; }
int32_t getEstimatedAltitudeCm(void) { return relativeAltCm; }
uint16_t getBatteryVoltage(void) { return batteryCv; }
uint16_t getBatteryAverageCellVoltage(void) { return batteryCv; }
uint8_t getBatteryCellCount(void) { return 4; }
uint8_t calculateBatteryPercentageRemaining(void) { return batteryPercent; }
batteryState_e getBatteryState(void) { return batteryState; }
bool isBatteryVoltageConfigured(void) { return batteryConfigured; }
bool isAmperageConfigured(void) { return currentConfigured; }
int32_t getAmperage(void) { return batteryCa; }
int32_t getMAhDrawn(void) { return 0; }
uint16_t getRssi(void) { return 0; }
serialPortIdentifier_e telemetryProviderPort(uint8_t) { return SERIAL_PORT_USART1; }
uint8_t telemetryProviderBaud(uint8_t, serialPortIdentifier_e) { return BAUD_AUTO; }
bool telemetryCheckRxPortShared(serialPortIdentifier_e, SerialRXType) { return false; }
bool telemetryDetermineEnabledState(portSharing_e) { return telemetryEnabled; }
portSharing_e determinePortSharing(serialPortIdentifier_e, serialPortFunction_e) { return PORTSHARING_NOT_SHARED; }
serialPort_t *openSerialPort(serialPortIdentifier_e id, serialPortFunction_e, serialReceiveCallbackPtr,
                            void *, uint32_t baud, portMode_e mode, portOptions_e)
{
    requestedPort = id;
    requestedBaud = baud;
    requestedMode = mode;
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
    if (portAvailable && useUsbMux) {
        return ariesUsbMuxView(FUNCTION_TELEMETRY_MAVLINK);
    }
#endif
    return portAvailable ? &port : nullptr;
}
void closeSerialPort(serialPort_t *) {}
void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
uint32_t serialRxBytesWaiting(const serialPort_t *instance) {
    return instance == &port ? rx.size() : instance->vTable->serialTotalRxWaiting(instance);
}
uint8_t serialRead(serialPort_t *instance) {
    if (instance != &port) {
        return instance->vTable->serialRead(instance);
    }
    const uint8_t byte = rx.front();
    rx.pop_front();
    return byte;
}
uint32_t serialTxBytesFree(const serialPort_t *instance) {
    if (instance != &port) {
        return instance->vTable->serialTotalTxFree(instance);
    }
    return static_cast<uint32_t>(std::min<size_t>(txAllowance, UINT32_MAX));
}
void serialWrite(serialPort_t *instance, uint8_t byte) {
    if (instance != &port) {
        instance->vTable->serialWrite(instance, byte);
        return;
    }
    if (txAllowance == 0) {
        ++droppedTxBytes;
        return;
    }
    --txAllowance;
    tx.push_back(byte);
}
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return tx.empty(); }
void serialBeginWrite(serialPort_t *) {}
void serialEndWrite(serialPort_t *) {}
void serialWriteBufNoFlush(serialPort_t *instance, const uint8_t *data, int count)
{
    for (int i = 0; i < count; ++i) {
        serialWrite(instance, data[i]);
    }
}
#endif
}
