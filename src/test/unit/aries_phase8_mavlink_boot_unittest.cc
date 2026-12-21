/*
 * Test Suite: Phase 8 MAVLink-Only Boot Ownership & Retained .noinit EEPROM Recovery
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32IM @ 100 MHz)
 *
 * Verifies real production PG reset, feature config, EEPROM load/recovery,
 * and serial port sharing across both clean reset and retained BENCH .noinit RAM.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/crc.h"
#include "common/sensor_alignment.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "config/feature.h"

#include "drivers/bus_spi.h"
#include "drivers/dshot.h"
#include "drivers/motor.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/init.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"

#include "io/beeper.h"
#include "io/serial.h"
#include "io/serial_feature_map.h"

#include "pg/adc.h"
#include "pg/gyrodev.h"
#include "pg/motor.h"
#include "pg/msp.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/pilot.h"
#include "pg/rx.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"

#include "telemetry/telemetry.h"

// Subsystem PGs not compiled directly into this boot-ownership test binary
#ifndef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
PG_REGISTER(serialPinConfig_t, serialPinConfig, PG_SERIAL_PIN_CONFIG, 0);
#endif
PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
PG_REGISTER_ARRAY(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 12);
PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 1);
PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 0);
PG_REGISTER(throttleCorrectionConfig_t, throttleCorrectionConfig, PG_THROTTLE_CORRECTION_CONFIG, 0);

// Globals & minimal hardware/subsystem stubs needed by config.c, telemetry.c, and serial.c
gyro_t gyro;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT] = { 1500.0f, 1500.0f, 1500.0f, 1000.0f };
static bool s_failureCalled = false;

void accInitFilters(void) {}
void beeperConfirmationBeeps(uint8_t) {}
void buildAlignmentFromStandardAlignment(sensorAlignment_t *, sensor_align_e) {}
void checkMAVLinkTelemetryState(void) {}
bool checkMotorProtocolEnabled(const motorDevConfig_t *, bool *isEnabled)
{
    if (isEnabled) {
        *isEnabled = true;
    }
    return true;
}
void delay(uint32_t) {}
void failsafeReset(void) {}
void failureMode(failureMode_e) { s_failureCalled = true; }
void handleMAVLinkTelemetry(timeUs_t) {}
void imuConfigure(uint16_t, uint8_t) {}
void initEscEndpoints(void) {}
void initMAVLinkTelemetry(void) {}
void initRcProcessing(void) {}
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
void loadBatteryProfile(void) {}
timeUs_t micros(void) { return 0; }
timeMs_t millis(void) { return 0; }
void mixerInitProfile(void) {}
bool mixerModeIsFixedWing(mixerMode_e) { return false; }
void parseRcChannels(const char *, struct rxConfig_s *) {}
void pidInit(const pidProfile_t *) {}
void rcControlsInit(void) {}
void resumeRxSignal(void) {}
void schedulerIgnoreTaskExecTime(void) {}
void setAccelerationTrims(flightDynamicsTrims_t *) {}
spiDevice_e spiDeviceByInstance(const spiResource_t *) { return SPIDEV_1; }
void suspendRxSignal(void) {}
void uartPollTx(void) {}
#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB
static serialPort_t s_usbPort;
static unsigned s_usbOpens;

void initActiveBoxIds(void) {}

serialPort_t *uartOpen(serialPortIdentifier_e port, serialReceiveCallbackPtr callback, void *, uint32_t baud, portMode_e mode, portOptions_e options)
{
    EXPECT_EQ(port, SERIAL_PORT_UART0);
    EXPECT_EQ(callback, nullptr);
    EXPECT_EQ(baud, 115200U);
    EXPECT_EQ(mode, MODE_RXTX);
    EXPECT_EQ(options, SERIAL_NOT_INVERTED);
    ++s_usbOpens;
    return &s_usbPort;
}
#else
serialPort_t *uartOpen(serialPortIdentifier_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e)
{
    return nullptr;
}
#endif
void validateAndfixMotorOutputReordering(uint8_t *, const unsigned) {}

extern uint8_t eepromData[EEPROM_SIZE];

// Keep the host boot decision aligned with fc/init.c. The rest of init needs a board.
static void runInitEepromSequence(void)
{
    initEEPROM();
    ensureEEPROMStructureIsValid();
    const bool readSuccess = readEEPROM();
    if (!readSuccess || !isEEPROMVersionValid() ||
        strncasecmp(systemConfig()->boardIdentifier, TARGET_BOARD_IDENTIFIER, sizeof(TARGET_BOARD_IDENTIFIER))) {
        resetEEPROM();
    }
}

} // extern "C"

class Phase8MavlinkBootTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(eepromData, 0, sizeof(eepromData));
        armingFlags = 0;
        s_failureCalled = false;
        initEEPROM();
    }
};

TEST_F(Phase8MavlinkBootTest, PersistedPidDividerCannotExceedOneKhzWithContinuousPwm)
{
    // Arrange real configuration groups with the observed gyro rate and default PWM mode.
    runInitEepromSequence();
    ASSERT_FALSE(s_failureCalled);
    ASSERT_EQ(motorConfig()->dev.motorProtocol, MOTOR_PROTOCOL_PWM);
    ASSERT_TRUE(motorConfig()->dev.useContinuousUpdate);
    const uint16_t previousRate = gyro.sampleRateHz;
    gyro.sampleRateHz = 8000;

    // Act and assert at the same validation entry used during firmware init.
    // A low persisted setting can otherwise starve the cooperative control loop.
    const uint8_t requests[] = {0, 1, 7, 8, 9, MAX_PID_PROCESS_DENOM};
    for (uint8_t requested : requests) {
        SCOPED_TRACE(static_cast<unsigned>(requested));
        pidConfigMutable()->pid_process_denom = requested;
        validateAndFixGyroConfig();
        const unsigned expected = requested < 8U ? 8U : requested;
        EXPECT_EQ(pidConfig()->pid_process_denom, expected);
    }
    gyro.sampleRateHz = previousRate;
}

#ifdef ARIES_FLIGHT_MODE_MAVLINK_ONLY
TEST_F(Phase8MavlinkBootTest, CleanReset_MavlinkOnlyOwnsUart0WithoutMspClaim)
{
    pgResetAll();
    memset(eepromData, 0, sizeof(eepromData));

    runInitEepromSequence();

    EXPECT_TRUE(featureIsEnabled(FEATURE_TELEMETRY));
    EXPECT_TRUE(featureIsConfigured(FEATURE_TELEMETRY));

    for (unsigned i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        EXPECT_NE(SERIAL_PORT_UART0, mspConfig()->msp_uart[i]);
        EXPECT_EQ(SERIAL_PORT_NONE, mspConfig()->msp_uart[i]);
    }

    EXPECT_EQ(TELEMETRY_PROTOCOL_MAVLINK, telemetryConfig()->providers[0].protocol);
    EXPECT_EQ(SERIAL_PORT_UART0, telemetryConfig()->providers[0].uart);
    EXPECT_EQ(BAUD_115200, telemetryConfig()->providers[0].baud);
    EXPECT_EQ(SERIAL_PORT_UART0, telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK));
    EXPECT_EQ(BAUD_115200, telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART0));

    const portSharing_e sharing = determinePortSharing(SERIAL_PORT_UART0, FUNCTION_TELEMETRY_MAVLINK);
    EXPECT_EQ(PORTSHARING_NOT_SHARED, sharing);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_TRUE(telemetryDetermineEnabledState(sharing));
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_TRUE(telemetryDetermineEnabledState(sharing));
}

TEST_F(Phase8MavlinkBootTest, RetainedBenchNoinitEeprom_RecoversUart0MavlinkAndPreservesUnrelatedPgs)
{
    // Arrange: Populate PGs as a BENCH image configured prior to flashing MAVLINK_ONLY
    systemConfigMutable()->configurationState = CONFIGURATION_STATE_CONFIGURED;
    strncpy(pilotConfigMutable()->craftName, "ARV3_BENCH", MAX_NAME_LENGTH);
    strncpy(pilotConfigMutable()->pilotName, "NITK_PILOT", MAX_NAME_LENGTH);
    pidProfilesMutable(0)->pid[PID_ROLL].P = 67U;
    controlRateProfilesMutable(0)->rcRates[FD_PITCH] = 19U;
    rxConfigMutable()->mincheck = 1042U;

    featureDisableImmediate(FEATURE_TELEMETRY);
    mspConfigMutable()->msp_uart[0] = SERIAL_PORT_UART0;
    mspConfigMutable()->msp_baud[0] = BAUD_115200;
    for (unsigned i = 0; i < MAX_TELEMETRY_PROVIDERS; i++) {
        telemetryConfigMutable()->providers[i].protocol = TELEMETRY_PROTOCOL_NONE;
        telemetryConfigMutable()->providers[i].uart = SERIAL_PORT_NONE;
        telemetryConfigMutable()->providers[i].baud = BAUD_AUTO;
    }

    writeConfigToEEPROM();
    ASSERT_FALSE(s_failureCalled);
    ASSERT_TRUE(isEEPROMVersionValid());
    ASSERT_TRUE(isEEPROMStructureValid());

    // Act: Simulate warm SRAM load of MAVLINK_ONLY leaving .noinit eepromData[] intact
    pgResetAll();
    ASSERT_STRNE("ARV3_BENCH", pilotConfig()->craftName);

    runInitEepromSequence();

    // Assert 1: Exclusive MAVLink USB telemetry ownership on UART0 @ 115200
    EXPECT_TRUE(featureIsEnabled(FEATURE_TELEMETRY));
    EXPECT_TRUE(featureIsConfigured(FEATURE_TELEMETRY));

    for (unsigned i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        EXPECT_NE(SERIAL_PORT_UART0, mspConfig()->msp_uart[i]);
    }

    EXPECT_EQ(TELEMETRY_PROTOCOL_MAVLINK, telemetryConfig()->providers[0].protocol);
    EXPECT_EQ(SERIAL_PORT_UART0, telemetryConfig()->providers[0].uart);
    EXPECT_EQ(BAUD_115200, telemetryConfig()->providers[0].baud);
    EXPECT_EQ(SERIAL_PORT_UART0, telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK));
    EXPECT_EQ(BAUD_115200, telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART0));

    const portSharing_e sharing = determinePortSharing(SERIAL_PORT_UART0, FUNCTION_TELEMETRY_MAVLINK);
    EXPECT_EQ(PORTSHARING_NOT_SHARED, sharing);

    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_TRUE(telemetryDetermineEnabledState(sharing));

    // Assert 2: Unrelated user PGs survive BENCH -> MAVLINK_ONLY .noinit migration untouched
    EXPECT_EQ(CONFIGURATION_STATE_CONFIGURED, systemConfig()->configurationState);
    EXPECT_STREQ("ARV3_BENCH", pilotConfig()->craftName);
    EXPECT_STREQ("NITK_PILOT", pilotConfig()->pilotName);
    EXPECT_EQ(67U, pidProfiles(0)->pid[PID_ROLL].P);
    EXPECT_EQ(19U, controlRateProfiles(0)->rcRates[FD_PITCH]);
    EXPECT_EQ(1042U, rxConfig()->mincheck);
}

TEST_F(Phase8MavlinkBootTest, RetainedMspSlotOneConflict_ClearedWithoutInvadingMavlinkTelemetry)
{
    systemConfigMutable()->configurationState = CONFIGURATION_STATE_CONFIGURED;
    strncpy(pilotConfigMutable()->craftName, "KEEP_NAME", MAX_NAME_LENGTH);

    featureDisableImmediate(FEATURE_TELEMETRY);
    mspConfigMutable()->msp_uart[0] = SERIAL_PORT_UART1;
    mspConfigMutable()->msp_uart[1] = SERIAL_PORT_UART0;
    telemetryConfigMutable()->providers[0].protocol = TELEMETRY_PROTOCOL_MAVLINK;
    telemetryConfigMutable()->providers[0].uart = SERIAL_PORT_UART2;
    telemetryConfigMutable()->providers[0].baud = BAUD_57600;

    writeConfigToEEPROM();
    pgResetAll();
    runInitEepromSequence();

    EXPECT_TRUE(featureIsEnabled(FEATURE_TELEMETRY));
    for (unsigned i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        EXPECT_NE(SERIAL_PORT_UART0, mspConfig()->msp_uart[i]);
    }
    EXPECT_EQ(TELEMETRY_PROTOCOL_MAVLINK, telemetryConfig()->providers[0].protocol);
    EXPECT_EQ(SERIAL_PORT_UART0, telemetryConfig()->providers[0].uart);
    EXPECT_EQ(BAUD_115200, telemetryConfig()->providers[0].baud);
    EXPECT_EQ(PORTSHARING_NOT_SHARED, determinePortSharing(SERIAL_PORT_UART0, FUNCTION_TELEMETRY_MAVLINK));
    EXPECT_STREQ("KEEP_NAME", pilotConfig()->craftName);
}
#endif

TEST_F(Phase8MavlinkBootTest, AuditTel7_MissingOrOlderPgDoesNotResetCompatibleSettings)
{
    for (const bool missingRecord : {false, true}) {
        SCOPED_TRACE(missingRecord ? "absent PG" : "older PG version");
        ASSERT_TRUE(resetEEPROM());
        const auto defaultMincheck = rxConfig()->mincheck;
        strcpy(pilotConfigMutable()->craftName, "MigrationControl");
        pidProfilesMutable(0)->pid[PID_ROLL].P = 67;
        rxConfigMutable()->mincheck = 1042;
        ASSERT_NE(rxConfig()->mincheck, defaultMincheck);
        writeConfigToEEPROM();
        ASSERT_TRUE(isEEPROMStructureValid());

        // Edit only the RX PG record in a real, structurally valid retained image.
        const auto readLe16 = [](const uint8_t *bytes) {
            return static_cast<size_t>(bytes[0] | (static_cast<unsigned>(bytes[1]) << 8));
        };
        size_t target = 0;
        size_t footer = 2;  // version and magic precede the PG records
        while (footer + 4 <= sizeof(eepromData) && readLe16(eepromData + footer) != 0) {
            const auto recordSize = readLe16(eepromData + footer);
            ASSERT_GE(recordSize, 6U);
            ASSERT_LE(footer + recordSize + 4, sizeof(eepromData));
            if (readLe16(eepromData + footer + 2) == PG_RX_CONFIG) {
                target = footer;
            }
            footer += recordSize;
        }
        ASSERT_NE(target, 0U);
        ASSERT_LE(footer + 4, sizeof(eepromData));
        if (missingRecord) {
            const auto recordSize = readLe16(eepromData + target);
            memmove(eepromData + target, eepromData + target + recordSize, footer + 2 - target - recordSize);
            footer -= recordSize;
        } else {
            eepromData[target + 4] ^= 1U;
        }
        const uint16_t crc = ~crc16_ccitt_update(0xffffU, eepromData, footer + 2);
        eepromData[footer + 2] = static_cast<uint8_t>(crc >> 8);
        eepromData[footer + 3] = static_cast<uint8_t>(crc);
        ASSERT_TRUE(isEEPROMVersionValid());
        ASSERT_TRUE(isEEPROMStructureValid());
        pgResetAll();

        runInitEepromSequence();

        EXPECT_FALSE(s_failureCalled);
        EXPECT_STREQ(pilotConfig()->craftName, "MigrationControl");
        EXPECT_EQ(pidProfiles(0)->pid[PID_ROLL].P, 67);
        EXPECT_EQ(rxConfig()->mincheck, defaultMincheck);
        EXPECT_TRUE(isEEPROMStructureValid());
    }
}

TEST_F(Phase8MavlinkBootTest, AuditTel7_WrongBoardOrBadCrcStillResetsTheImage)
{
    for (const bool wrongBoard : {false, true}) {
        SCOPED_TRACE(wrongBoard ? "wrong board" : "bad CRC");
        ASSERT_TRUE(resetEEPROM());
        const uint8_t defaultRollP = pidProfiles(0)->pid[PID_ROLL].P;
        strcpy(pilotConfigMutable()->craftName, "ForeignOrCorrupt");
        pidProfilesMutable(0)->pid[PID_ROLL].P = 67;
        if (wrongBoard) {
            strcpy(systemConfigMutable()->boardIdentifier, "TEST");
        }
        writeConfigToEEPROM();
        ASSERT_TRUE(isEEPROMStructureValid());
        if (!wrongBoard) {
            eepromData[8] ^= 1U;
            ASSERT_FALSE(isEEPROMStructureValid());
        }
        pgResetAll();

        runInitEepromSequence();

        EXPECT_FALSE(s_failureCalled);
        EXPECT_STREQ(systemConfig()->boardIdentifier, TARGET_BOARD_IDENTIFIER);
        EXPECT_STRNE(pilotConfig()->craftName, "ForeignOrCorrupt");
        EXPECT_EQ(pidProfiles(0)->pid[PID_ROLL].P, defaultRollP);
        EXPECT_TRUE(isEEPROMStructureValid());
    }
}
