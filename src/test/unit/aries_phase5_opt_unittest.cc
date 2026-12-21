/*
 * Test Suite: Optimization Phase 5 — Bench/Flight Build Split (BENCH | LEAN_MSP | MAVLINK_ONLY),
 *             CLI Removal, Lean Configurator MSP Trimming, Zero-Cost !USE_MSP Stubs & Stack/Errno Invariants.
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz)
 *
 * Citations & Evaluations:
 *   - knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md (Phase 5)
 *   - knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md
 *   - knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md
 *   - src/platform/ARIES/mk/ARIES.mk
 *   - src/platform/ARIES/target/ARIESV3/target.h
 *   - src/platform/ARIES/target/ARIESV3/target.mk
 *   - src/main/target/common_pre.h
 *   - src/main/msp/msp.c, src/main/msp/msp.h, src/main/msp/msp_serial.c, src/main/msp/msp_serial.h
 *   - src/main/msp/msp_box.c, src/main/msp/msp_box.h
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    #include "../main/platform.h"
    #include "build/build_config.h"
    #include "build/debug.h"
    #include "build/version.h"
    #include "cli/settings.h"
    #include "common/bitarray.h"
    #include "common/crc.h"
    #include "common/maths.h"
    #include "common/sensor_alignment.h"
    #include "common/streambuf.h"
    #include "config/config.h"
    #include "config/config_eeprom.h"
    #include "config/feature.h"
    #include "drivers/bus_spi.h"
    #include "drivers/io.h"
    #include "drivers/motor.h"
    #include "drivers/serial.h"
    #include "drivers/serial_uart.h"
    #include "drivers/serial_uart_impl.h"
    #include "drivers/system.h"
    #include "drivers/time.h"
    #include "fc/controlrate_profile.h"
    #include "fc/core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/mixer_init.h"
    #include "flight/pid.h"
    #include "flight/pid_init.h"
    #include "flight/position.h"
    #include "io/serial.h"
    #include "io/serial_feature_map.h"
    #include "msp/msp.h"
    #include "msp/msp_box.h"
    #include "msp/msp_build_info.h"
    #include "msp/msp_protocol.h"
    #include "msp/msp_protocol_v2_betaflight.h"
    #include "msp/msp_protocol_v2_common.h"
    #include "msp/msp_serial.h"
    #include "pg/gyrodev.h"
    #include "pg/msp.h"
    #include "pg/motor.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/pilot.h"
    #include "pg/rx.h"
    #include "rx/rx.h"
    #include "scheduler/scheduler.h"
    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/compass.h"
    #include "sensors/battery.h"
    #include "sensors/boardalignment.h"
    #include "sensors/current.h"
    #include "sensors/gyro.h"
    #include "sensors/gyro_init.h"
    #include "sensors/sensors.h"
    #include "sensors/voltage.h"
    #include "platform/ARIES/io_def_generated.h"
    #include "platform/ARIES/include/platform/bsp_thejas32.h"
    #include "aries_host_mmio.h"

    void thejas32_uart0_isr_proxy(void);
    void uartPollRx(void);
    void uartPollTx(void);
    uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);

    // Globals & minimal stubs for real msp.c / msp_serial.c / msp_box.c (--gc-sections)
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode = 0;

    static pidProfile_t s_pidProf;
    static controlRateConfig_t s_rateProf;
    static batteryProfile_t s_batProf;
    pidProfile_t *currentPidProfile = &s_pidProf;
    controlRateConfig_t *currentControlRateProfile = &s_rateProf;
    const batteryProfile_t *currentBatteryProfile = &s_batProf;
    uint8_t detectedSensors[SENSOR_INDEX_COUNT] = { 0 };
    uint8_t detectedGyros[GYRO_COUNT] = { 0 };
    rssiSource_e rssiSource = (rssiSource_e)0;
    rxRuntimeState_t rxRuntimeState;
    gyro_t gyro;
    acc_t acc;
    attitudeEulerAngles_t attitude;
    quaternion_t imuAttitudeQuaternion = QUATERNION_INITIALIZE;
    float motor[MAX_SUPPORTED_MOTORS];
    float motor_disarmed[MAX_SUPPORTED_MOTORS];
    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    const uint32_t baudRates[BAUD_COUNT] = {
        0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000, 460800, 500000, 921600
    };
    const serialPortIdentifier_e serialPortIdentifiers[SERIAL_PORT_COUNT] = {
        SERIAL_PORT_UART0,
#ifdef USE_UART1
        SERIAL_PORT_USART1,
#endif
#ifdef USE_UART2
        SERIAL_PORT_USART2,
#endif
    };
    const char pidNames[] = "ROLL\0PITCH\0YAW\0LEVEL\0";
    const uint8_t voltageMeterADCtoIDMap[MAX_VOLTAGE_SENSOR_ADC] = { 0 };
    const uint8_t supportedVoltageMeterCount = 0;
    const uint8_t voltageMeterIds[] = { 0 };
    const uint8_t supportedCurrentMeterCount = 0;
    const uint8_t currentMeterIds[] = { 0 };
    const char * const buildKey = "PH5";
    const char * const releaseName = "PH5TEST";
    const char * const buildDate = __DATE__;
    const char * const buildTime = __TIME__;
    const char * const shortGitRevision = "ph5test";
    const char * const targetName = TARGET_BOARD_IDENTIFIER;

    static serialPort_t *s_boundUart0 = nullptr;
    static uint32_t s_eepromWrites = 0U;
    static uint32_t s_cliEntries = 0U;

    PG_REGISTER(mspConfig_t, mspConfig, PG_MSP_CONFIG, 0);
    PG_REGISTER(serialConfig_t, serialConfig, PG_SERIAL_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);
    PG_REGISTER(boardAlignment_t, boardAlignment, PG_BOARD_ALIGNMENT, 0);
    PG_REGISTER(armingConfig_t, armingConfig, PG_ARMING_CONFIG, 0);
    PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
    PG_REGISTER(featureConfig_t, featureConfig, PG_FEATURE_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER_ARRAY(controlRateConfig_t, CONTROL_RATE_PROFILE_COUNT, controlRateProfiles, PG_CONTROL_RATE_PROFILES, 0);
    PG_REGISTER_ARRAY(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 0);
    PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 4);
    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER_ARRAY(rxFailsafeChannelConfig_t, MAX_SUPPORTED_RC_CHANNEL_COUNT, rxFailsafeChannelConfigs, PG_RX_FAILSAFE_CHANNEL_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
    PG_REGISTER(imuConfig_t, imuConfig, PG_IMU_CONFIG, 3);
    PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
    PG_REGISTER_ARRAY(gyroDeviceConfig_t, MAX_GYRODEV_COUNT, gyroDeviceConfig, PG_GYRO_DEVICE_CONFIG, 1);
    PG_REGISTER(currentSensorADCConfig_t, currentSensorADCConfig, PG_CURRENT_SENSOR_ADC_CONFIG, 0);
    PG_REGISTER_ARRAY(voltageSensorADCConfig_t, MAX_VOLTAGE_SENSOR_ADC, voltageSensorADCConfig, PG_VOLTAGE_SENSOR_ADC_CONFIG, 0);
    PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 1);
    PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 1);
    PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 4);
    mag_t mag;
    void compassStartCalibration(void) {}
    int16_t getEstimatedVario(void) { return 0; }
    uint16_t i2cGetErrorCounter(void) { return 0; }
    uint8_t i2cGetRegisteredDeviceCount(void) { return 0; }

    void setRebootRequired(void) {}
    #include "flight/aries_logger.h"
    ariesLogResult_e ariesLoggerFlushPendingClose(uint32_t) { return ARIES_LOG_OK; }
    void motorShutdown(void) {}

    serialPort_t *openSerialPort(serialPortIdentifier_e id, serialPortFunction_e,
                                 serialReceiveCallbackPtr cb, void *cbData,
                                 uint32_t baudRate, portMode_e mode, portOptions_e options) {
        if (id == SERIAL_PORT_UART0 || id == SERIAL_PORT_USB_VCP) {
            s_boundUart0 = uartOpen(SERIAL_PORT_UART0, cb, cbData, baudRate, mode, options);
            return s_boundUart0;
        }
        return nullptr;
    }

    void closeSerialPort(serialPort_t *) {}
    void waitForSerialPortToFinishTransmitting(serialPort_t *port) {
        for (int i = 0; i < 64 && port && !isSerialTransmitBufferEmpty(port); i++) {
            THEJAS32_UART(0).UART_LSR = 0x60U;
            uartPollTx();
        }
    }

    bool isSerialPortShared(serialPortIdentifier_e, uint16_t, serialPortFunction_e) { return false; }
    bool serialIsPortAvailable(serialPortIdentifier_e id) { return id == SERIAL_PORT_UART0; }
    uint8_t serialSynthesizePortBaud(serialPortIdentifier_e, serialBaudClass_e) { return BAUD_115200; }
    uint8_t serialDefaultPortBaud(serialBaudClass_e) { return BAUD_115200; }
    unsigned serialImpliedMspPorts(serialPortIdentifier_e *, unsigned) { return 0U; }
    uint32_t serialSynthesizeFunctionMask(serialPortIdentifier_e) { return FUNCTION_MSP; }
    serialPortIdentifier_e displayPortMspGetSerial(void) { return SERIAL_PORT_NONE; }

    // TDD Step 1 only: Before #undef USE_CLI is added to target.h for ARIES_FLIGHT_MODE_LEAN_MSP,
    // real msp.c / msp_serial.c still reference these symbols. Once USE_CLI is undefined, these disappear!
#ifdef USE_CLI
    void cliEnter(serialPort_t *, bool) { s_cliEntries++; }
    bool cliProcess(void) { return false; }
    bool cliSetSettingByName(const char *) { return false; }
    int cliGetSettingByName(const char *, char *, int) { return -1; }
    int cliGetSettingInfoByName(const char *, int, char *, int, int *) { return -1; }
#endif

    void writeEEPROM(void) { s_eepromWrites++; }
    bool readEEPROM(void) { return true; }
    void writeReadEeprom(void *) { s_eepromWrites++; }
    bool resetEEPROM(void) { return true; }
    bool getRebootRequired(void) { return false; }
    void schedulerIgnoreTaskExecTime(void) {}
    void schedulerIgnoreTaskStateTime(void) {}
    timeDelta_t getTaskDeltaTimeUs(taskId_e) { return 1000; }
    bool featureIsEnabled(uint32_t) { return false; }
    bool featureIsConfigured(uint32_t) { return false; }
    void featureEnableImmediate(uint32_t) {}
    void featureDisableImmediate(uint32_t) {}
    void featureConfigReplace(uint32_t) {}
    uint32_t featureMask(void) { return 0U; }
    void beeperConfirmationBeeps(uint8_t) {}
    void systemBeep(bool) {}
    void disarm(flightLogDisarmReason_e) { DISABLE_ARMING_FLAG(ARMED); }
    uint16_t getAverageSystemLoadPercent(void) { return 4U; }
    uint32_t getSysTickExeTimeUs(void) { return 250U; }
    void getTargetName(char *dst, int maxLen) { strncpy(dst, TARGET_BOARD_IDENTIFIER, (size_t)maxLen); }
    const char *getMcuTypeName(void) { return "THEJAS32"; }
    const char *getBoardName(void) { return "ARIESV3"; }
    const char *getManufacturerId(void) { return "CDAC"; }
    bool boardInformationIsSet(void) { return true; }
    bool setBoardName(const char *) { return true; }
    bool setManufacturerId(const char *) { return true; }
    bool persistBoardInformation(void) { return true; }
    void sbufWriteBuildInfoFlags(sbuf_t *dst) { sbufWriteU16(dst, 0U); }
    uint8_t getCurrentPidProfileIndex(void) { return 0U; }
    uint8_t getCurrentControlRateProfileIndex(void) { return 0U; }
    uint8_t getCurrentBatteryProfileIndex(void) { return 0U; }
    void changeBatteryProfile(uint8_t) {}
    void changePidProfile(uint8_t) {}
    void changeControlRateProfile(uint8_t) {}
    void pidCopyProfile(uint8_t, uint8_t) {}
    void copyControlRateProfile(uint8_t, uint8_t) {}
    void resetPidProfile(pidProfile_t *) {}
    void pidInitConfig(const pidProfile_t *) {}
    void pidInitFilters(const pidProfile_t *) {}
    void initEscEndpoints(void) {}
    void mixerInitProfile(void) {}
    uint8_t getMotorCount(void) { return 4U; }
    bool motorIsEnabled(void) { return true; }
    bool motorIsMotorEnabled(unsigned i) { return i < 4U; }
    uint16_t motorConvertToExternal(float v) { return (uint16_t)v; }
    float motorConvertFromExternal(uint16_t v) { return (float)v; }
    bool checkMotorProtocolEnabled(const motorDevConfig_t *, bool *isDshot) {
        if (isDshot) {
            *isDshot = false;
        }
        return true;
    }
    uint8_t spiGetRegisteredDeviceCount(void) { return 1U; }
    void accStartCalibration(void) {}
    bool accHasBeenCalibrated(void) { return true; }
    void validateAndFixGyroConfig(void) {}
    void gyroInitFilters(void) {}
    int16_t gyroRateDps(int) { return 0; }
    int firstEnabledGyro(void) { return 0; }
    uint8_t getGyroDetectedFlags(void) { return 0U; }
    int32_t getEstimatedAltitudeCm(void) { return 0; }
    uint16_t getLegacyBatteryVoltage(void) { return 168U; }
    uint16_t getBatteryVoltage(void) { return 1680U; }
    uint8_t getBatteryCellCount(void) { return 4U; }
    batteryState_e getBatteryState(void) { return BATTERY_OK; }
    int32_t getMAhDrawn(void) { return 0; }
    int32_t getAmperage(void) { return 0; }
    uint16_t getRssi(void) { return 0U; }
    void setRssiMsp(uint8_t) {}
    bool getRxBindSupported(void) { return false; }
    bool startRxBind(void) { return false; }
    void initRcProcessing(void) {}
    void activeAdjustmentRangeReset(void) {}
    void voltageMeterRead(voltageMeterId_e, voltageMeter_t *m) { memset(m, 0, sizeof(*m)); }
    void currentMeterRead(currentMeterId_e, currentMeter_t *m) { memset(m, 0, sizeof(*m)); }
    void mspArmingDisableByDescriptor(mspDescriptor_t) {}
    void mspArmingEnableByDescriptor(mspDescriptor_t) {}
    bool mspIsMspArmingEnabled(void) { return false; }
    void runawayTakeoffTemporaryDisable(uint8_t) {}
    void serialRemovePort(serialPortIdentifier_e) {}
    bool serialIsPortConfigurable(serialPortIdentifier_e) { return true; }
    bool isFixedWing(void) { return false; }
    bool autopilotAltitudeControlAvailable(void) { return false; }
    bool autopilotPositionControlAvailable(void) { return false; }
    void rcControlsInit(void) {}
    serialPort_t *uartOpen(serialPortIdentifier_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e);
}

namespace {

static std::string readRepoFile(const char *relPath)
{
    const char *prefixes[] = { "", "../../", "../../../", "../../../../" };
    for (const char *prefix : prefixes) {
        std::string full = std::string(prefix) + relPath;
        FILE *fp = fopen(full.c_str(), "rb");
        if (fp) {
            std::string out;
            char buf[2048];
            size_t n = 0;
            while ((n = fread(buf, 1, sizeof(buf), fp)) > 0) {
                out.append(buf, n);
            }
            fclose(fp);
            return out;
        }
    }
    return "";
}

static mspResult_e invokeMspCommand(int16_t cmdId, const std::vector<uint8_t> &payload, std::vector<uint8_t> &replyPayload)
{
    uint8_t inBuf[192] = { 0 };
    uint8_t outBuf[512] = { 0 };
    if (!payload.empty() && payload.size() <= sizeof(inBuf)) {
        memcpy(inBuf, payload.data(), payload.size());
    }

    mspPacket_t cmd = {};
    cmd.cmd = cmdId;
    cmd.buf.ptr = inBuf;
    cmd.buf.end = inBuf + payload.size();

    mspPacket_t reply = {};
    reply.buf.ptr = outBuf;
    reply.buf.end = outBuf + sizeof(outBuf);

    mspPostProcessFnPtr postFn = nullptr;
    const mspResult_e res = mspFcProcessCommand(0, &cmd, &reply, &postFn);
    if (res == MSP_RESULT_ACK) {
        const size_t len = (size_t)(reply.buf.ptr - outBuf);
        replyPayload.assign(outBuf, outBuf + len);
    } else {
        replyPayload.clear();
    }
    return res;
}

static std::vector<uint8_t> buildMspV1Frame(uint8_t cmd, const std::vector<uint8_t> &payload = {})
{
    std::vector<uint8_t> f = { '$', 'M', '<', (uint8_t)payload.size(), cmd };
    uint8_t crc = (uint8_t)(payload.size() ^ cmd);
    for (uint8_t b : payload) {
        f.push_back(b);
        crc ^= b;
    }
    f.push_back(crc);
    return f;
}

} // namespace

class AriesPhase5OptTest : public ::testing::Test {
protected:
    void SetUp() override {
        thejas32_host_reset_all();
        IOInitGlobal();
        pgResetAll();
        s_boundUart0 = nullptr;
        s_eepromWrites = 0U;
        s_cliEntries = 0U;
        armingFlags = 0U;
        memset(motor, 0, sizeof(motor));
        for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
            motor_disarmed[i] = 1000.0f;
        }

        memcpy(systemConfigMutable()->boardIdentifier, TARGET_BOARD_IDENTIFIER, BOARD_IDENTIFIER_LENGTH);
        mspConfigMutable()->msp_uart[0] = SERIAL_PORT_UART0;
        serialConfigMutable()->reboot_character = 'R';

        serialPinConfig_t pinCfg = {};
        pinCfg.ioTagTx[0] = DEFIO_TAG_E__PB0;
        pinCfg.ioTagRx[0] = DEFIO_TAG_E__PB1;
        uartPinConfigure(&pinCfg);

        thejas32_host_mcycle_set(1000000ULL);
        mspInit();
        mspSerialInit();
    }

    void sendRawToUart0AndCapture(const std::vector<uint8_t> &bytes, std::vector<uint8_t> &txOut) {
        ASSERT_NE(s_boundUart0, nullptr);
        for (uint8_t b : bytes) {
            THEJAS32_UART(0).UART_DR = b;
            THEJAS32_UART(0).UART_LSR = 0x01U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
            handle_trap(0x8000000BUL, 0U, nullptr);
        }
        for (int pass = 0; pass < 4 && serialRxBytesWaiting(s_boundUart0); pass++) {
            mspSerialProcess(MSP_EVALUATE_NON_MSP_DATA, mspFcProcessCommand, mspFcProcessReply);
        }
        uint32_t tail = s_boundUart0->txBufferTail;
        const uint32_t head = s_boundUart0->txBufferHead;
        const uint32_t cap = s_boundUart0->txBufferSize;
        while (tail != head) {
            txOut.push_back((uint8_t)s_boundUart0->txBuffer[tail]);
            tail = (tail + 1U) % cap;
        }
        for (int i = 0; i < 64 && !isSerialTransmitBufferEmpty(s_boundUart0); i++) {
            THEJAS32_UART(0).UART_LSR = 0x60U;
            uartPollTx();
        }
        EXPECT_TRUE(isSerialTransmitBufferEmpty(s_boundUart0));
    }
};

// =============================================================================
// TEST 01: ARIES.mk & target.mk Profile Switch (BENCH | LEAN_MSP | MAVLINK_ONLY)
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_01_AriesMkAndTargetMk_FlightModeSwitchValidationAndExcludes)
{
    // Arrange
    const std::string ariesMk = readRepoFile("src/platform/ARIES/mk/ARIES.mk");
    const std::string targetMk = readRepoFile("src/platform/ARIES/target/ARIESV3/target.mk");
    ASSERT_FALSE(ariesMk.empty());
    ASSERT_FALSE(targetMk.empty());

    // Assert: ARIES.mk defines default BENCH profile, rejects unknown modes cleanly, and forwards define
    EXPECT_NE(ariesMk.find("ARIES_FLIGHT_MODE ?= BENCH"), std::string::npos)
        << "ARIES.mk must default ARIES_FLIGHT_MODE to BENCH so existing bench targets/tests stay intact!";
    EXPECT_NE(ariesMk.find("BENCH LEAN_MSP MAVLINK_ONLY"), std::string::npos)
        << "ARIES.mk must enumerate valid build modes: BENCH, LEAN_MSP, MAVLINK_ONLY!";
    EXPECT_NE(ariesMk.find("$(error "), std::string::npos)
        << "ARIES.mk must fail fast on unsupported ARIES_FLIGHT_MODE values!";
    EXPECT_NE(ariesMk.find("-DARIES_FLIGHT_MODE_$(ARIES_FLIGHT_MODE)=1"), std::string::npos)
        << "ARIES.mk DEVICE_FLAGS must export -DARIES_FLIGHT_MODE_$(ARIES_FLIGHT_MODE)=1!";

    // Assert: target.mk excludes CLI for LEAN_MSP & MAVLINK_ONLY, and MSP/settings for MAVLINK_ONLY
    EXPECT_NE(targetMk.find("ARIES_FLIGHT_MODE"), std::string::npos)
        << "target.mk must key MCU_EXCLUDES off ARIES_FLIGHT_MODE!";
    EXPECT_NE(targetMk.find("cli/cli.c"), std::string::npos)
        << "target.mk must exclude cli/cli.c in LEAN_MSP and MAVLINK_ONLY modes!";
    EXPECT_NE(targetMk.find("msp/msp.c"), std::string::npos)
        << "target.mk must exclude msp/msp.c in MAVLINK_ONLY mode!";
    EXPECT_NE(targetMk.find("msp/msp_serial.c"), std::string::npos)
        << "target.mk must exclude msp/msp_serial.c in MAVLINK_ONLY mode!";
    EXPECT_NE(targetMk.find("msp/msp_box.c"), std::string::npos)
        << "target.mk must exclude msp/msp_box.c in MAVLINK_ONLY mode!";
    EXPECT_NE(targetMk.find("cli/settings.c"), std::string::npos)
        << "target.mk must exclude cli/settings.c in MAVLINK_ONLY mode!";
}

// =============================================================================
// TEST 02: Preprocessor Profile Isolation in common_pre.h and target.h
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_02_PreprocessorProfiles_CommonPreUseMspAndTargetHModeIsolation)
{
    // Arrange
    const std::string commonPre = readRepoFile("src/main/target/common_pre.h");
    const std::string targetH = readRepoFile("src/platform/ARIES/target/ARIESV3/target.h");
    ASSERT_FALSE(commonPre.empty());
    ASSERT_FALSE(targetH.empty());

    // Assert: common_pre.h enables USE_MSP by default without disturbing upstream targets
    EXPECT_NE(commonPre.find("#define USE_MSP"), std::string::npos)
        << "common_pre.h must define USE_MSP by default so MAVLINK_ONLY targets can cleanly #undef USE_MSP!";

    // Assert: target.h defines LEAN_MSP and MAVLINK_ONLY profile gates while keeping BENCH default
    EXPECT_NE(targetH.find("ARIES_FLIGHT_MODE_LEAN_MSP"), std::string::npos);
    EXPECT_NE(targetH.find("ARIES_FLIGHT_MODE_MAVLINK_ONLY"), std::string::npos);
    EXPECT_NE(targetH.find("#undef USE_CLI"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_MSP_LEAN"), std::string::npos);
    EXPECT_NE(targetH.find("#undef USE_MSP"), std::string::npos);

    // Assert: This test compiles under ARIES_FLIGHT_MODE_LEAN_MSP=1 -> active preprocessor invariants!
#ifdef USE_CLI
    ADD_FAILURE() << "ARIES_FLIGHT_MODE_LEAN_MSP must undefine USE_CLI in target.h!";
#endif
#ifndef USE_MSP
    ADD_FAILURE() << "ARIES_FLIGHT_MODE_LEAN_MSP must keep USE_MSP enabled for Configurator access!";
#endif
#ifndef USE_MSP_LEAN
    ADD_FAILURE() << "ARIES_FLIGHT_MODE_LEAN_MSP must define USE_MSP_LEAN for MSP handler pruning!";
#endif
#if !defined(USE_GYRO) || !defined(USE_ACC) || !defined(USE_MOTOR) || !defined(USE_QUAD_MIXER_ONLY)
    ADD_FAILURE() << "ARIES_FLIGHT_MODE_LEAN_MSP must preserve 1 kHz IMU, Motor, and Quad-X mixer flight core!";
#endif
    EXPECT_EQ(EEPROM_SIZE, 8192);
    EXPECT_EQ(PID_PROFILE_COUNT, 1);
    EXPECT_EQ(CONTROL_RATE_PROFILE_COUNT, 1);
    EXPECT_EQ(BATTERY_PROFILE_COUNT, 1);
}

// =============================================================================
// TEST 03: LEAN_MSP Preserves Essential Betaflight Configurator Handshake, 1/1/1, IMU,
//          Quad-X M1..M4 Slider Test, Safety Toggle & EEPROM Write
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_03_LeanMspRuntime_RealMspConfiguratorHandshakeStatus111ImuAndMotors)
{
    // Arrange
    std::vector<uint8_t> reply;

    // Act & Assert: 7-Step Handshake + MCU Info
    EXPECT_EQ(invokeMspCommand(MSP_API_VERSION, {}, reply), MSP_RESULT_ACK);
    ASSERT_GE(reply.size(), 3U);
    EXPECT_EQ(reply[1], API_VERSION_MAJOR);
    EXPECT_EQ(reply[2], API_VERSION_MINOR);

    EXPECT_EQ(invokeMspCommand(MSP_FC_VARIANT, {}, reply), MSP_RESULT_ACK);
    ASSERT_EQ(reply.size(), 4U);
    EXPECT_EQ(memcmp(reply.data(), "BTFL", 4), 0);

    EXPECT_EQ(invokeMspCommand(MSP_FC_VERSION, {}, reply), MSP_RESULT_ACK);
    EXPECT_GE(reply.size(), 3U);

    EXPECT_EQ(invokeMspCommand(MSP_BOARD_INFO, {}, reply), MSP_RESULT_ACK);
    ASSERT_GE(reply.size(), 4U);
    EXPECT_EQ(memcmp(reply.data(), "ARV3", 4), 0);

    EXPECT_EQ(invokeMspCommand(MSP_BUILD_INFO, {}, reply), MSP_RESULT_ACK);
    EXPECT_GE(reply.size(), 19U);

    EXPECT_EQ(invokeMspCommand(MSP2_MCU_INFO, {}, reply), MSP_RESULT_ACK);
    EXPECT_GE(reply.size(), 10U);

    EXPECT_EQ(invokeMspCommand(MSP_UID, {}, reply), MSP_RESULT_ACK);
    EXPECT_EQ(reply.size(), 12U);

    // MSP_STATUS_EX must still return valid 27-byte frame with 1/1/1 profile counts
    EXPECT_EQ(invokeMspCommand(MSP_STATUS_EX, {}, reply), MSP_RESULT_ACK);
    ASSERT_GE(reply.size(), 27U);
    EXPECT_EQ(reply[13], 1U); // PID_PROFILE_COUNT
    EXPECT_EQ(reply[24], 1U); // CONTROL_RATE_PROFILE_COUNT
    EXPECT_EQ(reply[25], 1U); // BATTERY_PROFILE_COUNT

    // Sensors, BoxNames, and Text persistence
    EXPECT_EQ(invokeMspCommand(MSP_RAW_IMU, {}, reply), MSP_RESULT_ACK);
    EXPECT_EQ(reply.size(), 18U);
    EXPECT_EQ(invokeMspCommand(MSP_ATTITUDE, {}, reply), MSP_RESULT_ACK);
    EXPECT_EQ(reply.size(), 6U);
    EXPECT_EQ(invokeMspCommand(MSP_BOXNAMES, { 0 }, reply), MSP_RESULT_ACK);
    EXPECT_GT(reply.size(), 0U);

    const std::vector<uint8_t> pilotPayload = { MSP2TEXT_PILOT_NAME, 4, 'I', 'v', 'a', 'n' };
    EXPECT_EQ(invokeMspCommand(MSP2_SET_TEXT, pilotPayload, reply), MSP_RESULT_ACK);
    EXPECT_EQ(invokeMspCommand(MSP2_GET_TEXT, { MSP2TEXT_PILOT_NAME }, reply), MSP_RESULT_ACK);
    ASSERT_GE(reply.size(), 6U);
    EXPECT_EQ(reply[0], MSP2TEXT_PILOT_NAME);
    EXPECT_EQ(reply[1], 4U);
    EXPECT_EQ(memcmp(&reply[2], "Ivan", 4), 0);

    // Motors tab: drive M1..M4 sliders via MSP_SET_MOTOR (cmd=214) -> updates motor_disarmed[0..3]
    // then propagate disarmed outputs into motor[0..3] (as Quad-X mixTable does) and verify MSP_MOTOR
    const uint16_t cmdMotors[8] = { 1250U, 1360U, 1470U, 1580U, 1000U, 1000U, 1000U, 1000U };
    std::vector<uint8_t> motorPayload(16);
    memcpy(motorPayload.data(), cmdMotors, 16);
    EXPECT_EQ(invokeMspCommand(MSP_SET_MOTOR, motorPayload, reply), MSP_RESULT_ACK);
    for (int i = 0; i < 4; i++) {
        EXPECT_FLOAT_EQ(motor_disarmed[i], (float)cmdMotors[i]);
        motor[i] = motor_disarmed[i];
    }

    EXPECT_EQ(invokeMspCommand(MSP_MOTOR, {}, reply), MSP_RESULT_ACK);
    ASSERT_EQ(reply.size(), 16U);
    for (int i = 0; i < 4; i++) {
        const uint16_t got = (uint16_t)(reply[2 * i] | (reply[2 * i + 1] << 8));
        EXPECT_EQ(got, cmdMotors[i]);
    }
    for (int i = 4; i < 8; i++) {
        const uint16_t got = (uint16_t)(reply[2 * i] | (reply[2 * i + 1] << 8));
        EXPECT_EQ(got, 0U);
    }

    // EEPROM save refused while armed, accepted while disarmed; REBOOT allowed
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(invokeMspCommand(MSP_EEPROM_WRITE, {}, reply), MSP_RESULT_ERROR);
    EXPECT_EQ(s_eepromWrites, 0U);
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(invokeMspCommand(MSP_EEPROM_WRITE, {}, reply), MSP_RESULT_ACK);
    EXPECT_EQ(s_eepromWrites, 1U);
    EXPECT_EQ(invokeMspCommand(MSP_DEBUG, {}, reply), MSP_RESULT_ACK);
    EXPECT_EQ(invokeMspCommand(MSP_REBOOT, {}, reply), MSP_RESULT_ACK);
}

TEST_F(AriesPhase5OptTest, CutdownMspUsesEnumBoundsWithoutCliStrings)
{
    std::vector<uint8_t> reply;
    std::vector<uint8_t> config = { 15, 10, 0xb0, 0x04, 1, 5, 0, 1 };
    ASSERT_EQ(lookupTables[TABLE_FAILSAFE].values, nullptr);
    ASSERT_EQ(lookupTables[TABLE_FAILSAFE_SWITCH_MODE].values, nullptr);

    ASSERT_EQ(invokeMspCommand(MSP_SET_FAILSAFE_CONFIG, config, reply), MSP_RESULT_ACK);
    ASSERT_EQ(invokeMspCommand(MSP_FAILSAFE_CONFIG, {}, reply), MSP_RESULT_ACK);
    ASSERT_EQ(reply.size(), config.size());
    EXPECT_EQ(reply[4], 1);
    EXPECT_EQ(reply[7], 1);

    config[4] = 255;
    config[7] = 255;
    ASSERT_EQ(invokeMspCommand(MSP_SET_FAILSAFE_CONFIG, config, reply), MSP_RESULT_ACK);
    ASSERT_EQ(invokeMspCommand(MSP_FAILSAFE_CONFIG, {}, reply), MSP_RESULT_ACK);
    ASSERT_EQ(reply.size(), config.size());
    EXPECT_EQ(reply[4], 2);
    EXPECT_EQ(reply[7], 2);
}

// =============================================================================
// TEST 04: LEAN_MSP Trims Dead/Redundant Handlers & Ignores CLI Triggers Safely
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_04_LeanMspTrimmedCommandsAndCliLockout_RejectUnusedAndIgnoreCliTriggers)
{
    // Arrange
    std::vector<uint8_t> reply;

    // Act & Assert: CLI over MSP & trimmed multi-airframe/legacy handlers must return MSP_RESULT_ERROR
    const int16_t trimmedCmds[] = {
        MSP2_CLI_SETTING,
        MSP2_CLI_SETTING_INFO,
        MSP_WING,
        MSP_SET_WING,
        MSP_PITOT,
        MSP_SONAR_ALTITUDE,
        MSP_MULTIPLE_MSP,
        MSP_COPY_PROFILE,
        MSP_SELECT_SETTING,
        MSP_PIDNAMES,
        MSP_PID_CONTROLLER,
        MSP_SET_PID_CONTROLLER,
        MSP_TX_INFO,
        MSP_SET_TX_INFO,
        MSP_NAME,
        MSP_SET_NAME,
        MSP_MOTOR_TELEMETRY,
        MSP2_MOTOR_OUTPUT_REORDERING,
        MSP2_SET_MOTOR_OUTPUT_REORDERING,
    };

    for (int16_t cmdId : trimmedCmds) {
        const std::vector<uint8_t> dummyPayload = { 0, 1, 2, 3 };
        EXPECT_EQ(invokeMspCommand(cmdId, dummyPayload, reply), MSP_RESULT_ERROR)
            << "Command ID " << cmdId << " must be stripped in USE_MSP_LEAN mode!";
    }

    // Feeding '#', '\r', '\n', or binary CLI trigger (0x02) must NOT lock UART0 into CLI mode
    std::vector<uint8_t> rxNoiseThenMsp = { '#', '\r', '\n', 0x02, 'g', 'e', 't', '\n', 0x03 };
    const std::vector<uint8_t> apiReq = buildMspV1Frame(MSP_API_VERSION);
    rxNoiseThenMsp.insert(rxNoiseThenMsp.end(), apiReq.begin(), apiReq.end());

    std::vector<uint8_t> txOut;
    sendRawToUart0AndCapture(rxNoiseThenMsp, txOut);

    EXPECT_EQ(s_cliEntries, 0U)
        << "LEAN_MSP must never enter interactive/binary CLI on '#', '\\r', or 0x02!";
    ASSERT_GE(txOut.size(), 9U);
    EXPECT_EQ(txOut[0], '$');
    EXPECT_EQ(txOut[1], 'M');
    EXPECT_EQ(txOut[2], '>');
    EXPECT_EQ(txOut[4], MSP_API_VERSION);
}

// =============================================================================
// TEST 05: MAVLINK_ONLY Zero-Cost !USE_MSP Header Stubs & Caller Safety
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_05_MavlinkOnly_ZeroCostNoMspHeaderStubsAndCallerBuildClean)
{
    // Arrange
    const std::string mspH = readRepoFile("src/main/msp/msp.h");
    const std::string mspSerialH = readRepoFile("src/main/msp/msp_serial.h");
    const std::string mspBoxH = readRepoFile("src/main/msp/msp_box.h");
    const std::string configC = readRepoFile("src/main/config/config.c");
    const std::string initC = readRepoFile("src/main/fc/init.c");
    const std::string tasksC = readRepoFile("src/main/fc/tasks.c");

    ASSERT_FALSE(mspH.empty());
    ASSERT_FALSE(mspSerialH.empty());
    ASSERT_FALSE(mspBoxH.empty());

    // Assert: Headers wrap active declarations in #ifdef USE_MSP and supply zero-cost stubs under #else
    EXPECT_NE(mspH.find("ifdef USE_MSP"), std::string::npos)
        << "msp.h must gate declarations under USE_MSP and define zero-cost !USE_MSP stubs!";
    EXPECT_NE(mspSerialH.find("ifdef USE_MSP"), std::string::npos)
        << "msp_serial.h must gate declarations under USE_MSP and define zero-cost !USE_MSP stubs!";
    EXPECT_NE(mspBoxH.find("ifdef USE_MSP"), std::string::npos)
        << "msp_box.h must gate declarations under USE_MSP and define zero-cost !USE_MSP stubs!";

    // Verify essential no-op stub names exist when MSP files are excluded from MAVLINK_ONLY builds
    EXPECT_NE(mspSerialH.find("mspSerialIsConfiguratorActive"), std::string::npos);
    EXPECT_NE(mspSerialH.find("mspSerialProcess"), std::string::npos);
    EXPECT_NE(mspSerialH.find("mspSerialAllocatePorts"), std::string::npos);
    EXPECT_NE(mspBoxH.find("initActiveBoxIds"), std::string::npos);
    EXPECT_NE(mspH.find("mspInit"), std::string::npos);

    // Ensure taskHandleSerial / initPhase3 / initEEPROM remain linkable cleanly
    EXPECT_NE(tasksC.find("taskHandleSerial"), std::string::npos);
    EXPECT_NE(initC.find("mspInit()"), std::string::npos);
    EXPECT_NE(configC.find("initActiveBoxIds()"), std::string::npos);
}

// =============================================================================
// TEST 06: 8 KB Stack Safety & Non-NULL Bare-Metal __errno Across CLI-Free Builds
// =============================================================================
TEST_F(AriesPhase5OptTest, Test_06_StackHeadroomAndBaremetalErrnoInvariant_PreservedAcrossModes)
{
    // Arrange
    const std::string ldScript = readRepoFile("src/platform/ARIES/link/aries_v3.ld");
    const std::string sysC = readRepoFile("src/platform/ARIES/system.c");
    const std::string elfAudit = readRepoFile("src/test/unit/aries_elf_invariants_unittest.py");

    ASSERT_FALSE(ldScript.empty());
    ASSERT_FALSE(sysC.empty());
    ASSERT_FALSE(elfAudit.empty());

    // Assert: 8 KB stack reserve & 32 B guard band remain enforced (zero bootloader RAM collision)
    EXPECT_NE(ldScript.find("LENGTH = 242K"), std::string::npos);
    EXPECT_NE(ldScript.find("ASSERT(_stack_size >= 0x2000"), std::string::npos);
    EXPECT_NE(ldScript.find("ASSERT(_sstack >= (_enoinit + 32)"), std::string::npos);

    // Assert: system.c keeps bare-metal __errno() & __getreent() so sqrtf(x < 0) never dereferences 0x0
    EXPECT_NE(sysC.find("thejas32_reent"), std::string::npos);
    EXPECT_NE(sysC.find("__errno(void)"), std::string::npos);

    // Assert: ELF invariant audit verifies non-NULL __errno(), bans getreent.o, and allows
    // garbage-collected __getreent ONLY when strtoll/strtoull are also absent (CLI-free flight builds)
    EXPECT_NE(elfAudit.find("has_strtoll"), std::string::npos)
        << "aries_elf_invariants_unittest.py test_07 must permit GC'd __getreent when strtoll/strtoull are omitted in CLI-free builds!";
    EXPECT_NE(elfAudit.find("getreent.o"), std::string::npos);
}
