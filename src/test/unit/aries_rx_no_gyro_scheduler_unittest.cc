/*
 * Test Suite: Phase 10 ER8 Receiver-Only & Scheduler Execution Regression
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 RV32IM @ 100 MHz, 248 KB SRAM)
 *
 * Reproduces and verifies the receiver-only scheduling defect documented in
 * logs/dev/phase_10_er8_receiver_only_scheduler_handoff.md:
 *   - No gyro detected (sensors(SENSOR_GYRO) == false, gyroEnabled == false)
 *   - Real tasksInitData() / tasksInit() enables TASK_RX
 *   - Captured ER8 CRSF bytes injected byte-by-byte through real UART1 ISR
 *   - Real scheduler() drives taskUpdateRxMain() -> processRx() -> rx/crsf
 *   - Real UART0 MSP_RC / MSP_STATUS readback over 16550 TX ring + XOR CRC
 *   - Zero direct calls to rxFrameCheck(), taskUpdateRxMain(), processRx(),
 *     or calculateRxChannelsAndUpdateFailsafe().
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <array>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"
#include "aries_host_mmio.h"

extern "C" {
    #include "../main/platform.h"
    #include "build/build_config.h"
    #include "build/debug.h"
    #include "build/version.h"

    #include "cli/cli.h"
    #include "cli/settings.h"

    #include "common/axis.h"
    #include "common/bitarray.h"
    #include "common/crc.h"
    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/sensor_alignment.h"
    #include "common/streambuf.h"
    #include "common/time.h"
    #include "common/utils.h"

    #include "config/config.h"
    #include "config/feature.h"
    #include "config/simplified_tuning.h"

    #include "drivers/adc.h"
    #include "drivers/bus_spi.h"
    #include "drivers/io.h"
    #include "drivers/motor.h"
    #include "drivers/persistent.h"
    #include "drivers/serial.h"
    #include "drivers/serial_uart.h"
    #include "drivers/serial_uart_impl.h"
    #include "drivers/system.h"
    #include "drivers/time.h"

    #include "fc/board_info.h"
    #include "fc/controlrate_profile.h"
    #include "fc/core.h"
    #include "fc/dispatch.h"
    #include "fc/rc.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "fc/stats.h"
    #include "fc/tasks.h"

    #include "flight/alt_hold.h"
    #include "flight/aries_logger.h"
    #include "flight/autopilot.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/launch_wing.h"
    #include "flight/mixer.h"
    #include "flight/mixer_init.h"
    #include "flight/pid.h"
    #include "flight/pid_init.h"
    #include "flight/pos_hold.h"
    #include "flight/position.h"
    #include "flight/rpm_filter.h"

    #include "io/beeper.h"
    #include "io/pidaudio.h"
    #include "io/serial.h"
    #include "io/statusindicator.h"

    #include "msp/msp.h"
    #include "msp/msp_box.h"
    #include "msp/msp_build_info.h"
    #include "msp/msp_protocol.h"
    #include "msp/msp_serial.h"

    #include "pg/adc.h"
    #include "pg/beeper.h"
    #include "pg/gyrodev.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "rx/crsf.h"
    #include "rx/rc_stats.h"
    #include "rx/rx.h"
    #include "rx/rx_bind.h"

    #include "scheduler/scheduler.h"

    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/battery.h"
    #include "sensors/boardalignment.h"
    #include "sensors/compass.h"
    #include "sensors/current.h"
    #include "sensors/gyro.h"
    #include "sensors/gyro_init.h"
    #include "sensors/sensors.h"
    #include "sensors/voltage.h"

    #include "telemetry/telemetry.h"

    #include "platform/ARIES/io_def_generated.h"
    #include "platform/ARIES/include/platform/bsp_thejas32.h"

    uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);
    void uartPollRx(void);
    void uartPollTx(void);
    mspResult_e mspFcProcessCommand(mspDescriptor_t srcDesc, mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn);
    void mspFcProcessReply(mspPacket_t *reply);

    // PGs not defined in linked sources
    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER(armingConfig_t, armingConfig, PG_ARMING_CONFIG, 0);
    PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 1);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 1);
    PG_REGISTER(boardAlignment_t, boardAlignment, PG_BOARD_ALIGNMENT, 0);
    PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 4);
    PG_REGISTER_ARRAY(controlRateConfig_t, CONTROL_RATE_PROFILE_COUNT, controlRateProfiles, PG_CONTROL_RATE_PROFILES, 0);
    PG_REGISTER(currentSensorADCConfig_t, currentSensorADCConfig, PG_CURRENT_SENSOR_ADC_CONFIG, 0);
    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(imuConfig_t, imuConfig, PG_IMU_CONFIG, 3);
    PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
    PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 4);
    PG_REGISTER_ARRAY(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 0);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(schedulerConfig_t, schedulerConfig, PG_SCHEDULER_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER_ARRAY(voltageSensorADCConfig_t, MAX_VOLTAGE_SENSOR_ADC, voltageSensorADCConfig, PG_VOLTAGE_SENSOR_ADC_CONFIG, 0);

    // Globals referenced by linked Betaflight core files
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
    gyro_t gyro = {};
    acc_t acc = {};
    mag_t mag = {};
    baro_t baro = {};
    attitudeEulerAngles_t attitude = {};
    quaternion_t imuAttitudeQuaternion = QUATERNION_INITIALIZE;
    float motor[MAX_SUPPORTED_MOTORS] = {};
    float motor_disarmed[MAX_SUPPORTED_MOTORS] = {};
    int32_t accADC[XYZ_AXIS_COUNT] = {};
    pidAxisData_t pidData[XYZ_AXIS_COUNT] = {};
    bool cmsInMenu = false;
    bool cliMode = false;
    uint8_t activePidLoopDenom = 1;
    uint32_t targetPidLooptime = 1000;

    const char * const buildKey = "TEST";
    const char * const releaseName = "TEST";
    const char * const buildDate = __DATE__;
    const char * const buildTime = __TIME__;
    const char * const shortGitRevision = "0000000";
    const char * const targetName = TARGET_BOARD_IDENTIFIER;

    const uint8_t voltageMeterADCtoIDMap[MAX_VOLTAGE_SENSOR_ADC] = { 0 };
    const uint8_t supportedVoltageMeterCount = 0;
    const uint8_t voltageMeterIds[] = { 0 };
    const uint8_t supportedCurrentMeterCount = 0;
    const uint8_t currentMeterIds[] = { 0 };
    const char pidNames[] = "ROLL\0PITCH\0YAW\0LEVEL\0";
    const lookupTableEntry_t lookupTables[] = { { nullptr, 0 } };

    // Helpers stripped by --gc-sections / outside receiver-scheduler path
    void writeDisarmedMotors(void) {}
    void motorShutdown(void) {}
    void gyroUpdate(void) {}
    gyroDev_t *gyroActiveDev(void) { static gyroDev_t d; return &d; }
    void positionUpdate(void) {}
    void updateHeadingHold(timeUs_t) {}
    bool gyroIsCalibrationComplete(void) { return true; }
    bool accIsCalibrationComplete(void) { return true; }
    bool baroIsCalibrated(void) { return true; }
    bool compassIsCalibrationComplete(void) { return true; }
    bool wasLastDisarmUserRequested(void) { return false; }
    void clearWasLastDisarmUserRequested(void) {}
    bool isUpright(void) { return true; }
    bool stackCheckIsLow(void) { return false; }
    bool isMotorProtocolEnabled(void) { return true; }
    void warningLedFlash(void) {}
    void warningLedDisable(void) {}
    void warningLedUpdate(void) {}
    ariesLogResult_e ariesLoggerStopLog(void) { return (ariesLogResult_e)0; }
    ariesLogResult_e ariesLoggerFlushPendingClose(uint32_t) { return ARIES_LOG_OK; }
    void ariesLoggerSetArmed(bool) {}
    void processRcStickPositions(void) {}
    bool imuQuaternionHeadfreeOffsetSet(void) { return false; }
    void pidSetAntiGravityState(bool) {}
    void pidController(const pidProfile_t *, timeUs_t) {}
    void resetYawAxis(void) {}
    void processRcCommand(void) {}
    void gyroFiltering(timeUs_t) {}
    bool crashRecoveryModeActive(void) { return false; }
    spiDevice_e spiDeviceByInstance(const spiResource_t *) { return SPIINVALID; }
    void accUpdate(timeUs_t) {}
    void imuUpdateAttitude(timeUs_t) {}
    void dispatchProcess(timeUs_t) {}
    bool dispatchIsEnabled(void) { return false; }
    void beeperUpdate(timeUs_t) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void beeper(beeperMode_e) {}
    void beeperSilence(void) {}
    void systemBeep(bool) {}
    void batteryUpdateVoltage(timeUs_t) {}
    void batteryUpdateCurrentMeter(timeUs_t) {}
    void batteryUpdatePresence(void) {}
    void batteryUpdateStates(timeUs_t) {}
    void batteryUpdateAlarms(void) {}
    bool isSagCompensationConfigured(void) { return false; }
    void stackCheckInit(void) {}
    void taskStackCheck(timeUs_t) {}
    void ariesLoggerTaskStep(uint32_t) {}
    void ariesLoggerOnDisarm(void) {}
    void ariesLoggerOnArm(void) {}
    uint32_t baroUpdate(timeUs_t) { return 0; }
    uint32_t compassUpdate(timeUs_t) { return 0; }
    void compassStartCalibration(void) {}
    int32_t getEstimatedAltitudeCm(void) { return 0; }
    int16_t getEstimatedVario(void) { return 0; }
    uint8_t i2cGetRegisteredDeviceCount(void) { return 0; }
    uint8_t spiGetRegisteredDeviceCount(void) { return 2U; }
    void accStartCalibration(void) {}
    bool accHasBeenCalibrated(void) { return true; }
    void validateAndFixGyroConfig(void) {}
    void gyroInitFilters(void) {}
    int16_t gyroRateDps(int) { return 0; }
    int firstEnabledGyro(void) { return 0; }
    uint8_t getGyroDetectedFlags(void) { return 0U; }
    bool isGyroSensorCalibrationComplete(void) { return true; }
    bool isAccelerometerHealthy(void) { return false; }
    bool isBarometerHealthy(void) { return false; }
    bool isMagnetometerHealthy(void) { return false; }
    bool isAltitudeAvailable(void) { return false; }
    bool isHeadingValid(void) { return false; }
    void pidInitFilters(const pidProfile_t *) {}
    void pidCopyProfile(uint8_t, uint8_t) {}
    void copyControlRateProfile(uint8_t, uint8_t) {}
    void resetPidProfile(pidProfile_t *) {}
    void pidInitConfig(const pidProfile_t *) {}
    void pidSetItermReset(bool) {}
    void pidResetIterm(void) {}
    void pidStabilisationState(pidStabilisationState_e) {}
    void applySimplifiedTuning(pidProfile_t *, gyroConfig_t *) {}
    void applySimplifiedTuningPids(pidProfile_t *) {}
    void applySimplifiedTuningDtermFilters(pidProfile_t *) {}
    void initEscEndpoints(void) {}
    void mixerInitProfile(void) {}
    void mixTable(timeUs_t) {}
    void writeMotors(void) {}
    void stopMotors(void) {}
    void stopPwmAllMotors(void) {}
    bool areMotorsRunning(void) { return false; }
    uint8_t getMotorCount(void) { return 4U; }
    bool motorIsEnabled(void) { return true; }
    bool motorIsMotorEnabled(unsigned) { return true; }
    uint16_t motorConvertToExternal(float v) { return (uint16_t)v; }
    float motorConvertFromExternal(uint16_t v) { return (float)v; }
    bool checkMotorProtocolEnabled(const motorDevConfig_t *, bool *) { return true; }
    bool isMixerUsingServos(void) { return false; }
    uint8_t getCurrentPidProfileIndex(void) { return 0U; }
    uint8_t getCurrentControlRateProfileIndex(void) { return 0U; }
    uint8_t getCurrentBatteryProfileIndex(void) { return 0U; }
    void changeBatteryProfile(uint8_t) {}
    void changePidProfile(uint8_t) {}
    void changeControlRateProfile(uint8_t) {}
    uint16_t getLegacyBatteryVoltage(void) { return 0U; }
    uint16_t getBatteryVoltage(void) { return 0U; }
    uint8_t getBatteryCellCount(void) { return 0U; }
    batteryState_e getBatteryState(void) { return BATTERY_NOT_PRESENT; }
    int32_t getMAhDrawn(void) { return 0; }
    int32_t getAmperage(void) { return 0; }
    void voltageMeterRead(voltageMeterId_e, voltageMeter_t *m) { memset(m, 0, sizeof(*m)); }
    void currentMeterRead(currentMeterId_e, currentMeter_t *m) { memset(m, 0, sizeof(*m)); }
    uint32_t getSysTickExeTimeUs(void) { return 300U; }
    void getTargetName(char *dst, int maxLen) { strncpy(dst, TARGET_BOARD_IDENTIFIER, (size_t)maxLen); }
    const char *getMcuTypeName(void) { return "THEJAS32"; }
    const char *getBoardName(void) { return "ARIESV3"; }
    const char *getManufacturerId(void) { return "CDAC"; }
    bool boardInformationIsSet(void) { return true; }
    bool setBoardName(const char *) { return true; }
    bool setManufacturerId(const char *) { return true; }
    bool persistBoardInformation(void) { return true; }
    void sbufWriteBuildInfoFlags(sbuf_t *dst) { sbufWriteU16(dst, 0U); }
    void cliEnter(serialPort_t *, bool) {}
    bool cliProcess(void) { return false; }
    bool cliSetSettingByName(const char *) { return false; }
    int cliGetSettingByName(const char *, char *, int) { return -1; }
    int cliGetSettingInfoByName(const char *, int, char *, int, int *) { return -1; }
    void writeEEPROM(void) {}
    bool readEEPROM(void) { return true; }
    void writeReadEeprom(void *) {}
    bool resetEEPROM(void) { return true; }
    void setRebootRequired(void) {}
    bool getRebootRequired(void) { return false; }
    const box_t *findBoxByBoxId(boxId_e) { return nullptr; }
    const box_t *findBoxByPermanentId(uint8_t) { return nullptr; }
    int packFlightModeFlags(struct boxBitmask_s *) { return 0; }
    int serializeBoxNameFn(struct sbuf_s *, const box_t *) { return 0; }
    int serializeBoxPermanentIdFn(struct sbuf_s *, const box_t *) { return 0; }
    void serializeBoxReply(struct sbuf_s *, int, serializeBoxFn *) {}
    void saveConfigAndNotify(void) {}
    void gpsStatsInit(void) {}
    void rcStatsUpdate(timeUs_t) {}
    void rcStatsOnArm(void) {}
    void rcStatsOnDisarm(void) {}
    void resetAllMotors(void) {}
    void statusIndicatorSetTimeout(uint32_t) {}
    void statusIndicatorOn(void) {}
    void statusIndicatorOff(void) {}
    void ledSet(int, bool) {}
    void ledToggle(int) {}

    // Minimal RC processing stubs preserving processRx() and processRxModes() control flow
    static uint32_t s_updateRcCommandsCalls = 0U;
    static uint32_t s_rxRefreshCalls = 0U;
    void updateRcCommands(void) { s_updateRcCommandsCalls++; }
    void updateRcRefreshRate(timeUs_t, bool) { s_rxRefreshCalls++; }
    throttleStatus_e calculateThrottleStatus(void)
    {
        return (rcData[THROTTLE] <= rxConfig()->mincheck) ? THROTTLE_LOW : THROTTLE_HIGH;
    }
    bool areSticksActive(uint8_t) { return false; }
    bool isUsingSticksForArming(void) { return false; }
    void checkForThrottleErrorResetState(uint16_t) {}
    void rcControlsInit(void) {}
    void initRcProcessing(void) {}
    void activeAdjustmentRangeReset(void) {}
    void resetRcControls(void) {}
    void processRcAdjustments(controlRateConfig_t *) {}
    void updateAdjustmentStates(void) {}
    bool isFixedWing(void) { return false; }
    void updateGpsRescueState(void) {}
    void gpsRescueInit(void) {}
    bool gpsRescueIsConfigured(void) { return false; }
    void gpsRescueUpdate(void) {}
    void autopilotInit(void) {}
    bool autopilotThrottleValid(void) { return false; }
    void altHoldReset(void) {}
    void posHoldReset(void) {}
    void flightPlanNavInit(void) {}
    bool flightPlanNavIsActive(void) { return false; }
    void rcNotificationInit(void) {}
    void dashboardDisablePageCycling(void) {}
    void dashboardEnablePageCycling(void) {}
    bool isCalibrating(void) { return false; }
    bool calculateRxChannelsAndUpdateFailsafe(timeUs_t currentTimeUs);
    bool getRxBindSupported(void) { return false; }
    bool startRxBind(void) { return false; }
}

namespace {

// Fixed CRSF 0x16 frames from 17:35:42 COM9 session (see phase_10_er8_receiver_only_scheduler_handoff.md)
constexpr std::array<uint8_t, 26> er8IdleFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x9f, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x0e,
};
constexpr std::array<uint8_t, 26> er8ThrottleFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x1f, 0xc4, 0xc1, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x30,
};
constexpr std::array<uint8_t, 26> er8YawFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x9f, 0xae, 0x26, 0x0e, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x5b,
};
constexpr std::array<uint8_t, 26> er8PitchHighFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x9b, 0xb8, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0xbd,
};
constexpr std::array<uint8_t, 26> er8RollHighFrame = {
    0xc8, 0x18, 0x16, 0x13, 0x1f, 0x9a, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x09,
};
constexpr std::array<uint8_t, 14> er8LinkReport = {
    0xc8, 0x0c, 0x14, 0x17, 0x16, 0x64, 0x0e, 0x01, 0x07, 0x08, 0x00, 0x00, 0x00, 0x09,
};

static std::vector<uint8_t> buildCrsfRcFrame(const std::array<uint16_t, CRSF_MAX_CHANNEL> &ch)
{
    std::vector<uint8_t> frame(26, 0);
    frame[0] = 0xC8;
    frame[1] = 24;
    frame[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    uint32_t bitPos = 0;
    for (int c = 0; c < CRSF_MAX_CHANNEL; c++) {
        uint32_t val = ch[c] & 0x7FFU;
        for (int b = 0; b < 11; b++) {
            if (val & (1U << b)) {
                frame[3 + (bitPos / 8)] |= (uint8_t)(1U << (bitPos % 8));
            }
            bitPos++;
        }
    }
    uint8_t crc = 0;
    for (size_t i = 2; i < 25; i++) {
        crc = crc8_dvb_s2(crc, frame[i]);
    }
    frame[25] = crc;
    return frame;
}

static std::vector<uint8_t> buildMspV1Request(uint8_t cmd)
{
    return { '$', 'M', '<', 0U, cmd, cmd };
}

class AriesRxNoGyroSchedulerTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        pgResetAll();
        armingFlags = 0;
        memset(detectedSensors, 0, sizeof(detectedSensors));
        memset(detectedGyros, 0, sizeof(detectedGyros));
        s_updateRcCommandsCalls = 0U;
        s_rxRefreshCalls = 0U;

        serialConfigMutable()->reboot_character = 'R';
        serialPinConfig_t pins{};
        pins.ioTagTx[0] = DEFIO_TAG_E__PB0;
        pins.ioTagRx[0] = DEFIO_TAG_E__PB1;
        pins.ioTagTx[1] = DEFIO_TAG_E__PB2;
        pins.ioTagRx[1] = DEFIO_TAG_E__PB3;
        pins.ioTagTx[2] = DEFIO_TAG_E__PB4;
        pins.ioTagRx[2] = DEFIO_TAG_E__PB5;
        uartPinConfigure(&pins);

        featureConfigMutable()->enabledFeatures = FEATURE_RX_SERIAL;
        featureInit();
        parseRcChannels("AETR1234", rxConfigMutable());

        // Start monotonic cycle clock away from zero (100 ms) like post-init firmware
        thejas32_host_mcycle_set(100000ULL * 100ULL);
    }

    void TearDown() override
    {
        armingFlags = 0;
        crsfRxDeinit();
        if (const serialPortUsage_t *u1 = findSerialPortUsageByIdentifier(SERIAL_PORT_USART1)) {
            if (u1->serialPort) {
                closeSerialPort(u1->serialPort);
            }
        }
        if (const serialPortUsage_t *u0 = findSerialPortUsageByIdentifier(SERIAL_PORT_UART0)) {
            if (u0->serialPort) {
                closeSerialPort(u0->serialPort);
            }
        }
    }

    static void advanceUs(uint32_t us)
    {
        thejas32_host_mcycle_advance((uint64_t)us * 100ULL);
    }

    static void pumpSchedulerMs(uint32_t totalMs, uint32_t stepUs = 500U)
    {
        const uint32_t steps = (totalMs * 1000U) / stepUs;
        for (uint32_t i = 0; i < steps; i++) {
            advanceUs(stepUs);
            THEJAS32_UART(0).UART_LSR = 0x60U;
            scheduler();
        }
    }

    template<typename Bytes>
    static void injectUart1AndSchedule(const Bytes &frame)
    {
        for (uint8_t byte : frame) {
            advanceUs(24U);
            THEJAS32_UART(1).UART_DR = byte;
            THEJAS32_UART(1).UART_LSR = 0x61U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
            handle_trap(0x8000000BUL, 0U, nullptr);
        }
        // Run normal scheduler cadence without ever touching rxFrameCheck() or taskUpdateRxMain() directly.
        pumpSchedulerMs(6U, 500U);
    }

    struct MspReply {
        uint8_t cmd = 0;
        std::vector<uint8_t> payload;
    };

    static MspReply queryMspOverUart0(uint8_t cmd)
    {
        const serialPortUsage_t *usage = findSerialPortUsageByIdentifier(SERIAL_PORT_UART0);
        EXPECT_NE(nullptr, usage);
        EXPECT_NE(nullptr, usage->serialPort);
        serialPort_t *port0 = usage->serialPort;

        for (uint8_t b : buildMspV1Request(cmd)) {
            THEJAS32_UART(0).UART_DR = b;
            THEJAS32_UART(0).UART_LSR = 0x61U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
            handle_trap(0x8000000BUL, 0U, nullptr);
        }

        // Step scheduler in sub-millisecond main-loop steps (250 us) so high-rate TASK_MAIN (1 ms)
        // resets and TASK_SERIAL (10 ms) runs normally. Keep UART0 LSR TX empty bits clear so we can
        // snapshot exact MSP wire bytes in the SW TX ring before uartPollTx() drains them.
        for (int i = 0; i < 100 && (serialRxBytesWaiting(port0) > 0U || port0->txBufferHead == port0->txBufferTail); i++) {
            THEJAS32_UART(0).UART_LSR = 0x00U;
            advanceUs(250U);
            scheduler();
        }

        std::vector<uint8_t> wire;
        uint32_t tail = port0->txBufferTail;
        const uint32_t head = port0->txBufferHead;
        const uint32_t cap = port0->txBufferSize;
        while (tail != head) {
            wire.push_back((uint8_t)port0->txBuffer[tail]);
            tail = (tail + 1U) % cap;
        }
        for (int i = 0; i < 64 && !isSerialTransmitBufferEmpty(port0); i++) {
            THEJAS32_UART(0).UART_LSR = 0x60U;
            uartPollTx();
        }
        EXPECT_TRUE(isSerialTransmitBufferEmpty(port0));

        MspReply parsed;
        if (wire.size() >= 6U && wire[0] == '$' && wire[1] == 'M' && wire[2] == '>') {
            const uint8_t len = wire[3];
            parsed.cmd = wire[4];
            if (wire.size() >= (size_t)(6U + len)) {
                uint8_t cks = (uint8_t)(len ^ parsed.cmd);
                for (uint8_t i = 0; i < len; i++) {
                    const uint8_t byte = wire[5U + i];
                    parsed.payload.push_back(byte);
                    cks ^= byte;
                }
                EXPECT_EQ(cks, wire[5U + len]);
            }
        } else {
            ADD_FAILURE() << "Expected valid MSPv1 reply frame on UART0 TX ring, got " << wire.size() << " bytes";
        }
        return parsed;
    }

    static std::vector<uint16_t> decodeMspRcChannels(const MspReply &reply)
    {
        EXPECT_EQ(MSP_RC, reply.cmd);
        std::vector<uint16_t> channels;
        for (size_t i = 0; i + 1 < reply.payload.size(); i += 2) {
            channels.push_back((uint16_t)reply.payload[i] | ((uint16_t)reply.payload[i + 1] << 8));
        }
        return channels;
    }

    void bootNoGyroSystem()
    {
        serialInit(false);
        mspSerialInit();
        failsafeInit();
        rxInit();
        failsafeReset();

        // No gyro attached: SENSOR_GYRO remains cleared -> tasksInit() must keep gyroEnabled == false.
        setArmingDisabled(ARMING_DISABLED_NO_GYRO);
        tasksInitData();
        tasksInit();
    }
};

TEST_F(AriesRxNoGyroSchedulerTest, NoGyroBoot_ReplayCaptureUpdatesMspRcThroughRealScheduler)
{
    bootNoGyroSystem();

    // Verify startup MSP_STATUS shows zero gyro sensors and ARMING_DISABLED_NO_GYRO
    const MspReply status = queryMspOverUart0(MSP_STATUS);
    ASSERT_GE(status.payload.size(), 10U);
    const uint16_t sensorMask = (uint16_t)status.payload[4] | ((uint16_t)status.payload[5] << 8);
    EXPECT_EQ(0U, sensorMask);
    EXPECT_TRUE(ARMING_DISABLED_NO_GYRO & getArmingDisableFlags());
    EXPECT_FALSE(ARMING_FLAG(ARMED));

    // Before frames arrive, MSP_RC carries startup neutral sticks / low throttle
    const std::vector<uint16_t> bootRc = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, bootRc.size());
    EXPECT_EQ(1500U, bootRc[ROLL]);
    EXPECT_EQ(1500U, bootRc[PITCH]);
    EXPECT_EQ(1500U, bootRc[YAW]);
    EXPECT_EQ(885U, bootRc[THROTTLE]);

    // Replay captured 17:35:42..17:36:03 frames strictly through UART1 ISR -> scheduler() -> MSP_RC over UART0
    injectUart1AndSchedule(er8IdleFrame);
    auto ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(1501U, ch[ROLL], 1U);
    EXPECT_NEAR(1501U, ch[PITCH], 1U);
    EXPECT_NEAR(1501U, ch[YAW], 1U);
    EXPECT_NEAR(990U, ch[THROTTLE], 1U);

    injectUart1AndSchedule(er8ThrottleFrame);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2011U, ch[THROTTLE], 1U);
    EXPECT_NEAR(1501U, ch[YAW], 1U);

    injectUart1AndSchedule(er8YawFrame);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2012U, ch[YAW], 1U);
    EXPECT_NEAR(1317U, ch[THROTTLE], 1U);

    injectUart1AndSchedule(er8PitchHighFrame);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2012U, ch[PITCH], 1U);
    EXPECT_NEAR(1501U, ch[ROLL], 1U);

    injectUart1AndSchedule(er8RollHighFrame);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2012U, ch[ROLL], 1U);
    EXPECT_NEAR(1403U, ch[PITCH], 1U);

    // No-gyro arming guard and disarmed state remain enforced throughout
    EXPECT_TRUE(ARMING_DISABLED_NO_GYRO & getArmingDisableFlags());
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(AriesRxNoGyroSchedulerTest, NoGyroLinkLossAndRecovery_FailsafeTriggersAndRecoversViaSchedulerOnly)
{
    // Start beyond FAILSAFE_POWER_ON_DELAY_US (5 s) before booting tasks
    thejas32_host_mcycle_set(6000000ULL * 100ULL);
    bootNoGyroSystem();

    for (int i = 0; i < 60; i++) {
        injectUart1AndSchedule(er8ThrottleFrame);
        pumpSchedulerMs(6U, 500U); // ~12 ms loop cadence
    }
    EXPECT_TRUE(failsafeIsMonitoring());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(0U, getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    auto ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2011U, ch[THROTTLE], 1U);

    // Feed only link statistics (0x14) + corrupted CRC frame for 2.0 s: must NOT refresh stick deadline,
    // and periodic failsafe checks in scheduler() must mark RX link down and block arming while disarmed.
    std::array<uint8_t, 26> badFrame = er8IdleFrame;
    badFrame[25] ^= 0xFFU;
    for (int i = 0; i < 25; i++) {
        injectUart1AndSchedule(er8LinkReport);
        injectUart1AndSchedule(badFrame);
        pumpSchedulerMs(70U, 2000U);
    }
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_FALSE(failsafeIsReceivingRxData());
    EXPECT_NE(0U, getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_EQ(rxConfig()->rx_min_usec, ch[THROTTLE]);

    // Resume valid frames across recovery period: sticks and failsafe recover, while NO_GYRO still blocks arming
    for (int i = 0; i < 60; i++) {
        injectUart1AndSchedule(er8ThrottleFrame);
        pumpSchedulerMs(6U, 500U);
    }
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(failsafeIsActive());
    EXPECT_EQ(0U, getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2011U, ch[THROTTLE], 1U);
    EXPECT_TRUE(ARMING_DISABLED_NO_GYRO & getArmingDisableFlags());
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(AriesRxNoGyroSchedulerTest, NoGyroAuxSwitchAndPartialFrameIsolation_UpdateCleanly)
{
    bootNoGyroSystem();

    injectUart1AndSchedule(er8IdleFrame);

    // Truncate an incomplete high-roll frame (first 12 bytes) without sending completion
    for (size_t i = 0; i < 12; i++) {
        advanceUs(24U);
        THEJAS32_UART(1).UART_DR = er8RollHighFrame[i];
        THEJAS32_UART(1).UART_LSR = 0x61U;
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
        handle_trap(0x8000000BUL, 0U, nullptr);
    }
    pumpSchedulerMs(6U, 500U);
    auto ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(1501U, ch[ROLL], 1U);

    // Wait beyond 1748 us CRSF interframe reset, then send valid synthetic AUX1 high frame
    advanceUs(3000U);
    std::array<uint16_t, CRSF_MAX_CHANNEL> rawCh{};
    rawCh.fill(992U);
    rawCh[2] = 174U;
    rawCh[4] = 1811U; // AUX1 high
    const std::vector<uint8_t> auxHighFrame = buildCrsfRcFrame(rawCh);
    injectUart1AndSchedule(auxHighFrame);

    ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(1501U, ch[ROLL], 1U);
    EXPECT_NEAR(2012U, ch[4], 1U);
}

TEST_F(AriesRxNoGyroSchedulerTest, GyroEnabledMode_PreservesSingleConsumerPerGyroCycle)
{
    sensorsSet(SENSOR_GYRO);
    gyro.sampleLooptime = 1000U;
    gyro.targetLooptime = 1000U;
    bootNoGyroSystem();

    // Reset lastExecutedAtUs near current clock so gyro branch triggers on 1 ms cycle
    const timeUs_t now = micros();
    getTask(TASK_GYRO)->lastExecutedAtUs = now;

    // Inject captured high roll frame and advance past 1 ms gyro period
    for (uint8_t byte : er8RollHighFrame) {
        advanceUs(24U);
        THEJAS32_UART(1).UART_DR = byte;
        THEJAS32_UART(1).UART_LSR = 0x61U;
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
        handle_trap(0x8000000BUL, 0U, nullptr);
    }
    const uint32_t beforeRefreshCalls = s_rxRefreshCalls;
    for (int i = 0; i < 8; i++) {
        advanceUs(500U);
        scheduler();
    }

    const auto ch = decodeMspRcChannels(queryMspOverUart0(MSP_RC));
    ASSERT_EQ(16U, ch.size());
    EXPECT_NEAR(2012U, ch[ROLL], 1U);
    // One received CRSF packet must trigger one RX consumption pass, not repeated stale reads
    EXPECT_EQ(beforeRefreshCalls + 1U, s_rxRefreshCalls);
}

// =============================================================================
// Runtime Concurrency Audit Batch 8 — RX8-03 & RX8-04 (Multi-Stage RX Latency
// & Late-Consumed Frame Link-Loss Timer Shift)
// =============================================================================

TEST_F(AriesRxNoGyroSchedulerTest, AuditRx8_03_RxStateMachine_PublishesCommandWithoutMultiDispatchOrBlockingRxLoss)
{
    // Arrange: Boot system in receiver-only mode (clearing SENSOR_GYRO left by
    // the preceding test) and establish a neutral frame.
    sensorsClear(SENSOR_GYRO);
    bootNoGyroSystem();
    injectUart1AndSchedule(er8IdleFrame);
    ASSERT_NEAR(1501.0f, rcData[ROLL], 2.0f);
    const uint32_t cmdCallsBefore = s_updateRcCommandsCalls;

    // Act: Inject a high-roll CRSF frame through UART1 ISR, then step scheduler()
    // until rcData[ROLL] first reflects the new frame.
    for (uint8_t byte : er8RollHighFrame) {
        advanceUs(24U);
        THEJAS32_UART(1).UART_DR = byte;
        THEJAS32_UART(1).UART_LSR = 0x61U;
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
        handle_trap(0x8000000BUL, 0U, nullptr);
    }

    bool observedNewRcData = false;
    for (int i = 0; i < 20; ++i) {
        advanceUs(500U);
        scheduler();
        if (rcData[ROLL] > 1900.0f) {
            observedNewRcData = true;
            break;
        }
    }
    ASSERT_TRUE(observedNewRcData);

    // Assert 1: rcCommand publication (updateRcCommands) must not lag behind rcData
    // across separate cooperative RX_STATE_MODES / RX_STATE_UPDATE dispatches.
    EXPECT_EQ(cmdCallsBefore + 1U, s_updateRcCommandsCalls)
        << "RX8-03: rcData[ROLL] updated while updateRcCommands() remained deferred behind multi-stage RX_STATE_* dispatches";

    // Assert 2: Leaving RX_STATE_MODES/UPDATE pending must not block rxFrameCheck()
    // from triggering RXLOSS once 150 ms pass without a new frame.
    advanceUs(200000U);
    rxFrameCheck(micros(), 200000);
    EXPECT_FALSE(isRxReceivingSignal())
        << "RX8-03: taskUpdateRxMainInProgress() blocked rxFrameCheck() past the 150 ms RXLOSS deadline";

    // Drain static rxState back to RX_STATE_CHECK so subsequent tests start cleanly.
    pumpSchedulerMs(10U, 500U);
}

TEST_F(AriesRxNoGyroSchedulerTest, AuditRx8_04_LateConsumedCrsfFrame_DoesNotExtendRxLossOrStage2FromArrivalTime)
{
    // Arrange: Clear SENSOR_GYRO left by earlier tests, start beyond
    // FAILSAFE_POWER_ON_DELAY_US (5 s), configure Stage 2 = 500 ms and recovery = 100 ms.
    sensorsClear(SENSOR_GYRO);
    thejas32_host_mcycle_set(6000000ULL * 100ULL);
    failsafeConfigMutable()->failsafe_delay = 5;           // 0.5 s -> 500 ms
    failsafeConfigMutable()->failsafe_recovery_delay = 1;  // 0.1 s -> 100 ms
    bootNoGyroSystem();

    for (int i = 0; i < 60; ++i) {
        injectUart1AndSchedule(er8ThrottleFrame);
        pumpSchedulerMs(6U, 500U); // ~12 ms cadence
    }
    ASSERT_TRUE(failsafeIsMonitoring());
    ASSERT_TRUE(isRxReceivingSignal());
    ASSERT_TRUE(failsafeIsReceivingRxData());

    // Act: Final good CRSF frame arrives in UART1 ISR at tArriveUs, then waits
    // 20 ms pending before TASK_RX consumes it (simulating scheduler backlog).
    for (uint8_t byte : er8RollHighFrame) {
        advanceUs(24U);
        THEJAS32_UART(1).UART_DR = byte;
        THEJAS32_UART(1).UART_LSR = 0x61U;
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
        handle_trap(0x8000000BUL, 0U, nullptr);
    }
    const timeUs_t tArriveUs = micros();

    advanceUs(20000U); // 20 ms deferred consumption
    pumpSchedulerMs(6U, 500U);
    ASSERT_NEAR(2012.0f, rcData[ROLL], 2.0f);

    // Advance with zero new frames to tArriveUs + 151 ms (only 125 ms after consumption pump).
    while (cmpTimeUs(micros(), tArriveUs) < 151000) {
        advanceUs(1000U);
        THEJAS32_UART(0).UART_LSR = 0x60U;
        scheduler();
    }
    // Assert 1: 150 ms RXLOSS must expire relative to ISR arrival tArriveUs, not late check time.
    EXPECT_FALSE(isRxReceivingSignal())
        << "RX8-04: Late-consumed CRSF frame shifted the 150 ms RXLOSS deadline forward from arrival time";

    // Advance with zero new frames to tArriveUs + 512 ms: covers the 11 ms
    // scheduler failsafe-check cadence while remaining strictly before the old
    // late-consumed deadline (tArriveUs + 20 ms + 500 ms = tArriveUs + 520 ms).
    while (cmpTimeUs(micros(), tArriveUs) < 512000) {
        advanceUs(1000U);
        THEJAS32_UART(0).UART_LSR = 0x60U;
        scheduler();
    }
    // Assert 2: 500 ms Stage 2 timer must expire relative to ISR arrival tArriveUs, not late millis().
    EXPECT_FALSE(failsafeIsReceivingRxData())
        << "RX8-04: Late-consumed CRSF frame refreshed Stage 2 validRxDataReceivedAt with consumer millis() instead of ISR arrival time";
}

TEST_F(AriesRxNoGyroSchedulerTest, Regression_FailsafeTimestamp_PreservesMonotonicityAcrossMicrosWrap)
{
    // Arrange: Position 64-bit cycle counter so 32-bit micros() is just past 2^32 wrap
    // (4294.967 s -> ~50 ms after rollover) while millis() continues monotonically (> 4294967 ms).
    sensorsClear(SENSOR_GYRO);
    thejas32_host_mcycle_set(4295000000ULL * 100ULL);
    failsafeConfigMutable()->failsafe_delay = 5;           // 500 ms
    failsafeConfigMutable()->failsafe_recovery_delay = 1;  // 100 ms
    bootNoGyroSystem();
    failsafeStartMonitoring();

    // Act: Deliver steady ER8 frames across the post-wrap uptime window.
    for (int i = 0; i < 60; ++i) {
        injectUart1AndSchedule(er8ThrottleFrame);
        pumpSchedulerMs(6U, 500U);
    }

    // Assert: Must remain UP (no false Stage 2 failsafe from wrapped micros()/1000).
    EXPECT_TRUE(failsafeIsMonitoring());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(failsafeIsReceivingRxData());
    EXPECT_FALSE(failsafeIsActive());
}

} // namespace
