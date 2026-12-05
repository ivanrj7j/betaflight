/*
 * Test Suite: Phase 4 — Single PG Profiles, EEPROM_SIZE 4096, RC Adjustments Exclusion,
 *             and Dedicated Quad-X Mixer Rewrite.
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz)
 *
 * Citations & Evaluations:
 *   - knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md (Phase 4)
 *   - knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md (Tier 2 .pg_registry)
 *   - knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md
 *   - src/platform/ARIES/target/ARIESV3/target.h
 *   - src/platform/ARIES/target/ARIESV3/config.h
 *   - src/platform/ARIES/target/ARIESV3/target.mk
 *   - src/main/flight/mixer.c
 *   - src/main/flight/mixer_init.c
 *   - src/main/config/config_eeprom.c
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <string>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/crc.h"
#include "common/filter.h"
#include "common/maths.h"

#include "config/config.h"
#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "config/feature.h"

#include "drivers/io.h"
#include "drivers/motor.h"
#include "drivers/pwm_output.h"
#include "drivers/timer.h"
#include "drivers/time.h"

#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/mixer_init.h"
#include "flight/pid.h"

#include "io/beeper.h"
#include "io/gps.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/motor.h"
#include "pg/pilot.h"
#include "pg/rx.h"

#include "rx/rx.h"

#include "sensors/battery.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

#include "aries_host_mmio.h"

// Test PGs not already defined by mixer_init.c / feature.c / rc_modes.c / controlrate_profile.c
PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 2);
PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 2);
PG_REGISTER_ARRAY(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 12);
PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 1);
PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);
PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);

// Globals & stubs required by linked C units (mixer.c, mixer_init.c, config_eeprom.c, rc_modes.c, pwm_output.c)
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
float rcCommand[4] = { 0.0f, 0.0f, 0.0f, 1000.0f };
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT] = { 1500.0f, 1500.0f, 1500.0f, 1000.0f };
pidAxisData_t pidData[XYZ_AXIS_COUNT];
gyro_t gyro;
gpsSolutionData_t gpsSol;

pidProfile_t *currentPidProfile = nullptr;

static bool s_failsafeActive = false;
static bool s_eepromWriteInProgress = false;
static uint32_t s_motorWriteCallCount = 0U;
static uint32_t s_motorUpdateCompleteCount = 0U;
static float s_lastMotorWritten[MAX_SUPPORTED_MOTORS];

bool isEepromWriteInProgress(void) { return s_eepromWriteInProgress; }
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
bool isLaunchControlActive(void) { return false; }
bool isCrashFlipModeActive(void) { return false; }
bool isMotorsReversed(void) { return false; }
bool gyroYawSpinDetected(void) { return false; }
bool failsafeIsActive(void) { return s_failsafeActive; }
bool autopilotThrottleValid(void) { return false; }
float getAutopilotThrottle(void) { return 0.0f; }
bool autopilotWingMotorStopRequested(void) { return false; }
float getCosTiltAngle(void) { return 1.0f; }
float getRcDeflection(int axis) { return (rcData[axis] - 1500.0f) / 500.0f; }
float getRcDeflectionAbs(int axis) { return fabsf(getRcDeflection(axis)); }
float getMaxRcDeflectionAbs(void) { return 0.0f; }
uint16_t getBatterySagCellVoltage(void) { return 0U; }
uint16_t getBatteryVoltage(void) { return 1680U; }
void initRcProcessing(void) {}
void pidResetIterm(void) {}
void pidUpdateAntiGravityThrottleFilter(float) {}
void pidUpdateTpaFactor(float) {}
float pidApplyThrustLinearization(float motorOutput) { return motorOutput; }
float pidCompensateThrustLinearization(float throttle) { return throttle; }
float mixerTricopterMotorCorrection(int) { return 0.0f; }
void dynLpfGyroUpdate(float) {}
void dynLpfDTermUpdate(float) {}
float pidGetDT(void) { return 0.001f; }
float pidGetPidFrequency(void) { return 1000.0f; }
bool useRcControlsConfig(void) { return true; }
bool isUsingSticksForArming(void) { return false; }
void rcModeActivationHandler(void) {}

static float mockConvertExternalToMotor(uint16_t externalValue) { return (float)externalValue; }
static uint16_t mockConvertMotorToExternal(float motorValue) { return (uint16_t)lrintf(motorValue); }
static void mockMotorWrite(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        s_lastMotorWritten[index] = value;
    }
    s_motorWriteCallCount++;
}
static void mockMotorWriteInt(uint8_t index, uint16_t value) { mockMotorWrite(index, (float)value); }
static void mockMotorUpdateComplete(void) { s_motorUpdateCompleteCount++; }
static bool mockMotorEnable(void) { return true; }
static void mockMotorDisable(void) {}
static void mockMotorUpdateInit(void) {}
static bool mockMotorIsEnabled(unsigned index) { return index < getMotorCount(); }

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorDevConfig, uint16_t idlePulse)
{
    (void)motorDevConfig;
    (void)idlePulse;
    static const motorVTable_t vtable = {
        .postInit = nullptr,
        .convertExternalToMotor = mockConvertExternalToMotor,
        .convertMotorToExternal = mockConvertMotorToExternal,
        .enable = mockMotorEnable,
        .disable = mockMotorDisable,
        .isMotorEnabled = mockMotorIsEnabled,
        .telemetryWait = nullptr,
        .decodeTelemetry = nullptr,
        .updateInit = mockMotorUpdateInit,
        .write = mockMotorWrite,
        .writeInt = mockMotorWriteInt,
        .updateComplete = mockMotorUpdateComplete,
        .shutdown = nullptr,
        .isMotorIdle = nullptr,
        .getMotorIO = nullptr,
        .releaseMotorIO = nullptr,
        .reinstateMotorIO = nullptr,
        .requestTelemetry = nullptr,
    };
    device->vTable = &vtable;
    return true;
}

void schedulerIgnoreTaskExecTime(void) {}
bool isBeeperOn(void) { return false; }
}

namespace {

bool p4_read_repo_text(const char *relPath, std::string *out)
{
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    for (size_t i = 0U; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
        char path[512];
        snprintf(path, sizeof(path), "%s%s", prefixes[i], relPath);
        FILE *f = fopen(path, "rb");
        if (f) {
            if (fseek(f, 0, SEEK_END) == 0) {
                long sz = ftell(f);
                rewind(f);
                if (sz > 0) {
                    out->assign((size_t)sz, '\0');
                    const size_t n = fread(&(*out)[0], 1, (size_t)sz, f);
                    out->resize(n);
                    fclose(f);
                    return n > 0U;
                }
            }
            fclose(f);
        }
    }
    return false;
}

// Standalone clean-room reference implementation of Betaflight MIXER_QUADX (MIXER_LEGACY, non-3D)
void referenceQuadXMixTable(
    float throttleCmd,
    float pidRoll, float pidPitch, float pidYaw,
    uint16_t pidSumLimit, uint16_t pidSumLimitYaw,
    bool yawMotorsReversed,
    uint8_t throttleLimitType, uint8_t throttleLimitPercent,
    bool airmodeEnabled, bool armed, bool motorStopFeature,
    bool failsafeActive, float rawThrottleData, uint16_t mincheck,
    float motorOutputLow, float motorOutputHigh, float disarmMotorOutput,
    const float motorDisarmed[4],
    float outMotors[4])
{
    static const float quadSign[4][3] = {
        { -1.0f,  1.0f, -1.0f }, // M0: REAR_R
        { -1.0f, -1.0f,  1.0f }, // M1: FRONT_R
        {  1.0f,  1.0f,  1.0f }, // M2: REAR_L
        {  1.0f, -1.0f, -1.0f }, // M3: FRONT_L
    };

    float throttle = constrainf(throttleCmd, 0.0f, 1.0f);
    const float motorRangeMin = motorOutputLow;
    const float motorRangeMax = motorOutputHigh;
    const float motorOutputMin = motorRangeMin;
    const float motorOutputRange = motorRangeMax - motorRangeMin;

    const float scaledRoll  = constrainf(pidRoll,  -(float)pidSumLimit,    (float)pidSumLimit)    / PID_MIXER_SCALING;
    const float scaledPitch = constrainf(pidPitch, -(float)pidSumLimit,    (float)pidSumLimit)    / PID_MIXER_SCALING;
    float scaledYaw         = constrainf(pidYaw,   -(float)pidSumLimitYaw, (float)pidSumLimitYaw) / PID_MIXER_SCALING;
    if (!yawMotorsReversed) {
        scaledYaw = -scaledYaw;
    }

    if (throttleLimitType != THROTTLE_LIMIT_TYPE_OFF && throttleLimitPercent < 100U) {
        const float factor = (float)throttleLimitPercent / 100.0f;
        if (throttleLimitType == THROTTLE_LIMIT_TYPE_SCALE) {
            throttle *= factor;
        } else if (throttleLimitType == THROTTLE_LIMIT_TYPE_CLIP) {
            throttle = MIN(throttle, factor);
        }
    }

    float motorMix[4];
    float motorMixMin = 0.0f;
    float motorMixMax = 0.0f;
    for (int i = 0; i < 4; i++) {
        const float mix =
            scaledRoll  * quadSign[i][0] +
            scaledPitch * quadSign[i][1] +
            scaledYaw   * quadSign[i][2];
        if (mix > motorMixMax) {
            motorMixMax = mix;
        } else if (mix < motorMixMin) {
            motorMixMin = mix;
        }
        motorMix[i] = mix;
    }
    const float motorMixRange = motorMixMax - motorMixMin;

    float airmodeTransition = 1.0f;
    if (!airmodeEnabled && throttle < 0.5f) {
        airmodeTransition = scaleRangef(constrainf(throttle, 0.0f, 0.5f), 0.0f, 0.5f, 0.5f, 1.0f);
    }
    const float norm = (motorMixRange > 1.0f) ? (airmodeTransition / motorMixRange) : airmodeTransition;
    for (int i = 0; i < 4; i++) {
        motorMix[i] *= norm;
    }
    throttle = constrainf(throttle, -(motorMixMin * norm), 1.0f - (motorMixMax * norm));

    if (motorStopFeature && armed && !airmodeEnabled && (rawThrottleData < (float)mincheck)) {
        for (int i = 0; i < 4; i++) {
            outMotors[i] = disarmMotorOutput;
        }
        return;
    }

    for (int i = 0; i < 4; i++) {
        float out = motorOutputMin + motorOutputRange * (motorMix[i] + throttle);
        if (failsafeActive) {
            out = constrainf(out, disarmMotorOutput, motorRangeMax);
        } else {
            out = constrainf(out, motorRangeMin, motorRangeMax);
        }
        outMotors[i] = out;
    }
    if (!armed) {
        for (int i = 0; i < 4; i++) {
            outMotors[i] = motorDisarmed[i];
        }
    }
}

class AriesPhase4OptTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        pgResetAll();
        memset(&featureConfigMutable()->enabledFeatures, 0, sizeof(uint32_t));
        memset(debug, 0, sizeof(debug));
        memset(pidData, 0, sizeof(pidData));
        memset(&gyro, 0, sizeof(gyro));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(s_lastMotorWritten, 0, sizeof(s_lastMotorWritten));
        s_failsafeActive = false;
        s_eepromWriteInProgress = false;
        s_motorWriteCallCount = 0U;
        s_motorUpdateCompleteCount = 0U;
        armingFlags = 0U;
        flightModeFlags = 0U;
        stateFlags = 0U;

        for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
            motorConfigMutable()->dev.ioTags[i] = IO_TAG_NONE;
        }
        motorConfigMutable()->dev.ioTags[0] = DEFIO_TAG_E__PA1;
        motorConfigMutable()->dev.ioTags[1] = DEFIO_TAG_E__PA2;
        motorConfigMutable()->dev.ioTags[2] = DEFIO_TAG_E__PA3;
        motorConfigMutable()->dev.ioTags[3] = DEFIO_TAG_E__PA4;

        rxConfigMutable()->mincheck = 1050U;
        rxConfigMutable()->maxcheck = 1900U;
        rxConfigMutable()->midrc = 1500U;
        rxConfigMutable()->rx_min_usec = 885U;
        rxConfigMutable()->rx_max_usec = 2115U;

        motorConfigMutable()->dev.motorProtocol = MOTOR_PROTOCOL_PWM;
        motorConfigMutable()->dev.motorPwmRate = 400U;
        motorConfigMutable()->mincommand = 1000U;
        motorConfigMutable()->maxthrottle = 2000U;
        motorConfigMutable()->motorIdle = 55U; // 5.5% -> 1005.5 outputLow
        motorConfigMutable()->motorPoleCount = 14U;

        currentPidProfile = pidProfilesMutable(0);
        currentPidProfile->pidSumLimit = PIDSUM_LIMIT;
        currentPidProfile->pidSumLimitYaw = PIDSUM_LIMIT_YAW;
        currentPidProfile->motor_output_limit = 100U;
        currentPidProfile->ez_landing_threshold = 25U;
        currentPidProfile->ez_landing_limit = 15U;
        currentPidProfile->ez_landing_speed = 50U;

        currentControlRateProfile = controlRateProfilesMutable(0);
        currentControlRateProfile->throttle_limit_type = THROTTLE_LIMIT_TYPE_OFF;
        currentControlRateProfile->throttle_limit_percent = 100U;

        mixerConfigMutable()->mixerMode = MIXER_QUADX;
        mixerConfigMutable()->mixer_type = MIXER_LEGACY;
        mixerConfigMutable()->yaw_motors_reversed = false;
        mixerInit(MIXER_QUADX);
        motorDevInit(getMotorCount());
        motorPostInit();
        motorEnable();
    }
};

static void setAirmodeState(bool enabled)
{
    memset(modeActivationConditionsMutable(0), 0, sizeof(modeActivationCondition_t) * MAX_MODE_ACTIVATION_CONDITION_COUNT);
    if (enabled) {
        modeActivationConditionsMutable(0)->modeId = BOXAIRMODE;
        modeActivationConditionsMutable(0)->auxChannelIndex = 2U;
        modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
        modeActivationConditionsMutable(0)->range.endStep   = CHANNEL_VALUE_TO_STEP(2100);
        rcData[AUX3] = 1900.0f;
    } else {
        rcData[AUX3] = 1000.0f;
    }
    analyzeModeActivationConditions();
    updateActivatedModes();
}

// =============================================================================
// TEST 01: Single Profile Counts, Reduced Aux Modes, QuadX Only & EEPROM_SIZE 4096
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_01_TargetAndHeaders_EnforceSingleProfilesAux10QuadOnlyAndEeprom4096)
{
    // Assert compile-time Phase 4 sizing overrides
    EXPECT_EQ(PID_PROFILE_COUNT, 1);
    EXPECT_EQ(CONTROL_RATE_PROFILE_COUNT, 1);
    EXPECT_EQ(BATTERY_PROFILE_COUNT, 1);
    EXPECT_EQ(MAX_MODE_ACTIVATION_CONDITION_COUNT, 10);
    EXPECT_EQ(MAX_SUPPORTED_MOTORS, 4);
    EXPECT_EQ(EEPROM_SIZE, 4096);

#ifdef USE_RC_ADJUSTMENTS
    ADD_FAILURE() << "USE_RC_ADJUSTMENTS must be #undef'd in ARIESV3 target.h in Phase 4";
#endif
#ifndef USE_QUAD_MIXER_ONLY
    ADD_FAILURE() << "USE_QUAD_MIXER_ONLY must be defined in ARIESV3 target.h in Phase 4";
#endif

    // Assert source-level #ifndef override guards in common_pre.h & rc_modes.h so non-ARIES targets stay untouched
    std::string commonPreSrc, rcModesSrc, configHSrc;
    ASSERT_TRUE(p4_read_repo_text("src/main/target/common_pre.h", &commonPreSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/fc/rc_modes.h", &rcModesSrc));
    ASSERT_TRUE(p4_read_repo_text("src/platform/ARIES/target/ARIESV3/config.h", &configHSrc));

    EXPECT_NE(commonPreSrc.find("#ifndef PID_PROFILE_COUNT"), std::string::npos);
    EXPECT_NE(commonPreSrc.find("#ifndef BATTERY_PROFILE_COUNT"), std::string::npos);
    EXPECT_NE(commonPreSrc.find("#define USE_RC_ADJUSTMENTS"), std::string::npos);
    EXPECT_NE(rcModesSrc.find("#ifndef MAX_MODE_ACTIVATION_CONDITION_COUNT"), std::string::npos);
    EXPECT_NE(configHSrc.find("EEPROM_SIZE < 4096"), std::string::npos);
    EXPECT_EQ(configHSrc.find("EEPROM_SIZE < 8192"), std::string::npos);

    // Real-world silicon consequence:
    // Replicating 4 PID/rate + 3 battery profiles + 20 modes + 30 adjustmentRanges wastes ~4.5 KB SRAM;
    // failing to verify EEPROM_SIZE < 4096 in config.h breaks compilation once PG storage shrinks to 4 KB.
}

// =============================================================================
// TEST 02: RC Adjustments Excluded in target.mk & Guarded Across Core/Config/CLI/MSP
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_02_RcAdjustmentsExcluded_TargetMkCallSitesGuardedAndAuxModesWork)
{
    // Arrange & Assert source guards across target.mk and all 4 caller translation units
    std::string targetMkSrc, coreSrc, configSrc, cliSrc, mspSrc;
    ASSERT_TRUE(p4_read_repo_text("src/platform/ARIES/target/ARIESV3/target.mk", &targetMkSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/fc/core.c", &coreSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/config/config.c", &configSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/cli/cli.c", &cliSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/msp/msp.c", &mspSrc));

    EXPECT_NE(targetMkSrc.find("fc/rc_adjustments.c"), std::string::npos);

    auto hasGuardNear = [](const std::string &src, const char *needle, const char *guard) -> bool {
        const size_t pos = src.find(needle);
        if (pos == std::string::npos) {
            return false;
        }
        const size_t start = (pos > 400U) ? (pos - 400U) : 0U;
        return src.substr(start, pos - start).find(guard) != std::string::npos;
    };

    EXPECT_TRUE(hasGuardNear(coreSrc, "processRcAdjustments(", "#ifdef USE_RC_ADJUSTMENTS"));
    EXPECT_TRUE(hasGuardNear(configSrc, "activeAdjustmentRangeReset(", "#ifdef USE_RC_ADJUSTMENTS"));
    EXPECT_TRUE(hasGuardNear(cliSrc, "printAdjustmentRange(", "#ifdef USE_RC_ADJUSTMENTS"));
    EXPECT_TRUE(hasGuardNear(mspSrc, "case MSP_ADJUSTMENT_RANGES:", "#ifdef USE_RC_ADJUSTMENTS"));
    EXPECT_TRUE(hasGuardNear(mspSrc, "case MSP_SET_ADJUSTMENT_RANGE:", "#ifdef USE_RC_ADJUSTMENTS"));

    // Verify remaining 10 Aux mode activation slots in real rc_modes.c work cleanly
    memset(modeActivationConditionsMutable(0), 0, sizeof(modeActivationCondition_t) * MAX_MODE_ACTIVATION_CONDITION_COUNT);
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->auxChannelIndex = 0U;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
    modeActivationConditionsMutable(0)->range.endStep   = CHANNEL_VALUE_TO_STEP(2100);

    modeActivationConditionsMutable(9)->modeId = BOXANGLE;
    modeActivationConditionsMutable(9)->auxChannelIndex = 1U;
    modeActivationConditionsMutable(9)->range.startStep = CHANNEL_VALUE_TO_STEP(1300);
    modeActivationConditionsMutable(9)->range.endStep   = CHANNEL_VALUE_TO_STEP(2100);

    rcData[AUX1] = 1900.0f;
    rcData[AUX2] = 1500.0f;
    analyzeModeActivationConditions();
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    rcData[AUX1] = 1000.0f;
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    // Real-world flight consequence:
    // Dropping rc_adjustments.c without guarding core/config/cli/msp breaks linking; cutting AUX slots to 10 must preserve full switch logic.
}

// =============================================================================
// TEST 03: EEPROM 4096 Save/Restore, Serialized Size < 1600 B, Reboot & CRC Safety
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_03_Eeprom4096_PgTableSerializesUnder1600BSurvivesRebootAndRejectsCorruption)
{
    // Arrange: Initialize in-RAM EEPROM buffer (4096 B) and verify serialized PG sizes
    initEEPROM();
    EXPECT_EQ(getEEPROMStorageSize(), 4096U);
    EXPECT_EQ((size_t)((const uint8_t *)&__config_end - (const uint8_t *)&__config_start), 4096U);

    // Mutate representative user configuration (craft name + pilot name + PID + rate + mode slot 0)
    strncpy(pilotConfigMutable()->craftName, "LatencyZero", MAX_NAME_LENGTH);
    strncpy(pilotConfigMutable()->pilotName, "Ivan", MAX_NAME_LENGTH);
    pidProfilesMutable(0)->pid[PID_ROLL].P = 58U;
    controlRateProfilesMutable(0)->rcRates[FD_ROLL] = 12U;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->auxChannelIndex = 0U;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
    modeActivationConditionsMutable(0)->range.endStep   = CHANNEL_VALUE_TO_STEP(2100);

    // Act 1: Serialize PGs into in-RAM eepromData[] (.noinit simulation)
    writeConfigToEEPROM();

    // Assert 1: Version, structure, CRC valid, and serialized size leaves generous < 1600 B margin in 4096 B
    ASSERT_TRUE(isEEPROMVersionValid());
    ASSERT_TRUE(isEEPROMStructureValid());
    const uint16_t savedBytes = getEEPROMConfigSize();
    EXPECT_GT(savedBytes, 100U);
    EXPECT_LT(savedBytes, 1600U);
    EXPECT_GE(getEEPROMStorageSize() - savedBytes, 2496U);

    // Act 2: Simulate soft reboot (clear RAM working PGs while retaining .noinit eepromData[])
    pgResetAll();
    EXPECT_NE(strcmp(pilotConfig()->craftName, "LatencyZero"), 0);
    ASSERT_TRUE(loadEEPROM());

    // Assert 2: Mutated configuration restores identically from 4096-byte .noinit EEPROM
    EXPECT_STREQ(pilotConfig()->craftName, "LatencyZero");
    EXPECT_STREQ(pilotConfig()->pilotName, "Ivan");
    EXPECT_EQ(pidProfiles(0)->pid[PID_ROLL].P, 58U);
    EXPECT_EQ(controlRateProfiles(0)->rcRates[FD_ROLL], 12U);
    EXPECT_EQ(modeActivationConditions(0)->modeId, BOXARM);
    EXPECT_EQ(modeActivationConditions(0)->range.startStep, CHANNEL_VALUE_TO_STEP(1700));

    // Act 3: Single-bit corruption inside serialized record must fail CRC validation safely
    eepromData[6] ^= 0x80U;
    EXPECT_FALSE(isEEPROMStructureValid());
    EXPECT_FALSE(loadEEPROM());

    // Real-world flight consequence:
    // Shrinking EEPROM_SIZE to 4096 before trimming PG payload triggers FAILURE_CONFIG_STORE_FAILURE;
    // broken CRC validation silently loads corrupted gains on warm reset.
}

// =============================================================================
// TEST 04: Dedicated Quad-X Mixer Stripped CustomMixer/Servos & Source Guards
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_04_QuadXMixerOnly_CustomMixerStrippedHasServosFalseAndFastPathActive)
{
    // Runtime checks after mixerInit(MIXER_QUADX)
    EXPECT_EQ(getMotorCount(), 4U);
    EXPECT_FALSE(hasServos());
    EXPECT_FALSE(mixerModeIsFixedWing(MIXER_QUADX));

    // Source contracts guaranteeing Quad-X dedicated fast path & stripped PG_MOTOR_MIXER
    std::string mixerInitSrc, mixerSrc;
    ASSERT_TRUE(p4_read_repo_text("src/main/flight/mixer_init.c", &mixerInitSrc));
    ASSERT_TRUE(p4_read_repo_text("src/main/flight/mixer.c", &mixerSrc));

    const size_t customReg = mixerInitSrc.find("PG_REGISTER_ARRAY(motorMixer_t, MAX_SUPPORTED_MOTORS, customMotorMixer");
    ASSERT_NE(customReg, std::string::npos);
    const size_t customCtx = (customReg > 120U) ? (customReg - 120U) : 0U;
    EXPECT_NE(mixerInitSrc.substr(customCtx, customReg - customCtx).find("#ifndef USE_QUAD_MIXER_ONLY"), std::string::npos);

    const size_t hasServosFn = mixerInitSrc.find("bool hasServos(void)");
    ASSERT_NE(hasServosFn, std::string::npos);
    EXPECT_NE(mixerInitSrc.substr(hasServosFn, 160U).find("USE_QUAD_MIXER_ONLY"), std::string::npos);

    const size_t mixTableFn = mixerSrc.find("mixTable(timeUs_t currentTimeUs)");
    ASSERT_NE(mixTableFn, std::string::npos);
    EXPECT_NE(mixerSrc.find("#if defined(USE_QUAD_MIXER_ONLY)"), std::string::npos);

    // Real-world flight consequence:
    // Leaving generic mixers[], PG_MOTOR_MIXER, 3D branches, MIXER_LINEAR/EZLANDING and turtle sqrtf wastes ~5.5-6.5 KB SRAM.
}

// =============================================================================
// TEST 05: Dedicated Quad-X mixTable() Exact Equivalence Across Comprehensive Grid
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_05_QuadXMixTable_BitExactEquivalenceAgainstReferenceAcross432ArmedAndDisarmedGrid)
{
    const float throttlePwmGrid[] = { 1000.0f, 1050.0f, 1200.0f, 1500.0f, 1850.0f, 2000.0f };
    struct RpyCase { float r, p, y; };
    const RpyCase rpyGrid[] = {
        {    0.0f,    0.0f,    0.0f },
        {  150.0f,    0.0f,    0.0f },
        {    0.0f,  150.0f,    0.0f },
        {    0.0f,    0.0f,  150.0f },
        {  400.0f, -300.0f,  250.0f },
        { -600.0f,  600.0f, -600.0f }, // exercises pidSumLimit / pidSumLimitYaw clamp + motorMixRange > 1.0 scaling
    };
    const uint8_t limitTypes[] = {
        THROTTLE_LIMIT_TYPE_OFF,
        THROTTLE_LIMIT_TYPE_SCALE,
        THROTTLE_LIMIT_TYPE_CLIP,
    };

    // Part A: 6 * 6 * 2 * 2 * 3 = 432 armed combinations -> 1,728 exact motor assertions
    ENABLE_ARMING_FLAG(ARMED);
    for (uint8_t limType : limitTypes) {
        currentControlRateProfile->throttle_limit_type = limType;
        currentControlRateProfile->throttle_limit_percent = 75U;
        for (int rev = 0; rev <= 1; rev++) {
            mixerConfigMutable()->yaw_motors_reversed = (rev != 0);
            for (int am = 0; am <= 1; am++) {
                setAirmodeState(am != 0);
                for (float thrPwm : throttlePwmGrid) {
                    const float thrNorm = (thrPwm - 1000.0f) / 1000.0f;
                    for (const RpyCase &rpy : rpyGrid) {
                        rcData[THROTTLE] = thrPwm;
                        rcCommand[THROTTLE] = thrNorm;
                        pidData[FD_ROLL].Sum = rpy.r;
                        pidData[FD_PITCH].Sum = rpy.p;
                        pidData[FD_YAW].Sum = rpy.y;

                        float expected[4] = {};
                        referenceQuadXMixTable(
                            thrNorm, rpy.r, rpy.p, rpy.y,
                            currentPidProfile->pidSumLimit, currentPidProfile->pidSumLimitYaw,
                            mixerConfig()->yaw_motors_reversed,
                            limType, currentControlRateProfile->throttle_limit_percent,
                            (am != 0), true, false, false,
                            thrPwm, rxConfig()->mincheck,
                            getMotorOutputLow(), getMotorOutputHigh(), motorConfig()->mincommand,
                            motor_disarmed, expected);

                        mixTable(1000U);

                        for (int m = 0; m < 4; m++) {
                            EXPECT_FLOAT_EQ(motor[m], expected[m])
                                << "Mismatch motor=" << m << " thr=" << thrPwm << " r=" << rpy.r
                                << " p=" << rpy.p << " y=" << rpy.y << " am=" << am
                                << " rev=" << rev << " lim=" << (int)limType;
                            EXPECT_GE(motor[m], getMotorOutputLow());
                            EXPECT_LE(motor[m], getMotorOutputHigh());
                        }
                    }
                }
            }
        }
    }

    // Part B: FEATURE_MOTOR_STOP below mincheck without airmode cuts motors to disarm output
    currentControlRateProfile->throttle_limit_type = THROTTLE_LIMIT_TYPE_OFF;
    setAirmodeState(false);
    featureEnableImmediate(FEATURE_MOTOR_STOP);
    rcData[THROTTLE] = 1020.0f;
    rcCommand[THROTTLE] = 0.02f;
    pidData[FD_ROLL].Sum = 300.0f;
    mixTable(2000U);
    for (int m = 0; m < 4; m++) {
        EXPECT_FLOAT_EQ(motor[m], 1000.0f);
    }
    featureDisableImmediate(FEATURE_MOTOR_STOP);

    // Part C: Failsafe active clamps motor outputs cleanly to [disarmMotorOutput, motorRangeMax]
    s_failsafeActive = true;
    rcData[THROTTLE] = 1500.0f;
    rcCommand[THROTTLE] = 0.5f;
    pidData[FD_ROLL].Sum = -300.0f;
    pidData[FD_PITCH].Sum = 200.0f;
    pidData[FD_YAW].Sum = 100.0f;
    mixTable(3000U);
    for (int m = 0; m < 4; m++) {
        EXPECT_GE(motor[m], 1000.0f);
        EXPECT_LE(motor[m], 2000.0f);
    }
    s_failsafeActive = false;

    // Part D: Disarmed staggered motor slider values pass straight to motor[0..3] regardless of stick/PID inputs
    DISABLE_ARMING_FLAG(ARMED);
    const float sliders[4] = { 1150.0f, 1320.0f, 1680.0f, 1950.0f };
    for (int m = 0; m < 4; m++) {
        motor_disarmed[m] = sliders[m];
    }
    mixTable(4000U);
    for (int m = 0; m < 4; m++) {
        EXPECT_FLOAT_EQ(motor[m], sliders[m]);
    }

    // Real-world flight consequence:
    // Any Quad-X sign flip flips the quad immediately on takeoff; any disarmed pass-through regression breaks Configurator Motors tab sliders.
}

// =============================================================================
// TEST 06: initEscEndpoints(), mixerInitProfile() & Disarmed Slider Motor Writes
// =============================================================================
TEST_F(AriesPhase4OptTest, Test_06_InitEscEndpointsAndDisarmedSliders_EnforceLimitsAndZeroSpill)
{
    // Case 1: Full 100% motor_output_limit with 5.5% motorIdle
    currentPidProfile->motor_output_limit = 100U;
    initEscEndpoints();
    mixerInitProfile();
    EXPECT_FLOAT_EQ(getMotorOutputLow(), 1005.5f);
    EXPECT_FLOAT_EQ(getMotorOutputHigh(), 2000.0f);

    // Case 2: Scaled 80% motor_output_limit preserves low idle while scaling top endpoint cleanly
    currentPidProfile->motor_output_limit = 80U;
    initEscEndpoints();
    mixerInitProfile();
    EXPECT_FLOAT_EQ(getMotorOutputLow(), 1005.5f);
    EXPECT_NEAR(getMotorOutputHigh(), 1801.1f, 0.05f);

    // Case 3: Staggered MSP_SET_MOTOR-style disarmed writes push cleanly through writeDisarmedMotors()
    DISABLE_ARMING_FLAG(ARMED);
    const float testSliders[4] = { 1090.0f, 1250.0f, 1480.0f, 1790.0f };
    for (int m = 0; m < 4; m++) {
        motor_disarmed[m] = testSliders[m];
    }
    writeDisarmedMotors();
    EXPECT_EQ(s_motorWriteCallCount, 4U);
    EXPECT_EQ(s_motorUpdateCompleteCount, 1U);
    for (int m = 0; m < 4; m++) {
        EXPECT_FLOAT_EQ(s_lastMotorWritten[m], testSliders[m]);
    }

    // Resetting disarmed motors snaps all 4 outputs safely back to 1000.0 us
    mixerResetDisarmedMotors();
    writeDisarmedMotors();
    for (int m = 0; m < 4; m++) {
        EXPECT_FLOAT_EQ(motor[m], 1000.0f);
        EXPECT_FLOAT_EQ(s_lastMotorWritten[m], 1000.0f);
    }

    // Real-world flight consequence:
    // Broken initEscEndpoints() corrupts throttle range scaling or fails to disarm motors back to 1000 us.
}

} // namespace
