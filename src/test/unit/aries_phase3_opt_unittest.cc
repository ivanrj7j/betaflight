/*
 * Test Suite: Phase 3 — Compiler/Linker Flags, common_pre.h #undefs, Pure-32-bit millis(),
 *             Single RC Rate Curve, Per-UART TX Buffers & Dead Code/Shim Elimination.
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz)
 *
 * Citations & Evaluations:
 *   - knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md
 *   - knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md (Phase 3)
 *   - src/platform/ARIES/mk/ARIES.mk
 *   - src/platform/ARIES/target/ARIESV3/target.h
 *   - src/platform/ARIES/target/ARIESV3/target.mk
 *   - src/platform/ARIES/system.c (millis)
 *   - src/platform/ARIES/stub_drivers.c (__atomic_*_4)
 *   - src/main/drivers/serial_uart_impl.h
 *   - src/main/fc/rc.c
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
#include "common/maths.h"
#include "common/vector.h"

#include "drivers/io.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"
#include "drivers/time.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"
#include "pg/autopilot.h"

#include "fc/controlrate_profile.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "config/config.h"
#include "flight/pid.h"
#include "rx/rx.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "aries_host_mmio.h"

PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 2);
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
PG_REGISTER(serialPinConfig_t, serialPinConfig, PG_SERIAL_PIN_CONFIG, 0);
PG_REGISTER(serialConfig_t, serialConfig, PG_SERIAL_CONFIG, 0);

uint16_t flightModeFlags = 0;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
float rcCommand[4];
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
rxRuntimeState_t rxRuntimeState;
pidRuntime_t pidRuntime;
gyro_t gyro;
uint32_t targetPidLooptime = 1000U;

bool isRxReceivingSignal(void) { return true; }
bool failsafeIsActive(void) { return false; }
bool featureIsEnabled(const uint32_t mask) { (void)mask; return false; }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { (void)boxId; return false; }
bool autopilotYawControlActive(void) { return false; }
float autopilotGetYawRate(void) { return 0.0f; }
void imuQuaternionHeadfreeTransformVectorEarthToBody(vector3_t *v) { (void)v; }

const lowVoltageCutoff_t *getLowVoltageCutoff(void)
{
    static const lowVoltageCutoff_t cutoff = { false, 0, 0 };
    return &cutoff;
}

extern float rawSetpoint[XYZ_AXIS_COUNT];
void uartPollTx(void);
}

namespace {

bool p3_read_repo_text(const char *relPath, std::string *out)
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

class AriesPhase3OptTest : public ::testing::Test {
protected:
    controlRateConfig_t rateProfileStorage = {};

    void SetUp() override
    {
        thejas32_host_reset_all();
        memset(&rxConfig_System, 0, sizeof(rxConfig_System));
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(&rcControlsConfig_System, 0, sizeof(rcControlsConfig_System));
        memset(&flight3DConfig_System, 0, sizeof(flight3DConfig_System));
        memset(&autopilotConfig_System, 0, sizeof(autopilotConfig_System));
        memset(&serialPinConfig_System, 0, sizeof(serialPinConfig_System));
        memset(&serialConfig_System, 0, sizeof(serialConfig_System));
        memset(debug, 0, sizeof(debug));
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(rcData, 0, sizeof(rcData));

        rxConfigMutable()->midrc = 1500U;
        rxConfigMutable()->mincheck = 1050U;
        rcControlsConfigMutable()->deadband = 0U;
        rcControlsConfigMutable()->yaw_deadband = 0U;
        rcControlsConfigMutable()->yaw_control_reversed = 0;

        memset(&rateProfileStorage, 0, sizeof(rateProfileStorage));
        rateProfileStorage.rates_type = RATES_TYPE_ACTUAL;
        rateProfileStorage.thrMid8 = 50U;
        rateProfileStorage.thrExpo8 = 0U;
        rateProfileStorage.thrHover8 = 50U;
        for (int i = 0; i < 3; i++) {
            rateProfileStorage.rcRates[i] = 7U;
            rateProfileStorage.rates[i] = 67U;
            rateProfileStorage.rcExpo[i] = 0U;
            rateProfileStorage.rate_limit[i] = 1998U;
        }
        currentControlRateProfile = &rateProfileStorage;
    }
};

// =============================================================================
// TEST 01: ARIES.mk Flags (-msave-restore, -fno-jump-tables, -flto-partition=one, ISR -mno-save-restore)
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_01_AriesMk_SaveRestoreNoJumpTablesLtoPartitionAndIsrGuards)
{
    // Arrange
    std::string mkSrc;
    ASSERT_TRUE(p3_read_repo_text("src/platform/ARIES/mk/ARIES.mk", &mkSrc));

    auto findLine = [&](const char *prefix) -> std::string {
        size_t pos = mkSrc.find(prefix);
        if (pos == std::string::npos) {
            return std::string();
        }
        size_t eol = mkSrc.find('\n', pos);
        return mkSrc.substr(pos, (eol == std::string::npos) ? std::string::npos : (eol - pos));
    };

    // Act
    const std::string optDef = findLine("OPTIMISE_DEFAULT");
    const std::string optSpd = findLine("OPTIMISE_SPEED");
    const std::string optSz  = findLine("OPTIMISE_SIZE");
    const std::string lto    = findLine("LTO_FLAGS");
    const std::string sysC   = findLine("SRC_CFLAGS_system.c");
    const std::string pwmC   = findLine("SRC_CFLAGS_pwm_motor_aries.c");

    // Assert: global size flags + LTO partition + explicit ISR no-save-restore guards
    EXPECT_NE(optDef.find("-Os"), std::string::npos);
    EXPECT_NE(optDef.find("-msave-restore"), std::string::npos);
    EXPECT_NE(optDef.find("-fno-jump-tables"), std::string::npos);

    EXPECT_NE(optSpd.find("-Os"), std::string::npos);
    EXPECT_NE(optSpd.find("-msave-restore"), std::string::npos);
    EXPECT_NE(optSpd.find("-fno-jump-tables"), std::string::npos);

    EXPECT_NE(optSz.find("-Os"), std::string::npos);
    EXPECT_NE(optSz.find("-msave-restore"), std::string::npos);
    EXPECT_NE(optSz.find("-fno-jump-tables"), std::string::npos);

    EXPECT_NE(lto.find("-flto-partition=one"), std::string::npos);
    EXPECT_NE(lto.find("-msave-restore"), std::string::npos);
    EXPECT_NE(lto.find("-fno-jump-tables"), std::string::npos);

    EXPECT_NE(sysC.find("-mno-save-restore"), std::string::npos);
    EXPECT_NE(pwmC.find("-mno-save-restore"), std::string::npos);

    // Real-world silicon consequence:
    // Missing -msave-restore -fno-jump-tables leaves ~6-11 KB of prologue/switch bloat;
    // omitting -mno-save-restore on system.c/pwm_motor_aries.c adds save-restore helper calls in ISRs.
}

// =============================================================================
// TEST 02: target.h #undefs Forgotten common_pre.h Macros & pid_init.c Compiles Cleanly
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_02_TargetH_ForgottenCommonPreRacingAndTelemetryMacrosUndefd)
{
    // Arrange & Assert (compile-time preprocessor reality with ARIESV3 target.h + common_post.h)
#if defined(USE_GYRO_LPF2) || defined(USE_DYN_LPF) || defined(USE_D_MAX) || \
    defined(USE_THROTTLE_BOOST) || defined(USE_ITERM_RELAX) || defined(USE_RC_SMOOTHING_FILTER) || \
    defined(USE_THRUST_LINEARIZATION) || defined(USE_FEEDFORWARD) || defined(USE_SIMPLIFIED_TUNING) || \
    defined(USE_BOARD_INFO) || defined(USE_CRAFTNAME_MSGS) || defined(USE_CLI_BATCH) || \
    defined(USE_RESOURCE_MGMT) || defined(USE_GYRO_DLPF_EXPERIMENTAL) || \
    defined(USE_TELEMETRY_SENSORS_DISABLED_DETAILS) || defined(USE_CHIRP)
    ADD_FAILURE() << "One or more Phase 3 common_pre.h racing/info macros are still defined in ARIESV3 target.h";
#else
    SUCCEED();
#endif

    // Bench CLI + CRSF link statistics + core 1 kHz flight loop features must stay enabled in Phase 3
#if !defined(USE_CLI) || !defined(USE_GYRO) || !defined(USE_ACC) || !defined(USE_MOTOR) || \
    !defined(USE_PWM_OUTPUT) || !defined(USE_SERIAL_UART) || !defined(USE_STACK_CHECK) || \
    !defined(USE_RX_RSSI_DBM) || !defined(USE_RX_RSNR)
    ADD_FAILURE() << "Phase 3 must preserve USE_CLI, CRSF RSSI/SNR stats, and core 1 kHz flight safety features";
#endif
    EXPECT_EQ(DEFAULT_PID_PROCESS_DENOM, 8);

#ifdef USE_SINGLE_RC_RATE_ACTUAL
    SUCCEED();
#else
    ADD_FAILURE() << "ARIESV3 target.h must define USE_SINGLE_RC_RATE_ACTUAL to strip 4 unused rate curves";
#endif

    // Verify pid_init.c guards angleFeedforwardPt3 when USE_FEEDFORWARD is undefined
    std::string pidInitSrc;
    ASSERT_TRUE(p3_read_repo_text("src/main/flight/pid_init.c", &pidInitSrc));
    const size_t ffField = pidInitSrc.find("angleFeedforwardPt3");
    ASSERT_NE(ffField, std::string::npos);
    const size_t ctxStart = (ffField > 600U) ? (ffField - 600U) : 0U;
    const std::string snippet = pidInitSrc.substr(ctxStart, (ffField - ctxStart) + 40U);
    EXPECT_NE(snippet.find("#ifdef USE_FEEDFORWARD"), std::string::npos)
        << "pid_init.c must guard angleFeedforwardPt3 initialization with #ifdef USE_FEEDFORWARD";

    // Real-world silicon consequence:
    // Forgotten common_pre.h defaults waste ~5.3-8.8 KB SRAM; unguarded angleFeedforwardPt3 breaks -Werror build.
}

// =============================================================================
// TEST 03: Single Actual Rate Curve Preserves Default Stick Curve & Strips Bloat
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_03_SingleRateCurveActual_MatchesBetaflightDefaultAndRejectsMultiCurveBloat)
{
    // Arrange: Verify rc.c compiles under USE_SINGLE_RC_RATE_ACTUAL guard
    std::string rcSrc;
    ASSERT_TRUE(p3_read_repo_text("src/main/fc/rc.c", &rcSrc));
    EXPECT_NE(rcSrc.find("USE_SINGLE_RC_RATE_ACTUAL"), std::string::npos);

    auto evalActualDps = [](float stickNorm, uint8_t rcRateCfg, uint8_t rateCfg, uint8_t expoCfg) -> float {
        const float rcAbs = fabsf(stickNorm);
        const float expof = (float)expoCfg / 100.0f;
        const float pow5 = stickNorm * stickNorm * stickNorm * stickNorm * stickNorm;
        const float curved = rcAbs * (pow5 * expof + stickNorm * (1.0f - expof));
        const float centerSens = (float)rcRateCfg * 10.0f;
        const float stickMove = fmaxf(0.0f, (float)rateCfg * 10.0f - centerSens);
        return stickNorm * centerSens + stickMove * curved;
    };

    // Case 1: Zero expo (rcRates=7 -> 70 dps/stick, rates=67 -> 670 dps max)
    rateProfileStorage.rates_type = RATES_TYPE_ACTUAL;
    rateProfileStorage.rcExpo[FD_ROLL] = 0U;
    initRcProcessing();

    const uint16_t sticks[] = { 1000U, 1250U, 1500U, 1750U, 2000U };
    for (uint16_t pwm : sticks) {
        rcData[ROLL] = (float)pwm;
        rcData[PITCH] = 1500.0f;
        rcData[YAW] = 1500.0f;
        rcData[THROTTLE] = 1000.0f;
        updateRcCommands();
        processRcCommand();

        const float norm = ((float)pwm - 1500.0f) / 500.0f;
        const float expected = evalActualDps(norm, 7U, 67U, 0U);
        EXPECT_NEAR(getSetpointRate(FD_ROLL), expected, 0.05f);
    }

    // Case 2: Non-zero expo (50) mid-stick linearity + symmetry + full deflection
    rateProfileStorage.rcExpo[FD_ROLL] = 50U;
    initRcProcessing();
    rcData[ROLL] = 1750.0f;
    updateRcCommands();
    processRcCommand();
    const float posHalf = getSetpointRate(FD_ROLL);
    EXPECT_NEAR(posHalf, evalActualDps(0.5f, 7U, 67U, 50U), 0.05f);

    rcData[ROLL] = 1250.0f;
    updateRcCommands();
    processRcCommand();
    EXPECT_NEAR(getSetpointRate(FD_ROLL), -posHalf, 0.05f);

    // Case 3: Legacy profile restoration selecting any other rate type safely falls back to applyActualRates
    for (uint8_t rt : { (uint8_t)RATES_TYPE_BETAFLIGHT, (uint8_t)RATES_TYPE_RACEFLIGHT,
                        (uint8_t)RATES_TYPE_KISS, (uint8_t)RATES_TYPE_QUICK }) {
        rateProfileStorage.rates_type = rt;
        initRcProcessing();
        rcData[ROLL] = 1750.0f;
        updateRcCommands();
        processRcCommand();
        EXPECT_NEAR(getSetpointRate(FD_ROLL), posHalf, 0.05f);
    }

    // Real-world flight consequence:
    // Dropping non-default rate curves saves ~1.8 KB, while keeping applyActualRates matches Betaflight defaults
    // and avoids NULL function-pointer faults if an older config selects another rates_type.
}

// =============================================================================
// TEST 04: millis() Pure 32-Bit Reduction (0 __udivdi3, Bit-Exact Across Wrap)
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_04_MillisPure32BitReduction_BitExactAcrossAll64BitCarryAndRolloverBoundaries)
{
    // Arrange: Exhaustive boundary sweep covering carry = 0, 1, 2 and hi wrap limits
    const std::vector<uint64_t> criticalCycles = {
        0ULL,
        99999ULL,
        100000ULL,
        0x00000000FFFFFFFFULL,
        0x0000000100000000ULL,
        (63822ULL << 32) + 0xFFFFFF00ULL, // previous carry*67296 + lo_sum overflow vector
        (99999ULL << 32) + 0xFFFFFFFFULL, // maximum r_hi = 99999, maximum lo -> carry = 2
        (100000ULL << 32) + 0xFFFFFFFFULL,
        (199999ULL << 32) + 0xFFFFFFFFULL,
        (200000ULL << 32) + 123456789ULL,
        4294967295ULL * 100000ULL,        // 0xFFFFFFFF ms
        4294967296ULL * 100000ULL,        // wrap -> 0 ms
        4294967297ULL * 100000ULL,        // wrap + 1 ms
    };

    // Act & Assert: Bit-exact against 64-bit integer reference on every vector
    for (uint64_t cyc : criticalCycles) {
        thejas32_host_mcycle_set(cyc);
        const uint32_t actualMs = millis();
        const uint32_t expectedMs = (uint32_t)(cyc / 100000ULL);
        EXPECT_EQ(actualMs, expectedMs) << "Mismatch at cycles=" << cyc;
    }

    // Assert source contract: millis() in system.c must perform NO 64-bit ULL division (avoids __udivdi3 1,476 B)
    std::string sysSrc;
    ASSERT_TRUE(p3_read_repo_text("src/platform/ARIES/system.c", &sysSrc));
    const size_t msStart = sysSrc.find("timeMs_t millis(void)");
    const size_t msEnd   = sysSrc.find("microsISR(", msStart);
    ASSERT_NE(msStart, std::string::npos);
    ASSERT_NE(msEnd, std::string::npos);
    const std::string msBody = sysSrc.substr(msStart, msEnd - msStart);
    EXPECT_EQ(msBody.find("100000ULL"), std::string::npos)
        << "millis() still contains 64-bit division by 100000ULL (pulls __udivdi3 1,476 B into ELF)";
    EXPECT_EQ(msBody.find("67296ULL"), std::string::npos)
        << "millis() still contains 64-bit multiply by 67296ULL (can pull __muldi3)";

    // Real-world flight consequence:
    // Any 64-bit division in system.c links __udivdi3 (1,476 B); faulty carry math corrupts scheduler uptime.
}

// =============================================================================
// TEST 05: Per-Port UART TX Buffer Sizing (UART0=1024 B, UART1/UART2=128 B)
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_05_PerPortUartTxBufferSizing_Uart0Keeps1024BWhileUart1And2ShrinkTo128B)
{
    // Arrange
#if !defined(UART1_TX_BUFFER_SIZE) || !defined(UART2_TX_BUFFER_SIZE)
    ADD_FAILURE() << "UART1_TX_BUFFER_SIZE and UART2_TX_BUFFER_SIZE must be explicitly configured";
#else
    EXPECT_EQ((size_t)UART_TX_BUFFER_SIZE, 1024U);
    EXPECT_EQ((size_t)UART1_TX_BUFFER_SIZE, 128U);
    EXPECT_EQ((size_t)UART2_TX_BUFFER_SIZE, 128U);
#endif

    IOInitGlobal();
    serialPinConfigMutable()->ioTagTx[0] = DEFIO_TAG_E__PA30;
    serialPinConfigMutable()->ioTagRx[0] = DEFIO_TAG_E__PA31;
    serialPinConfigMutable()->ioTagTx[1] = DEFIO_TAG_E__PB2;
    serialPinConfigMutable()->ioTagRx[1] = DEFIO_TAG_E__PB3;
    serialPinConfigMutable()->ioTagTx[2] = DEFIO_TAG_E__PB4;
    serialPinConfigMutable()->ioTagRx[2] = DEFIO_TAG_E__PB5;
    uartPinConfigure(serialPinConfig());

    // Act
    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    serialPort_t *sp1 = uartOpen(SERIAL_PORT_USART1, nullptr, nullptr, 420000U, MODE_RXTX, SERIAL_NOT_INVERTED);
    serialPort_t *sp2 = uartOpen(SERIAL_PORT_USART2, nullptr, nullptr, 57600U,  MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    ASSERT_NE(sp1, nullptr);
    ASSERT_NE(sp2, nullptr);

    // Assert exact per-port buffer allocations (saves (1024 - 128) * 2 = 1,792 B .bss)
    EXPECT_EQ(sp0->txBufferSize, 1024U);
    EXPECT_EQ(sp1->txBufferSize, 128U);
    EXPECT_EQ(sp2->txBufferSize, 128U);

    // Verify 521 B MSP frame still fits UART0 without truncation
    std::vector<uint8_t> mspBurst(521U, 0x5AU);
    THEJAS32_UART(0).UART_LSR = 0x00U;
    sp0->vTable->writeBuf(sp0, mspBurst.data(), (int)mspBurst.size());
    EXPECT_EQ(sp0->vTable->serialTotalTxFree(sp0), 1024U - 1U - 521U);

    // Verify 96 B wrap-around burst drains byte-for-byte on UART1 (128 B ring) and UART2 (128 B ring)
    uint8_t msg[96];
    for (size_t i = 0; i < sizeof(msg); i++) {
        msg[i] = (uint8_t)(i ^ 0x3CU);
    }
    for (int round = 0; round < 3; round++) {
        THEJAS32_UART(1).UART_LSR = 0x60U;
        THEJAS32_UART(2).UART_LSR = 0x60U;
        sp1->vTable->writeBuf(sp1, msg, (int)sizeof(msg));
        sp2->vTable->writeBuf(sp2, msg, (int)sizeof(msg));
        while ((sp1->vTable->serialTotalTxFree(sp1) < (sp1->txBufferSize - 1U)) ||
               (sp2->vTable->serialTotalTxFree(sp2) < (sp2->txBufferSize - 1U))) {
            uartPollTx();
        }
    }
    EXPECT_EQ(THEJAS32_UART(1).UART_DR & 0xFFU, (uint32_t)msg[95]);
    EXPECT_EQ(THEJAS32_UART(2).UART_DR & 0xFFU, (uint32_t)msg[95]);

    // Real-world flight consequence:
    // Shrinking UART0 drops MSP responses (>500 B), while leaving UART1/2 at 1024 B wastes 1,792 B .bss SRAM.
}

// =============================================================================
// TEST 06: Unused __atomic_*_4 Shims Guarded & Dead Objects Excluded in target.mk
// =============================================================================
TEST_F(AriesPhase3OptTest, Test_06_DeadAtomicShimsGuardedAndUnusedObjectsExcludedInTargetMk)
{
    // Arrange
    std::string stubSrc, targetMkSrc;
    ASSERT_TRUE(p3_read_repo_text("src/platform/ARIES/stub_drivers.c", &stubSrc));
    ASSERT_TRUE(p3_read_repo_text("src/platform/ARIES/target/ARIESV3/target.mk", &targetMkSrc));

    // Assert 1: __atomic_*_4 block in stub_drivers.c must not be linked into production RV32I builds unless opted in
    const size_t guardPos = stubSrc.find("#if defined(UNIT_TEST) || defined(ARIES_ENABLE_LIBATOMIC_SHIMS)");
    const size_t atomicPos = stubSrc.find("ARIES_ATOMIC_FN(__atomic_fetch_add_4)");
    ASSERT_NE(guardPos, std::string::npos)
        << "stub_drivers.c must gate dead __atomic_*_4 shims (1,320 B) behind UNIT_TEST / opt-in flag";
    ASSERT_NE(atomicPos, std::string::npos);
    EXPECT_LT(guardPos, atomicPos);

    // Assert 2: target.mk excludes unused Phase 3 object candidates cleanly
    for (const char *unusedSrc : {
        "config/simplified_tuning.c",
        "common/chirp.c",
        "drivers/vtx_table.c",
        "drivers/accgyro/accgyro_spi_bmi270.c",
    }) {
        EXPECT_NE(targetMkSrc.find(unusedSrc), std::string::npos)
            << "target.mk should exclude unused source file: " << unusedSrc;
    }

    // Safety check: accgyro_mpu.c implements mpuDetect() called by gyro_init.c and must NOT be excluded blindly
    EXPECT_EQ(targetMkSrc.find("accgyro_mpu.c"), std::string::npos)
        << "accgyro_mpu.c provides mpuDetect() required by gyro_init.c; do not exclude it";

    // Real-world silicon consequence:
    // Unconditional __atomic_*_4 builtins evade LTO dead-stripping and waste 1,320 B; excluding accgyro_mpu.c breaks linking.
}

} // namespace
