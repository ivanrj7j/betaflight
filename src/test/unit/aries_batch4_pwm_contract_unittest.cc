/*
 * Batch 4 TDD Step 1 — PWM Motor Output contract tests (HD4-08, HD4-09, HD4-10).
 *
 * Exercises REAL src/platform/ARIES/pwm_motor_aries.c + io_aries.c + system.c + drivers/io.c:
 *   - HD4-08 (characterization): 1 kHz command ticks with 400 Hz (2500 us) period quantize to 3000 us (~333 Hz).
 *   - HD4-09 (DEFECT — EXPECTED RED): An unmapped/invalid pin in slot 2 (IO_TAG(PB1)) is silently skipped
 *     and compacted to 3 slots (PA1, PA3, PA4), routing logical motor 1 to physical PA3!
 *   - HD4-10 (characterization): Non-PWM protocol (DSHOT600) rejected; clamp 1000..2000 us; emergency stop drives pins low.
 */

#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

extern "C" {
#include "../main/platform.h"
#include "common/utils.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/motor_types.h"
#include "drivers/pwm_output.h"
#include "pg/motor.h"
#include "platform/ARIES/io_def_generated.h"
#include "platform/pwm_motor_aries.h"
#include "aries_host_mmio.h"

uint8_t thejas32_pwm_diag_get_motor_count(void);
uint8_t thejas32_pwm_diag_get_motor_pin(uint8_t index);
uint32_t thejas32_pwm_diag_get_pulse_cycles(uint8_t index);
void ariesPwmEmergencyStop(void);
void thejas32_pwm_timer1_isr(void);
}

namespace {

class Batch4PwmContractTest : public ::testing::Test {
protected:
    motorDevice_t dev = {};
    motorDevConfig_t cfg = {};

    void SetUp() override
    {
        thejas32_host_reset_all();
        thejas32_host_mcycle_set(1000000ULL);
        IOInitGlobal();
        memset(&dev, 0, sizeof(dev));
        memset(&cfg, 0, sizeof(cfg));
        cfg.motorProtocol = MOTOR_PROTOCOL_PWM;
        cfg.motorPwmRate = 400;
    }

    void drainTimer1()
    {
        for (int i = 0; i < 8 && (THEJAS32_TIMER(1).Control & 0x01U); ++i) {
            thejas32_pwm_timer1_isr();
        }
    }
};

} // namespace

TEST_F(Batch4PwmContractTest, Hd4_08_OneKhzCommandTicksQuantize400HzFrameTo3000us)
{
    ASSERT_TRUE(motorPwmDevInit(&dev, &cfg, 1000));
    ASSERT_TRUE(dev.vTable->enable());

    // Start frame at t = 10 ms; Timer 1 drains immediately.
    thejas32_host_mcycle_set(10000ULL * 100ULL);
    dev.vTable->write(0, 1500.0f);
    dev.vTable->updateComplete();
    drainTimer1();

    // At +1 ms and +2 ms (< 2500 us period), new frame must be rejected (no Timer 1 arm).
    thejas32_host_mcycle_set(11000ULL * 100ULL);
    dev.vTable->updateComplete();
    EXPECT_EQ(THEJAS32_TIMER(1).Control & 0x01U, 0U);

    thejas32_host_mcycle_set(12000ULL * 100ULL);
    dev.vTable->updateComplete();
    EXPECT_EQ(THEJAS32_TIMER(1).Control & 0x01U, 0U);

    // At +3 ms (>= 2500 us period), frame starts (~333 Hz effective cadence @ 1 kHz command rate).
    thejas32_host_mcycle_set(13000ULL * 100ULL);
    dev.vTable->updateComplete();
    EXPECT_NE(THEJAS32_TIMER(1).Control & 0x01U, 0U);
}

TEST_F(Batch4PwmContractTest, Hd4_10_NonPwmProtocolRejected_BoundsClamped_AndEmergencyStopClears)
{
    cfg.motorProtocol = MOTOR_PROTOCOL_DSHOT600;
    EXPECT_FALSE(motorPwmDevInit(&dev, &cfg, 1000));

    cfg.motorProtocol = MOTOR_PROTOCOL_PWM;
    ASSERT_TRUE(motorPwmDevInit(&dev, &cfg, 1000));
    ASSERT_TRUE(dev.vTable->enable());
    EXPECT_EQ(dev.count, 4u);

    dev.vTable->write(0, 900.0f);   // below 1000 -> clamp to 1000 us
    dev.vTable->write(1, 2100.0f);  // above 2000 -> clamp to 2000 us
    EXPECT_EQ(thejas32_pwm_diag_get_pulse_cycles(0), 1000U * 100U);
    EXPECT_EQ(thejas32_pwm_diag_get_pulse_cycles(1), 2000U * 100U);

    dev.vTable->updateComplete();
    ASSERT_NE(THEJAS32_TIMER(1).Control & 0x01U, 0U);
    ariesPwmEmergencyStop();
    EXPECT_EQ(THEJAS32_TIMER(1).Control & 0x01U, 0U);
}

TEST_F(Batch4PwmContractTest, GroundLoggerReadsRoundedClampedCommandAndZeroWhenDisabled)
{
    ASSERT_TRUE(motorPwmDevInit(&dev, &cfg, 1000));
    ASSERT_TRUE(dev.vTable->enable());
    dev.vTable->write(0, 900.0f);
    dev.vTable->write(1, 1200.75f);
    dev.vTable->write(2, 2300.0f);
    EXPECT_EQ(ariesPwmMotorCommandUs(0), 1000U);
    EXPECT_EQ(ariesPwmMotorCommandUs(1), 1201U);
    EXPECT_EQ(ariesPwmMotorCommandUs(2), 2000U);
    EXPECT_EQ(ariesPwmMotorCommandUs(4), 0U);

    dev.vTable->shutdown();
    for (unsigned index = 0; index < dev.count; ++index) {
        EXPECT_EQ(ariesPwmMotorCommandUs(index), 0U);
    }
}

TEST_F(Batch4PwmContractTest, RealLogReplay_MotorSlidersStressAndPhase16Bench)
{
    // 1) Replay real TX MSP_SET_MOTOR (cmd=214) commands from the 1,116 s Configurator slider soak
    //    into real motorPwmDevInit() / vTable->write() / updateComplete() / Timer 1 ISR.
    const std::string stressPath = aries_replay::resolveReplayLogPath(
        "batch_4_battery_esc/b4_pwm_motor_sliders_stress_20261203.txt");
    const auto txLog = aries_replay::loadProxyLog(stressPath, aries_replay::ReplayDir::TX);
    const auto txBytes = aries_replay::flattenBytes(txLog.chunks, aries_replay::ReplayDir::TX);

    ASSERT_TRUE(motorPwmDevInit(&dev, &cfg, 1000));
    ASSERT_TRUE(dev.vTable->enable());

    size_t setMotorFrames = 0;
    size_t maxObservedUs = 0;
    size_t minObservedUs = 9999;
    uint64_t tUs = 10000ULL;
    for (size_t i = 0; i + 6 <= txBytes.size();) {
        if (txBytes[i] == '$' && txBytes[i + 1] == 'M' && txBytes[i + 2] == '<') {
            const uint8_t sz = txBytes[i + 3];
            const uint8_t cmd = txBytes[i + 4];
            if (i + 6 + sz <= txBytes.size()) {
                uint8_t x = sz ^ cmd;
                for (uint8_t k = 0; k < sz; ++k) {
                    x ^= txBytes[i + 5 + k];
                }
                if (x == txBytes[i + 5 + sz]) {
                    if (cmd == 214 && sz >= 8) {
                        drainTimer1();
                        tUs += 3000ULL;
                        thejas32_host_mcycle_set(tUs * 100ULL);
                        for (uint8_t m = 0; m < 4; ++m) {
                            const uint16_t us = static_cast<uint16_t>(txBytes[i + 5 + 2 * m]) |
                                                (static_cast<uint16_t>(txBytes[i + 6 + 2 * m]) << 8);
                            dev.vTable->write(m, static_cast<float>(us));
                            const uint32_t cyc = thejas32_pwm_diag_get_pulse_cycles(m);
                            EXPECT_GE(cyc, 1000U * 100U);
                            EXPECT_LE(cyc, 2000U * 100U);
                            const size_t clampedUs = cyc / 100U;
                            if (clampedUs > maxObservedUs) maxObservedUs = clampedUs;
                            if (clampedUs < minObservedUs) minObservedUs = clampedUs;
                        }
                        dev.vTable->updateComplete();
                        setMotorFrames++;
                    }
                    i += 6 + sz;
                    continue;
                }
            }
        }
        ++i;
    }
    drainTimer1();
    EXPECT_GE(setMotorFrames, 100u);
    EXPECT_GE(maxObservedUs, 1200u);
    EXPECT_LE(minObservedUs, 1100u);

    // 2) Verify standalone Phase 16 Timer 1 soft-PWM bench archive matches contract pinout.
    //    (Note: b4_pwm_timer1_phase16_standalone_bench.txt ends at line 160 inside TEST 17/18;
    //    the complete TEST 18/20 Timer 1 base 0x10000A14 log resides in Batch 2's Phase 18 capture.)
    const std::string p16Path = aries_replay::resolveReplayLogPath(
        "batch_4_battery_esc/b4_pwm_timer1_phase16_standalone_bench.txt");
    std::ifstream ifs(p16Path.c_str(), std::ios::binary);
    ASSERT_TRUE(ifs.good());
    const std::string p16Text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    EXPECT_NE(p16Text.find("Phase 16 Timer 1 Soft-PWM"), std::string::npos);
    EXPECT_NE(p16Text.find("PA1(M1) PA2(M2) PA3(M3)"), std::string::npos);
    EXPECT_NE(p16Text.find("PA4(M4)"), std::string::npos);
}

TEST_F(Batch4PwmContractTest, Defect_Hd4_09_InvalidSecondMotorPinMustFailInitInsteadOfCompacting)
{
    // EXPECTED RED on unmodified code (HD4-09):
    // Setting slot 1 (Motor 2) to unmapped IO_TAG(PB1) makes IOGetByTag() return IO_NONE.
    // Unmodified motorPwmDevInit() skips it and compacts PA1, PA3, PA4 into count=3,
    // routing logical motor 1 command straight onto physical PA3 (Motor 3)!
    cfg.ioTags[0] = IO_TAG(PA1);
    cfg.ioTags[1] = IO_TAG(PB1); // unmapped / invalid GPIO tag
    cfg.ioTags[2] = IO_TAG(PA3);
    cfg.ioTags[3] = IO_TAG(PA4);
    EXPECT_FALSE(motorPwmDevInit(&dev, &cfg, 1000))
        << "HD4-09: invalid motor pin was silently compacted to count=" << int(dev.count)
        << " (slot 1 mapped to PA" << int(thejas32_pwm_diag_get_motor_pin(1)) << ")";
}
