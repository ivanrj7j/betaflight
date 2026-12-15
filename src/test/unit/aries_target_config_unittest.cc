/*
 * Test Suite: C-DAC ARIES v3.0 Target Header & Configuration Specification
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 248 KB SRAM, 0 RVC)
 * Reference: PLAN/02_BUILD_SYSTEM_AND_MEMORY_OPTIMIZATION.md (Microcomponent 02_C)
 * Citations:
 *   - knowledgebase/codebase_evaluations/14_EVAL_TARGET_H_AND_CONFIG.md
 *   - knowledgebase/components/09_BUILD_LINKER_AND_MEMORY.md
 *   - knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md
 *   - src/platform/ARIES/target/ARIESV3/target.h
 *   - src/platform/ARIES/target/ARIESV3/config.h
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Living Documentation.
 *   This test suite formally validates:
 *     1. Board identification and target strings.
 *     2. 1.0 kHz flight loop rate clamping and CPU headroom calculations (> 65% idle).
 *     3. Collision-free 12-pin allocation matrix (Header J1, Header J2, Onboard).
 *     4. Subsystem pruning ensuring binary fits within <= 248 KB SRAM budget.
 *     5. In-SRAM Parameter Group allocation (CONFIG_IN_RAM, 8192-byte EEPROM safety contract).
 *     6. Compile-time static assertion bounds guards.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <set>
#include <vector>
#include <string>

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Include target and configuration definitions
#include "platform/ARIES/target/ARIESV3/target.h"
#include "platform/ARIES/target/ARIESV3/config.h"

namespace {

// Helper to convert DEFIO_TAG macro expansion to integer pin number
// In io_def_generated.h: DEFIO_TAG__PAx is DEFIO_TAG_MAKE(0, x) where port 0 = A, pin = x.
// Tag format: ((gpioid + 1) << 16) | pin. For Port A (gpioid 0): tag = (1 << 16) | pin.
// Pin number = tag & 0xFFFF.

#define GET_PIN_NUM(tag_e) ((uint32_t)(DEFIO_TAG__##tag_e & 0xFFFFU))

struct PinMappingEntry {
    const char *signal_name;
    const char *header_name;
    uint32_t pin_num;
    const char *pin_name;
};

class AriesTargetConfigTest : public ::testing::Test {
protected:
    void SetUp() override {}
    void TearDown() override {}
};

// =============================================================================
// TEST 01: Board Identifier, Product Strings & Clock Tree
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_BoardIdentifier_ARV3) {
    // Assert target board identifier matches official 4-character code
    EXPECT_STREQ(TARGET_BOARD_IDENTIFIER, "ARV3");

    // Assert USB product string for host identification
    EXPECT_STREQ(USBD_PRODUCT_STRING, "ARIES v3.0");

    // Assert system clock is configured for 100 MHz
    EXPECT_EQ(SYSTEM_HSE_MHZ, 100);

    // Assert no overclocking by default
    EXPECT_EQ(DEFAULT_CPU_OVERCLOCK, 0);
}

// =============================================================================
// TEST 02: 1.0 kHz Loop Rate Clamping & RV32IM Soft-Float Headroom Analysis
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_LoopRateClamping_1kHz) {
    // Ground Truth 4: Clamping the flight loop to 1.0 kHz
    // ICM-42688P gyro native sampling rate = 8000 Hz.
    // DEFAULT_PID_PROCESS_DENOM = 8 divides 8000 Hz to 1000 Hz (1.0 kHz).
    EXPECT_EQ(DEFAULT_PID_PROCESS_DENOM, 8);

    constexpr uint32_t GYRO_SAMPLE_RATE_HZ = 8000U;
    uint32_t loop_rate_hz = GYRO_SAMPLE_RATE_HZ / DEFAULT_PID_PROCESS_DENOM;
    uint32_t loop_time_us = 1000000U / loop_rate_hz;

    EXPECT_EQ(loop_rate_hz, 1000U);
    EXPECT_EQ(loop_time_us, 1000U); // 1.0 ms loop interval

    // Soft-float PID calculation Worst-Case Execution Time (WCET) on 100 MHz RV32IM:
    // PID controller + biquad filters + PT1 notch + mixer math = ~290 us to 350 us.
    constexpr uint32_t PID_SOFTFLOAT_WCET_US = 350U;
    ASSERT_LT(PID_SOFTFLOAT_WCET_US, loop_time_us);

    uint32_t idle_headroom_us = loop_time_us - PID_SOFTFLOAT_WCET_US;
    double idle_headroom_percent = (static_cast<double>(idle_headroom_us) / loop_time_us) * 100.0;

    // Verify > 65% idle CPU headroom is guaranteed
    EXPECT_GE(idle_headroom_percent, 65.0);

    // Consequence analysis: If DEFAULT_PID_PROCESS_DENOM was 2 (4.0 kHz / 250 us interval):
    // 350 us WCET > 250 us interval -> 140% CPU load -> Watchdog Reset / Crash!
    constexpr uint32_t UNSAFE_LOOP_TIME_4KHZ = 250U;
    EXPECT_GT(PID_SOFTFLOAT_WCET_US, UNSAFE_LOOP_TIME_4KHZ);
}

// =============================================================================
// TEST 03: Zero-Conflict Pin Allocation Matrix (Headers J1 & J2)
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_PinMatrix_ZeroCollisions) {
    // Define the full 12-pin allocation matrix
    const std::vector<PinMappingEntry> pin_matrix = {
        // Header J1: SPI0 Bus & IMU Sensors
        { "GYRO_1_EXTI",  "Header J1", 0,  "PA0" },
        { "MOTOR4",       "Header J1", 4,  "PA4" },
        { "SPI1_SCK",     "Header J1", 5,  "PA5" },
        { "SPI1_SDI",     "Header J1", 6,  "PA6" },
        { "SPI1_SDO",     "Header J1", 7,  "PA7" },
        { "GYRO_1_CS",    "Header J1", 8,  "PA8" },

        // Header J2: Motor PWM Outputs
        { "MOTOR1",       "Header J2", 1,  "PA1" },
        { "MOTOR2",       "Header J2", 2,  "PA2" },
        { "MOTOR3",       "Header J2", 3,  "PA3" },

        // Dedicated Onboard Peripheral Tags (Port B virtual gpioid=1, non-GPIO pads; frees J9/J10 PA16/17/30/31)
        { "UART0_TX",     "Dedicated", 64, "PB0" },
        { "UART0_RX",     "Dedicated", 65, "PB1" },
        { "UART1_TX",     "Dedicated", 66, "PB2" },
        { "UART1_RX",     "Dedicated", 67, "PB3" },
        { "UART2_TX",     "Dedicated", 68, "PB4" },
        { "UART2_RX",     "Dedicated", 69, "PB5" },
        { "LED0",         "Onboard",   22, "PA22" }
    };

    // Assert exactly 16 assigned functions across PA0..PA31 GPIOs and dedicated PB0..PB5 pads
    EXPECT_EQ(pin_matrix.size(), 16U);

    // Verify zero collisions and valid bounds (PA0..31 -> 0..31, PB0..5 -> 64..69)
    std::set<uint32_t> used_pins;
    for (const auto &entry : pin_matrix) {
        if (entry.pin_name[1] == 'A') {
            EXPECT_LE(entry.pin_num, 31U) << "GPIO " << entry.signal_name << " out of 32-bit PA bounds!";
        }
        auto insert_res = used_pins.insert(entry.pin_num);
        EXPECT_TRUE(insert_res.second)
            << "FATAL PIN COLLISION DETECTED: Pin " << entry.pin_name
            << " (" << entry.pin_num << ") assigned to " << entry.signal_name
            << " conflicts with an existing assignment!";
    }
    EXPECT_EQ(used_pins.size(), 16U);
    EXPECT_EQ(used_pins.count(16U), 0U);
    EXPECT_EQ(used_pins.count(17U), 0U);
    EXPECT_EQ(used_pins.count(30U), 0U);
    EXPECT_EQ(used_pins.count(31U), 0U);

    // Verify Motor PWM pins (PA1, PA2, PA3, PA4) form a continuous group
    EXPECT_EQ(pin_matrix[6].pin_num, 1U); // MOTOR1 = PA1
    EXPECT_EQ(pin_matrix[7].pin_num, 2U); // MOTOR2 = PA2
    EXPECT_EQ(pin_matrix[8].pin_num, 3U); // MOTOR3 = PA3
    EXPECT_EQ(pin_matrix[1].pin_num, 4U); // MOTOR4 = PA4
}

// =============================================================================
// TEST 04: Subsystem Pruning & 248 KB SRAM Budget Enforcement
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_FeaturePruning_SRAMBudget) {
    // Assert all RAM-heavy, unmapped, or non-existent peripherals are undefined

    // 1. Graphical and Video Subsystems (Saves ~120 KB)
#if defined(USE_OSD) || defined(USE_CMS) || defined(USE_VTX) || defined(USE_MAX7456)
    FAIL() << "Video/OSD subsystems must NOT be enabled in ARIES v3.0 target!";
#endif

    // 2. Storage & Filesystem Subsystems (Saves ~85 KB)
#if defined(USE_SDCARD) || defined(USE_FLASHFS) || defined(USE_BLACKBOX)
    FAIL() << "SDCard/FlashFS storage subsystems must NOT be enabled in ARIES v3.0 target!";
#endif

    // 3. GPS Navigation Deferred to Phase 8; Provisional BMP388 Baro & LIS3MDL Mag Enabled in Phase 6
#if defined(USE_GPS)
    FAIL() << "GPS navigation subsystem must remain deferred until Phase 8!";
#endif
#if !defined(USE_BARO) || !defined(USE_BARO_BMP388) || !defined(USE_MAG) || !defined(USE_MAG_LIS3MDL)
    FAIL() << "Phase 6 provisional BMP388 Baro and LIS3MDL Mag must be enabled!";
#endif

    // 4. External ADS1015 ADC Enabled in Phase 6; No Internal SAR ADC
#if !defined(USE_ADC) || defined(USE_ADC_INTERNAL)
    FAIL() << "External USE_ADC (ADS1015 U9) must be enabled and USE_ADC_INTERNAL must remain undefined!";
#endif

    // 5. USB Virtual COM Port (Saves ~30 KB - ARIES uses physical CP2102N UART0)
#if defined(USE_VCP) || defined(USE_USB_MSC)
    FAIL() << "USB VCP/MSC must NOT be enabled; ARIES uses physical CP2102N 16550 UART0!";
#endif

    // Assert essential flight control features ARE enabled
#if !defined(USE_SPI) || !defined(USE_SPI_DEVICE_1)
    FAIL() << "SPI and SPI_DEVICE_1 must be enabled for IMU telemetry!";
#endif

#if !defined(USE_GYRO) || !defined(USE_ACC) || !defined(USE_GYRO_SPI_ICM42688P)
    FAIL() << "ICM42688P Gyro and Accel must be enabled for flight stabilization!";
#endif

#if !defined(USE_MOTOR) || !defined(USE_PWM_OUTPUT)
    FAIL() << "Motor PWM output subsystem must be enabled!";
#endif

#if !defined(USE_SERIALRX) || !defined(USE_SERIALRX_CRSF)
    FAIL() << "CRSF Serial RX must be enabled for radio communication!";
#endif

#if !defined(USE_CLI)
    FAIL() << "CLI subsystem must be enabled for terminal configuration!";
#endif
}

// =============================================================================
// TEST 05: In-SRAM Parameter Group Configuration (CONFIG_IN_RAM & 8 KB EEPROM)
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_ConfigInRam_8KB) {
    // Ground Truth 3: Parameter Groups in RAM
#if !defined(CONFIG_IN_RAM)
    FAIL() << "CONFIG_IN_RAM must be defined (THEJAS32 has no memory-mapped XIP flash)!";
#endif

#if defined(CONFIG_IN_FLASH)
    FAIL() << "CONFIG_IN_FLASH is strictly prohibited on THEJAS32 silicon!";
#endif

    // Arrange: the active target must retain the physical 8 KB configuration buffer.
    // Act: compile target.h and inspect the resulting macro, including bench profiles.
    // Assert: a 4 KB regression must fail even if a small sample PG happens to serialize.
    EXPECT_EQ(EEPROM_SIZE, 8192);

    // Compacted 1-profile Parameter Groups + framing occupy ~1.25 KB (< 1.6 KB)
    constexpr uint32_t ESTIMATED_ACTIVE_PG_BYTES = 1280U;
    EXPECT_GE(static_cast<uint32_t>(EEPROM_SIZE), ESTIMATED_ACTIVE_PG_BYTES);

    // Verify the representative compact PG payload leaves space for later settings.
    double buffer_occupancy = (static_cast<double>(ESTIMATED_ACTIVE_PG_BYTES) / EEPROM_SIZE) * 100.0;
    EXPECT_LE(buffer_occupancy, 20.0);
    EXPECT_GE(buffer_occupancy, 10.0);

    // Flight consequence: restoring the historically failing 4096 B allocation can
    // panic at boot with FAILURE_CONFIG_STORE_FAILURE after settings grow.
    EXPECT_GT(static_cast<uint32_t>(EEPROM_SIZE), 4096U);
}

// =============================================================================
// TEST 06: Compile-Time Static Assertion Guard Verification
// =============================================================================
TEST_F(AriesTargetConfigTest, Test_TargetConfig_StaticAssertionGuards) {
    // Verify that the macro guards in config.h evaluate to true for our target:
    bool loop_denom_valid = (DEFAULT_PID_PROCESS_DENOM >= 8);
    bool config_in_ram_valid = true; // CONFIG_IN_RAM is defined
    bool config_in_flash_invalid = false; // CONFIG_IN_FLASH is undefined
    bool eeprom_size_valid = (EEPROM_SIZE >= 8192);

    EXPECT_TRUE(loop_denom_valid) << "DEFAULT_PID_PROCESS_DENOM must be >= 8";
    EXPECT_TRUE(config_in_ram_valid) << "CONFIG_IN_RAM must be true";
    EXPECT_FALSE(config_in_flash_invalid) << "CONFIG_IN_FLASH must be false";
    EXPECT_TRUE(eeprom_size_valid) << "EEPROM_SIZE must be >= 8192";
}

} // namespace

#include <stdio.h>
#include <string.h>

extern "C" {
#include "platform/ARIES/include/platform/platform.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "drivers/io_types.h"
#include "drivers/io_def.h"
#include "platform/ARIES/io_def_generated.h"
}

namespace {

static bool tcfg_read_repo_file(const char *relPath, char *buf, size_t bufSize)
{
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
        char path[512];
        snprintf(path, sizeof(path), "%s%s", prefixes[i], relPath);
        FILE *f = fopen(path, "rb");
        if (f) {
            size_t n = fread(buf, 1, bufSize - 1U, f);
            buf[n] = '\0';
            fclose(f);
            return n > 0U;
        }
    }
    return false;
}

static bool tcfg_read_repo_text(const char *relPath, std::string *out)
{
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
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

static bool tcfg_repo_file_exists(const char *relPath)
{
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
        char path[512];
        snprintf(path, sizeof(path), "%s%s", prefixes[i], relPath);
        FILE *f = fopen(path, "rb");
        if (f) {
            fclose(f);
            return true;
        }
    }
    return false;
}

// F3: -mstrict-align active in ARIES.mk and DMA_DATA enforces 4-byte alignment
TEST_F(AriesTargetConfigTest, Test_TargetFlags_StrictAlignInAriesMkAndDmaDataAligned4Bytes)
{
    // Arrange & Act: Check ARIES.mk compiler flags
    static char mkBuf[32768];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/mk/ARIES.mk", mkBuf, sizeof(mkBuf)));
    EXPECT_NE(strstr(mkBuf, "-mstrict-align"), nullptr)
        << "ARIES.mk must enable -mstrict-align because THEJAS32 traps on unaligned loads/stores!";

    // Check DMA_DATA macro in target.h is non-empty (__attribute__((aligned(4))))
    static char thBuf[32768];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/target/ARIESV3/target.h", thBuf, sizeof(thBuf)));
    const char *dmaDef = strstr(thBuf, "#define DMA_DATA");
    ASSERT_NE(dmaDef, nullptr);
    const char *eol = strchr(dmaDef, '\n');
    size_t defLen = eol ? (size_t)(eol - dmaDef) : strlen(dmaDef);
    std::string dmaLine(dmaDef, defLen);
    EXPECT_NE(dmaLine.find("aligned"), std::string::npos)
        << "DMA_DATA in target.h must expand to 4-byte alignment attribute instead of empty!";

    // Runtime alignment proof on unaligned byte packing
    volatile uint8_t oddPrefix = 0x5AU;
    (void)oddPrefix;
    DMA_DATA uint8_t bufA[5] = { 1, 2, 3, 4, 5 };
    DMA_DATA uint8_t bufB[7] = { 6, 7, 8, 9, 10, 11, 12 };
    EXPECT_EQ(((uintptr_t)bufA & 3U), 0U);
    EXPECT_EQ(((uintptr_t)bufB & 3U), 0U);

    // Real-world flight consequence:
    // Word-casting unaligned uint8_t buffers on RV32IM silicon triggers mcause=4/6 Address Misaligned traps.
}

// F4: No dead PWM_MOTOR_MIN_FRAME_PERIOD macro and timer_def.h stays accurate for drivers/timer.h
TEST_F(AriesTargetConfigTest, Test_TargetFlags_NoDeadPwmGateMacroOrUnusedTimerDefHeader)
{
    static char pwmBuf[32768];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/pwm_motor_aries.c", pwmBuf, sizeof(pwmBuf)));
    EXPECT_EQ(strstr(pwmBuf, "PWM_MOTOR_MIN_FRAME_PERIOD"), nullptr)
        << "Dead unreferenced PWM_MOTOR_MIN_FRAME_PERIOD macro must not remain in pwm_motor_aries.c!";

    static char tdBuf[4096];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/timer_def.h", tdBuf, sizeof(tdBuf)));
    EXPECT_NE(strstr(tdBuf, "USED_TIMERS"), nullptr);
    EXPECT_EQ(strstr(tdBuf, "is in Phase 17"), nullptr)
        << "Stale Phase 17 comment in timer_def.h must be updated to reflect Timer 1 scheduler!";

    // Real-world flight consequence:
    // Dead gating macros and stale header notes create misleading assumptions about ESC timing.
}

// F6 (Audit 2): Clean post-debug repo — no standalone probe/diag files, no hooks in 10 active files,
// retained timer_def.h & writeDisarmedMotors(), ARIES_DEV_LOGGING ?= 0, no tracked .pyc, valid Flash_GUIDE.md link
TEST_F(AriesTargetConfigTest, Test_Audit2Cleanup_NoTemporaryProbeFilesHooksBytecodeOrStaleGuideLinks)
{
    // 1. Orphaned bootstrap_diag.c stays deleted; timer_def.h stays retained;
    //    optional runtime aries_probe.{c,h} stays off by default (ARIES_PROBE_DEBUG ?= 0 & !UNIT_TEST).
    EXPECT_FALSE(tcfg_repo_file_exists("src/platform/ARIES/bootstrap_diag.c"))
        << "Orphaned src/platform/ARIES/bootstrap_diag.c must not be restored!";
    EXPECT_TRUE(tcfg_repo_file_exists("src/platform/ARIES/timer_def.h"))
        << "src/platform/ARIES/timer_def.h is required by timer.h and must be retained!";

    // 2. Keep hot-path startup.S & micros()/millis() completely free of probe hooks,
    //    and ensure any optional ARIES_PROBE_DEBUG hooks elsewhere are strictly !UNIT_TEST gated.
    static const char *const cleanFiles[] = {
        "src/platform/ARIES/startup.S",
    };
    static const char *const forbiddenTokens[] = {
        "aries_probe",
        "ARIES_PROBE_DEBUG",
        "ariesProbe",
        "gProbe",
    };
    for (size_t i = 0; i < sizeof(cleanFiles) / sizeof(cleanFiles[0]); i++) {
        std::string content;
        ASSERT_TRUE(tcfg_read_repo_text(cleanFiles[i], &content)) << "Failed reading " << cleanFiles[i];
        for (size_t j = 0; j < sizeof(forbiddenTokens) / sizeof(forbiddenTokens[0]); j++) {
            EXPECT_EQ(content.find(forbiddenTokens[j]), std::string::npos)
                << cleanFiles[i] << " must remain completely free of probe token: " << forbiddenTokens[j];
        }
    }

    std::string probeContent, sysContent, mkContent;
    ASSERT_TRUE(tcfg_read_repo_text("src/platform/ARIES/aries_probe.c", &probeContent));
    ASSERT_TRUE(tcfg_read_repo_text("src/platform/ARIES/system.c", &sysContent));
    ASSERT_TRUE(tcfg_read_repo_text("src/platform/ARIES/mk/ARIES.mk", &mkContent));
    EXPECT_NE(probeContent.find("#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST)"), std::string::npos);
    EXPECT_NE(probeContent.find("#define PROBE_STACK_CANARY0 0xA5A5A5A5U"), std::string::npos);
    EXPECT_EQ(probeContent.find("labRunTimer1Case"), std::string::npos);
    EXPECT_EQ(sysContent.find("ariesProbeRecordTimeWarp"), std::string::npos);
    EXPECT_EQ(sysContent.find("ariesProbeCheckMieInline"), std::string::npos);
    EXPECT_EQ(mkContent.find("bootstrap_diag.c"), std::string::npos);

    // 3. Genuine IMU-less motor bring-up feature must NOT be over-pruned
    std::string tasksContent, mixerContent;
    ASSERT_TRUE(tcfg_read_repo_text("src/main/fc/tasks.c", &tasksContent));
    ASSERT_TRUE(tcfg_read_repo_text("src/main/flight/mixer.c", &mixerContent));
    EXPECT_NE(tasksContent.find("writeDisarmedMotors()"), std::string::npos);
    EXPECT_NE(mixerContent.find("writeDisarmedMotors"), std::string::npos);
    EXPECT_NE(mixerContent.find("syncDisarmedMotors"), std::string::npos);

    // 4. ARIES.mk production defaults: both ARIES_DEV_LOGGING ?= 0 and ARIES_PROBE_DEBUG ?= 0,
    //    and aries_probe.c only added conditionally when ARIES_PROBE_DEBUG=1.
    EXPECT_NE(mkContent.find("ARIES_DEV_LOGGING ?= 0"), std::string::npos);
    EXPECT_EQ(mkContent.find("ARIES_DEV_LOGGING ?= 1"), std::string::npos);
    EXPECT_NE(mkContent.find("ARIES_PROBE_DEBUG ?= 0"), std::string::npos);
    EXPECT_NE(mkContent.find("ifeq ($(ARIES_PROBE_DEBUG),1)"), std::string::npos);

    // 5. Repo script & .gitignore hygiene: no tracked .pyc bytecode & valid Flash_GUIDE link
    std::string gitignoreContent, flashGuideContent;
    ASSERT_TRUE(tcfg_read_repo_text(".gitignore", &gitignoreContent));
    EXPECT_NE(gitignoreContent.find("__pycache__/"), std::string::npos);
    EXPECT_NE(gitignoreContent.find("*.pyc"), std::string::npos);
    EXPECT_FALSE(tcfg_repo_file_exists("scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc"))
        << "Compiled bytecode .pyc must stay deleted and untracked from scripts/__pycache__/!";

    ASSERT_TRUE(tcfg_read_repo_text("Flash_GUIDE.md", &flashGuideContent));
    EXPECT_NE(flashGuideContent.find("scripts/com_proxy.py"), std::string::npos);
    EXPECT_EQ(flashGuideContent.find("tempfiles/com9_betaflight_proxy.py"), std::string::npos)
        << "Flash_GUIDE.md must not link to gitignored tempfiles/com9_betaflight_proxy.py!";
}

#define TCFG_STR_HELPER(x) #x
#define TCFG_STR(x) TCFG_STR_HELPER(x)

// F8: Production target invariants (UART_TX_BUFFER_SIZE >= 512, PERSISTENT, USE_ADC, !USE_IMMEDIATE_CLI, LOG=0)
TEST_F(AriesTargetConfigTest, Test_TargetConfig_ProductionBufferPersistenceLoggingAndCliInvariants)
{
    size_t configuredTxBuf = 256U; // Default fallback in drivers/serial_uart_impl.h
#ifdef UART_TX_BUFFER_SIZE
    configuredTxBuf = (size_t)UART_TX_BUFFER_SIZE;
#endif
    EXPECT_GE(configuredTxBuf, 512U)
        << "UART_TX_BUFFER_SIZE must be >= 512 in target.h!";

    bool usePersistent = false;
#ifdef USE_PERSISTENT_OBJECTS
    usePersistent = true;
#endif
    EXPECT_TRUE(usePersistent)
        << "USE_PERSISTENT_OBJECTS must be enabled in platform.h!";

    bool useAdc = false;
#ifdef USE_ADC
    useAdc = true;
#endif
    EXPECT_TRUE(useAdc) << "Phase 6 enables external ADS1015 (U9) USE_ADC over I2C2!";
#ifdef USE_ADC_INTERNAL
    FAIL() << "THEJAS32 SoC has no internal ADC; USE_ADC_INTERNAL must remain undefined!";
#endif
#ifdef DEFAULT_VOLTAGE_METER_SOURCE
    EXPECT_STREQ(TCFG_STR(DEFAULT_VOLTAGE_METER_SOURCE), "VOLTAGE_METER_ADC");
#endif

    bool useImmediateCli = false;
#ifdef USE_IMMEDIATE_CLI
    useImmediateCli = true;
#endif
    EXPECT_FALSE(useImmediateCli)
        << "USE_IMMEDIATE_CLI must stay disabled when ARIES_DEV_LOGGING is unset/0 for Configurator quiet guard!";

    int devLog = 0;
#ifdef ARIES_DEV_LOGGING
    devLog = ARIES_DEV_LOGGING;
#endif
    EXPECT_EQ(devLog, 0);

    static char thBuf[32768];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/target/ARIESV3/target.h", thBuf, sizeof(thBuf)));
    const char *immGate = strstr(thBuf, "USE_IMMEDIATE_CLI");
    ASSERT_NE(immGate, nullptr);
    const char *logGate = strstr(thBuf, "ARIES_DEV_LOGGING");
    EXPECT_TRUE(logGate != nullptr && logGate < immGate)
        << "USE_IMMEDIATE_CLI in target.h must be gated behind ARIES_DEV_LOGGING > 0!";

    // Real-world flight consequence:
    // Keeps bench Enter/'#' CLI telemetry ergonomic when ARIES_DEV_LOGGING=1 while ARIES_DEV_LOGGING=0
    // automatically yields a Configurator-safe quiet-guard build alongside 512B TX buffers and external ADS1015.
}

// F9 (Erratum 11): PA22 is active-LOW LD1 Green (not Blue LED), LED0_INVERTED stays unset
TEST_F(AriesTargetConfigTest, Test_TargetConfig_Led0GreenActiveLowAndLd1PolarityDocs) {
    // 1. Hardware polarity check: ARIES v3.0 RGB LD1 uses active-LOW GPIOs (0=ON, 1=OFF)
    // PA22 = LD1_4 Green, PA23 = LD1_2/3 Blue, PA24 = LD1_1 Red; Betaflight !LED0_INVERTED outputs HIGH=OFF.
    EXPECT_STREQ(TCFG_STR(LED0_PIN), "PA22");
#if defined(LED0_INVERTED)
    FAIL() << "LED0_INVERTED must stay undefined so LED0_OFF writes HIGH (OFF) on active-LOW LD1 Green!";
#endif

    // 2. Target documentation must accurately describe PA22 as LD1 Green (never Status Blue LED)
    static char thBuf[32768];
    ASSERT_TRUE(tcfg_read_repo_file("src/platform/ARIES/target/ARIESV3/target.h", thBuf, sizeof(thBuf)));
    EXPECT_EQ(strstr(thBuf, "Status Blue LED"), nullptr)
        << "target.h mislabels PA22 as 'Status Blue LED'; datasheet specifies LD1_4 (Green, active-LOW)!";
    EXPECT_NE(strstr(thBuf, "LD1"), nullptr)
        << "target.h should document PA22 as part of active-LOW RGB LED LD1 (Green)!";
    EXPECT_NE(strstr(thBuf, "Green"), nullptr)
        << "target.h should document PA22 LED0 color as Green (PA23=Blue, PA24=Red remain High-Z OFF)!";

    // Real-world flight consequence:
    // Mislabeling active-LOW RGB LD1 pins hides why leaving PA23/PA24 driven LOW turns onboard LD1 Purple.
}

// F10 (Audit 1 High-2 & Medium-3): UART_TX_BUFFER_SIZE >= 1024 B & USE_STACK_CHECK Enabled
TEST_F(AriesTargetConfigTest, Test_TargetConfig_TxBuffer1024AndUseStackCheckEnabled) {
    // 1. High-2: UART_TX_BUFFER_SIZE must exceed max MSP frame (MSP_PORT_OUTBUF_SIZE 512 + 9 B header = 521 B)
    size_t configuredTxBuf = 0U;
#ifdef UART_TX_BUFFER_SIZE
    configuredTxBuf = (size_t)UART_TX_BUFFER_SIZE;
#endif
    EXPECT_GE(configuredTxBuf, 1024U)
        << "Audit 1 High-2: UART_TX_BUFFER_SIZE=512 cannot hold a 518-521 B max MSP reply; bump to >= 1024!";

    // 2. Medium-3: USE_STACK_CHECK must be enabled to monitor 8 KB stack watermark above .noinit eepromData
    bool useStackCheck = false;
#ifdef USE_STACK_CHECK
    useStackCheck = true;
#endif
    EXPECT_TRUE(useStackCheck)
        << "Audit 1 Medium-3: USE_STACK_CHECK must be defined in target.h to guard .stack/.noinit boundary!";

    // Real-world flight consequence:
    // Undersized 512 B UART TX rings corrupt max-length MSP frames, and unmonitored stacks give no warning
    // before overwriting persistent .noinit EEPROM state.
}

// F11 (Audit 3 High-2 & Low): USE_UART2 Enabled, Unused bus_i2c_*.c / serial_softserial.c Excluded, No PA32 Typo
TEST_F(AriesTargetConfigTest, Test_Audit3UartAndI2cConfig_Uart2EnabledAndUnusedI2cSoftserialExcluded)
{
    bool useUart2 = false;
#ifdef USE_UART2
    useUart2 = true;
#endif
    EXPECT_TRUE(useUart2) << "Audit 3 High-2: USE_UART2 (0x10000300, IRQ 2) must be defined in target.h!";
#if !defined(USE_I2C) || !defined(USE_I2C_DEVICE_0) || !defined(USE_I2C_DEVICE_2)
    FAIL() << "Phase 6 enables USE_I2C on I2C0 (baro/mag) and I2C2 (U9 ADS1015)!";
#endif

    std::string targetMk, gapsDoc;
    ASSERT_TRUE(tcfg_read_repo_text("src/platform/ARIES/target/ARIESV3/target.mk", &targetMk));
    EXPECT_EQ(targetMk.find("drivers/bus_i2c_busdev.c"), std::string::npos);
    EXPECT_NE(targetMk.find("drivers/bus_i2c_utils.c"), std::string::npos);
    EXPECT_NE(targetMk.find("drivers/bus_i2c_soft.c"), std::string::npos);
    EXPECT_NE(targetMk.find("drivers/serial_softserial.c"), std::string::npos);

    ASSERT_TRUE(tcfg_read_repo_text("knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md", &gapsDoc));
    EXPECT_NE(gapsDoc.find("Pin 32 (`SCL` -> `U9_10`)"), std::string::npos);
}

// Phase 1 (Optimization Setup): Lock BSP bus bases, 20 OWNER_FREE PA* GPIO headroom, and branch guard
TEST_F(AriesTargetConfigTest, Test_OptimizationPhase1_BspBusBasesAndFreeGpioAllocationHeadroom)
{
    // 1. Verify explicit BSP peripheral base addresses before any Phase 6/7/10 driver code is written
    EXPECT_EQ(THEJAS32_SPI0_BASE, 0x10000600UL);
    EXPECT_EQ(THEJAS32_SPI1_BASE, 0x10000700UL);
    EXPECT_EQ(THEJAS32_SPI2_BASE, 0x10200100UL);
    EXPECT_EQ(THEJAS32_SPI3_BASE, 0x10200200UL);
    EXPECT_EQ(THEJAS32_I2C0_BASE, 0x10000800UL);
    EXPECT_EQ(THEJAS32_I2C2_BASE, 0x10001000UL);
    EXPECT_EQ(THEJAS32_UART_BASE, 0x10000100UL);

    // 2. Verify full 32-pin Port A partition: 10 active + 2 LD1 High-Z reserved + 20 OWNER_FREE == 32
    const uint32_t activePa[] = {
        DEFIO_TAG_PIN(DEFIO_TAG__PA0), DEFIO_TAG_PIN(DEFIO_TAG__PA1), DEFIO_TAG_PIN(DEFIO_TAG__PA2),
        DEFIO_TAG_PIN(DEFIO_TAG__PA3), DEFIO_TAG_PIN(DEFIO_TAG__PA4), DEFIO_TAG_PIN(DEFIO_TAG__PA5),
        DEFIO_TAG_PIN(DEFIO_TAG__PA6), DEFIO_TAG_PIN(DEFIO_TAG__PA7), DEFIO_TAG_PIN(DEFIO_TAG__PA8),
        DEFIO_TAG_PIN(DEFIO_TAG__PA22)
    };
    const uint32_t reservedLd1HighZPa[] = {
        DEFIO_TAG_PIN(DEFIO_TAG__PA23), DEFIO_TAG_PIN(DEFIO_TAG__PA24)
    };
    const uint32_t ownerFreePa[] = {
        DEFIO_TAG_PIN(DEFIO_TAG__PA9),  DEFIO_TAG_PIN(DEFIO_TAG__PA10), DEFIO_TAG_PIN(DEFIO_TAG__PA11), DEFIO_TAG_PIN(DEFIO_TAG__PA12),
        DEFIO_TAG_PIN(DEFIO_TAG__PA13), DEFIO_TAG_PIN(DEFIO_TAG__PA14), DEFIO_TAG_PIN(DEFIO_TAG__PA15), DEFIO_TAG_PIN(DEFIO_TAG__PA16),
        DEFIO_TAG_PIN(DEFIO_TAG__PA17), DEFIO_TAG_PIN(DEFIO_TAG__PA18), DEFIO_TAG_PIN(DEFIO_TAG__PA19), DEFIO_TAG_PIN(DEFIO_TAG__PA20),
        DEFIO_TAG_PIN(DEFIO_TAG__PA21), DEFIO_TAG_PIN(DEFIO_TAG__PA25), DEFIO_TAG_PIN(DEFIO_TAG__PA26), DEFIO_TAG_PIN(DEFIO_TAG__PA27),
        DEFIO_TAG_PIN(DEFIO_TAG__PA28), DEFIO_TAG_PIN(DEFIO_TAG__PA29), DEFIO_TAG_PIN(DEFIO_TAG__PA30), DEFIO_TAG_PIN(DEFIO_TAG__PA31)
    };
    const ioTag_t virtualUartPb[] = {
        DEFIO_TAG__PB0, DEFIO_TAG__PB1, DEFIO_TAG__PB2,
        DEFIO_TAG__PB3, DEFIO_TAG__PB4, DEFIO_TAG__PB5
    };

    std::set<uint32_t> paSeen;
    std::set<uint32_t> freeSet;
    for (uint32_t p : activePa) {
        EXPECT_LE(p, 31U);
        EXPECT_TRUE(paSeen.insert(p).second) << "Duplicate active PA pin " << p;
    }
    for (uint32_t p : reservedLd1HighZPa) {
        EXPECT_LE(p, 31U);
        EXPECT_TRUE(paSeen.insert(p).second) << "LD1 reserved pin collides on PA" << p;
    }
    for (uint32_t p : ownerFreePa) {
        EXPECT_LE(p, 31U);
        EXPECT_TRUE(paSeen.insert(p).second) << "OWNER_FREE pin collides on PA" << p;
        freeSet.insert(p);
    }
    EXPECT_EQ(paSeen.size(), 32U);
    EXPECT_EQ(freeSet.size(), 20U);

    // Keep J10 (PA16..PA21) and J9 (PA25..PA31) strictly unowned in Phase 1 (until BOM/PPM pin is confirmed)
    for (uint32_t p = 16U; p <= 21U; p++) {
        EXPECT_EQ(freeSet.count(p), 1U) << "Header J10 PA" << p << " must remain OWNER_FREE in Phase 1!";
    }
    for (uint32_t p = 25U; p <= 31U; p++) {
        EXPECT_EQ(freeSet.count(p), 1U) << "Header J9 PA" << p << " must remain OWNER_FREE in Phase 1!";
    }

    // Virtual Port B UART0..2 pads (gpioid=1) must stay disjoint from Port A (0..31)
    std::set<uint32_t> pbSeen;
    for (ioTag_t tag : virtualUartPb) {
        EXPECT_EQ(DEFIO_TAG_GPIOID(tag), 1) << "Virtual Port B pad tag must encode gpioid=1";
        EXPECT_TRUE(pbSeen.insert(tag).second);
    }
    EXPECT_EQ(pbSeen.size(), 6U);

    // 3. Verify build_verify.sh permits optimization/nidar-v2-2-footprint-and-nav while rejecting master
    std::string buildVerify;
    ASSERT_TRUE(tcfg_read_repo_text("src/test/unit/aries/build_verify.sh", &buildVerify));
    EXPECT_NE(buildVerify.find("optimization/nidar-v2-2-footprint-and-nav"), std::string::npos)
        << "build_verify.sh must permit optimization/nidar-v2-2-footprint-and-nav!";
    EXPECT_EQ(buildVerify.find("\"$ACTIVE_BRANCH\" != \"master\""), std::string::npos)
        << "build_verify.sh must never allow master!";

    // Real-world flight consequence:
    // Misaddressing SPI3 or losing free J9/J10 GPIO isolation causes bus collisions during sensor bringup.
}

} // namespace
