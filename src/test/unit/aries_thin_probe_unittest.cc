/*
 * Test Suite: C-DAC ARIES v3.0 Thin Silicon Debug Probe Specification (Phase 2)
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 242 KB safe SRAM)
 *
 * References & Citations:
 *   - knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md
 *   - knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md (Phase 2)
 *   - src/platform/ARIES/aries_probe.c
 *   - src/platform/ARIES/include/platform/aries_probe.h
 *   - src/platform/ARIES/system.c (handle_trap_panic)
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "build/debug.h"
#include "drivers/io.h"
#include "drivers/serial_uart.h"
#include "drivers/time.h"
#include "platform/ARIES/include/platform/aries_probe.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "aries_host_mmio.h"

uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);
}

// Linker symbols referenced by aries_probe.c for stack canary & code integrity check
extern "C" {
uint32_t _stext[4] = { 0x00000013U, 0U, 0U, 0U };
uint32_t _sstack[4] = { 0U, 0U, 0U, 0U };
uint32_t _estack[1] = { 0U };
}

namespace {

std::string tp_uart_log(void)
{
    return std::string(thejas32_host_early_uart_log, thejas32_host_early_uart_len);
}

void tp_uart_clear(void)
{
    thejas32_host_early_uart_len = 0U;
    thejas32_host_early_uart_log[0] = '\0';
}

std::string tp_queued_uart_data(const serialPort_t &port)
{
    std::string result;
    for (unsigned offset = port.txBufferTail; offset != port.txBufferHead;
         offset = (offset + 1U) % port.txBufferSize) {
        result += static_cast<char>(port.txBuffer[offset]);
    }
    return result;
}

bool tp_read_repo_text(const char *relPath, std::string *out)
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

class AriesThinProbeTest : public ::testing::Test {
protected:
    serialPort_t *openUart0()
    {
        serialPinConfig_t pins{};
        pins.ioTagTx[0] = DEFIO_TAG_E__PA30;
        pins.ioTagRx[0] = DEFIO_TAG_E__PA31;
        uartPinConfigure(&pins);
        return uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200, MODE_RXTX, SERIAL_NOT_INVERTED);
    }

    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        IOConfigGPIO(IOGetByTag(DEFIO_TAG(PA22)), IOCFG_OUT_PP);
        memset(_sstack, 0, sizeof(_sstack));
        memset(debug, 0, sizeof(debug));
        gAriesI2c2Diag = {};
        tp_uart_clear();
    }

    void TearDown() override
    {
    }
};

} // namespace

namespace {

// =============================================================================
// TEST 01: Thin Probe Struct Bounds & Closed Hook Removal Across Core Firmware
// =============================================================================
TEST_F(AriesThinProbeTest, Test_01_ThinProbeFootprintAndZeroClosedHooksInFirmware)
{
    // 1. State struct shrinks from 1,704 B down to <= 48 B; stack canary remains 0xA5A5A5A5U
    EXPECT_LE(sizeof(thinProbe_t), 48U);
    EXPECT_EQ(PROBE_STACK_CANARY0, 0xA5A5A5A5U);

    // 2. Closed probe hooks must be completely stripped from core files
    static const char *const fullyCleanFiles[] = {
        "src/main/cli/cli.c",
        "src/main/msp/msp_serial.c",
        "src/main/scheduler/scheduler.c",
        "src/main/io/serial.c",
        "src/platform/ARIES/pwm_motor_aries.c",
    };
    for (const char *path : fullyCleanFiles) {
        std::string txt;
        ASSERT_TRUE(tp_read_repo_text(path, &txt)) << "Failed reading " << path;
        EXPECT_EQ(txt.find("aries_probe"), std::string::npos) << path << " still includes aries_probe";
        EXPECT_EQ(txt.find("ariesProbe"), std::string::npos) << path << " still calls ariesProbe*";
        EXPECT_EQ(txt.find("ARIES_PROBE_DEBUG"), std::string::npos) << path << " still checks ARIES_PROBE_DEBUG";
    }

    // 3. UART0 ISR/reconfig/poll hooks & gProbeFastArmed stripped from serial_uart_aries.c; only UART1/2 err counter kept
    std::string uartSrc;
    ASSERT_TRUE(tp_read_repo_text("src/platform/ARIES/serial_uart_aries.c", &uartSrc));
    for (const char *tok : {
        "ariesProbeRecordUartReconfig",
        "ariesProbeRecordUart0IsrEntry",
        "ariesProbeRecordUart0IsrDone",
        "ariesProbeRecordUartPollTick",
        "ariesProbeRecordUartRxByte",
        "ariesProbeRecordUartTxBytes",
        "ariesProbeRecordUart1Event",
        "gProbeFastArmed",
    }) {
        EXPECT_EQ(uartSrc.find(tok), std::string::npos) << "Closed hook still in serial_uart_aries.c: " << tok;
    }
    EXPECT_NE(uartSrc.find("ariesProbeRecordBusErr"), std::string::npos);

    // 4. system.c & tasks.c strip old dump/breadcrumb/lab bloat; aries_probe.c retains !UNIT_TEST gate
    std::string sysSrc, tasksSrc, probeSrc;
    ASSERT_TRUE(tp_read_repo_text("src/platform/ARIES/system.c", &sysSrc));
    ASSERT_TRUE(tp_read_repo_text("src/main/fc/tasks.c", &tasksSrc));
    ASSERT_TRUE(tp_read_repo_text("src/platform/ARIES/aries_probe.c", &probeSrc));

    EXPECT_EQ(sysSrc.find("ariesProbeDumpReport"), std::string::npos);
    EXPECT_EQ(sysSrc.find("ariesProbeRunSiliconLab"), std::string::npos);
    EXPECT_EQ(sysSrc.find("ariesProbeRecordTrap"), std::string::npos);
    EXPECT_EQ(sysSrc.find("ariesProbeRecordIrq"), std::string::npos);
    EXPECT_EQ(tasksSrc.find("ariesProbeBreadcrumb"), std::string::npos);
    EXPECT_NE(probeSrc.find("#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST)"), std::string::npos);
    EXPECT_EQ(probeSrc.find("ariesProbeDumpReport"), std::string::npos);

    // Real-world flight consequence:
    // Retaining closed 1,704 B rings & 4,268 B formatter wastes ~11 KB SRAM in PROBE=1 bench builds.
}

// =============================================================================
// TEST 02: Always-On handle_trap_panic() Captures mtval & ra Without DumpReport
// =============================================================================
TEST_F(AriesThinProbeTest, Test_02_AlwaysOnHandleTrapPanic_PrintsMtvalAndRaCleanly)
{
    uint32_t spFrame[32] = {};
    spFrame[1] = 0x00204321U; // saved ra at 4(sp)
    THEJAS32_TIMER(1).Control = 1U;
    THEJAS32_INTR_CTRL.INTR_EN = (1UL << THEJAS32_IRQ_TIMER1);

    handle_trap(2U /* Illegal Instruction */, 0x00202200U, spFrame);

    EXPECT_EQ(thejas32_host_panic_count, 1U);
    EXPECT_EQ(THEJAS32_TIMER(1).Control, 0U);
    const std::string uartLog = tp_uart_log();
    EXPECT_NE(uartLog.find("[FATAL TRAP PANIC]"), std::string::npos);
    EXPECT_NE(uartLog.find("mcause=0x00000002"), std::string::npos);
    EXPECT_NE(uartLog.find("mepc=0x00202200"), std::string::npos);
    EXPECT_NE(uartLog.find("mtval=0x"), std::string::npos);
    EXPECT_NE(uartLog.find("ra=0x00204321"), std::string::npos);
    EXPECT_EQ(uartLog.find("[PROBE DUMP]"), std::string::npos);
}

// =============================================================================
// TEST 03: ariesProbeInit() Paints Stack Canary, Arms Timer 2 Deadman & Zeroes State
// =============================================================================
TEST_F(AriesThinProbeTest, Test_03_ThinProbeInit_ArmsCanaryAndTimer2Deadman)
{
    thejas32_host_mcycle_set(10000000ULL); // 100 ms
    ariesProbeInit();

    const thinProbe_t *st = ariesProbeGetState();
    ASSERT_NE(st, nullptr);
    EXPECT_TRUE(st->armed);
    EXPECT_FALSE(st->freezeDumped);
    EXPECT_EQ(st->lastMainMs, 100U);
    EXPECT_EQ(st->maxLoopUs, 0U);
    EXPECT_EQ(st->u1ErrCnt, 0U);
    EXPECT_EQ(st->u2ErrCnt, 0U);
    EXPECT_EQ(st->i2c0ErrCnt, 0U);
    EXPECT_EQ(st->i2c2ErrCnt, 0U);
    EXPECT_EQ(st->spi3ErrCnt, 0U);
    EXPECT_EQ(_sstack[0], PROBE_STACK_CANARY0);
    EXPECT_EQ(THEJAS32_TIMER(2).LoadCount, 25000000U);
    EXPECT_EQ(THEJAS32_TIMER(2).Control, 0x03U);
    EXPECT_NE((thejas32_intr_state.saved_en & (1UL << THEJAS32_IRQ_TIMER2)), 0U);
}

// =============================================================================
// TEST 04: Off-USB Bus Error Counters Saturate Safely & Feed MSP_DEBUG debug[0..7]
// =============================================================================
TEST_F(AriesThinProbeTest, Test_04_BusErrorCountersSaturateAndPopulateMspDebugArray)
{
    thejas32_host_mcycle_set(10000000ULL); // 100 ms
    ariesProbeInit();

    ariesProbeTickMain(100000U);
    ariesProbeRecordBusErr(PROBE_ERR_UART1);
    ariesProbeRecordBusErr(PROBE_ERR_UART1);
    ariesProbeRecordBusErr(PROBE_ERR_UART1);
    ariesProbeRecordBusErr(PROBE_ERR_UART2);
    ariesProbeRecordBusErr(PROBE_ERR_UART2);
    for (int i = 0; i < 5; i++) {
        ariesProbeRecordBusErr(PROBE_ERR_I2C0);
    }
    ariesProbeRecordBusErr(PROBE_ERR_I2C2);
    for (uint32_t i = 0; i < 70000U; i++) {
        ariesProbeRecordBusErr(PROBE_ERR_SPI3);
    }

    thejas32_host_mcycle_advance(38800ULL); // +388 us
    ariesProbeTickMain(100388U);

    const thinProbe_t *st = ariesProbeGetState();
    EXPECT_EQ(st->u1ErrCnt, 3U);
    EXPECT_EQ(st->u2ErrCnt, 2U);
    EXPECT_EQ(st->i2c0ErrCnt, 5U);
    EXPECT_EQ(st->i2c2ErrCnt, 1U);
    EXPECT_EQ(st->spi3ErrCnt, 0xFFFFU); // Saturated, never wraps to 0
    EXPECT_EQ(st->maxLoopUs, 388U);

    EXPECT_EQ(debug[0], 388);
    EXPECT_EQ(debug[2], 3);
    EXPECT_EQ(debug[3], 2);
    EXPECT_EQ(debug[4], 5);
    EXPECT_EQ(debug[5], 1);
    EXPECT_EQ(debug[6], 32767); // Clamped to int16_t max, never negative!
    EXPECT_EQ(debug[7], 1);     // Canary ok
}

// =============================================================================
// TEST 05: [HBHEX ...] Heartbeat Is Idle-Guarded & Reports Canary Corruption
// =============================================================================
TEST_F(AriesThinProbeTest, Test_05_HbHexEmission_IdleGuardedEvery5s_And_DetectsCanaryFail)
{
    thejas32_host_mcycle_set(0ULL);
    auto *port = openUart0();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    ariesProbeRecordBusErr(PROBE_ERR_UART2);
    ariesProbeRecordBusErr(PROBE_ERR_I2C2);

    // 1. Busy UART (TEMT bit 6 == 0): must NOT emit [HBHEX] even after 5.5s
    thejas32_host_mcycle_advance(550000000ULL); // +5500 ms
    THEJAS32_UART(0).UART_LSR = 0x20U;
    ariesProbeTickMain(5500000U);
    EXPECT_TRUE(tp_queued_uart_data(*port).empty());
    EXPECT_TRUE(tp_uart_log().empty());

    // 2. Idle UART (LSR = 0x60): emits exact [HBHEX] line once
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(5501000U);
    std::string uartLog = tp_queued_uart_data(*port);
    size_t pos = uartLog.find("[HBHEX ");
    ASSERT_NE(pos, std::string::npos);
    EXPECT_NE(uartLog.find(",1]\r\n", pos), std::string::npos);
    EXPECT_TRUE(tp_uart_log().empty());

    // 3. No duplicate emission at +100 ms; emits ok=0 after canary smash + 5s
    while (!port->vTable->isSerialTransmitBufferEmpty(port)) {
        const auto originalTail = port->txBufferTail;
        uartPollTx();
        ASSERT_NE(port->txBufferTail, originalTail);
    }
    thejas32_host_mcycle_advance(10000000ULL);
    ariesProbeTickMain(5601000U);
    EXPECT_TRUE(tp_queued_uart_data(*port).empty());

    _sstack[0] = 0xDEADBEEFU;
    thejas32_host_mcycle_advance(500000000ULL);
    ariesProbeTickMain(10601000U);
    EXPECT_EQ(debug[7], 0);
    EXPECT_NE(tp_queued_uart_data(*port).find(",0]\r\n"), std::string::npos);
}

TEST_F(AriesThinProbeTest, Phase7_HeartbeatDue_DefersUntilUart0SoftwareRingDrains)
{
    // Arrange the gap reproduced in phase7.log. The UART has shifted out its
    // last byte, but the software ring still holds the suffix of an MSP reply.
    serialPort_t *port = openUart0();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    THEJAS32_UART(0).UART_LSR = 0x00;
    for (uint8_t byte : {0x59, 0x74, 0x41, 0x52, 0x4d}) {
        port->vTable->serialWrite(port, byte);
    }
    ASSERT_FALSE(port->vTable->isSerialTransmitBufferEmpty(port));
    THEJAS32_UART(0).UART_LSR = 0x60;
    thejas32_host_mcycle_set(550000000ULL);

    // Act and assert. Early UART text between MSP bytes invalidates the frame.
    ariesProbeTickMain(5500000U);
    EXPECT_TRUE(tp_uart_log().empty());
    EXPECT_FALSE(port->vTable->isSerialTransmitBufferEmpty(port));
    EXPECT_EQ(tp_queued_uart_data(*port), "YtARM");

    tp_uart_clear();
    uartPollTx();
    ASSERT_TRUE(port->vTable->isSerialTransmitBufferEmpty(port));
    thejas32_host_mcycle_set(550100000ULL);
    ariesProbeTickMain(5501000U);
    EXPECT_NE(tp_queued_uart_data(*port).find("[HBHEX 5501,"), std::string::npos);
    EXPECT_TRUE(tp_uart_log().empty());
}

TEST_F(AriesThinProbeTest, I2c2ProbeQueuesBothRecordsTogetherWithoutWritingTheUart)
{
    auto *port = openUart0();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    const auto ringCapacity = port->txBufferSize;
    THEJAS32_UART(0).UART_LSR = 0x60U;
    THEJAS32_UART(0).UART_DR = 0x5aU;
    thejas32_host_mcycle_set(550000000ULL);

    // Insufficient room for the pair must not enqueue a prefix or consume the due tick.
    port->txBufferSize = 48;
    ariesProbeTickMain(5500000U);
    EXPECT_TRUE(tp_queued_uart_data(*port).empty());
    EXPECT_TRUE(tp_uart_log().empty());
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0x5aU);
    EXPECT_EQ(ariesProbeGetState()->lastHbMs, 0U);

    // Retry from near the end of the real ring to exercise a wrapped enqueue.
    port->txBufferSize = ringCapacity;
    port->txBufferTail = port->txBufferHead = ringCapacity - 12U;
    ariesProbeTickMain(5500000U);
    const auto queued = tp_queued_uart_data(*port);
    const auto hbEnd = queued.find("\r\n");
    EXPECT_EQ(queued.find("[HBHEX 5500,"), 0U);
    ASSERT_NE(hbEnd, std::string::npos);
    EXPECT_EQ(queued.substr(hbEnd + 2), "[I2C2D 0,0,0,0,0,0,0,0,0,0,0,00000000,00000000]\r\n");
    EXPECT_TRUE(tp_uart_log().empty());
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0x5aU);
    EXPECT_EQ(ariesProbeGetState()->lastHbMs, 5500U);
}

TEST_F(AriesThinProbeTest, I2c2ProbeFormatsMaximumCountersWithoutTruncation)
{
    auto *port = openUart0();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    gAriesI2c2Diag = {
        UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX,
        UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX,
        UINT8_MAX, UINT8_MAX, UINT8_MAX,
    };
    thejas32_host_mcycle_set(550000000ULL);

    ariesProbeTickMain(5500000U);
    const auto queued = tp_queued_uart_data(*port);
    const auto hbEnd = queued.find("\r\n");
    ASSERT_NE(hbEnd, std::string::npos);
    EXPECT_EQ(queued.substr(hbEnd + 2),
        "[I2C2D 4294967295,4294967295,4294967295,4294967295,4294967295,"
        "4294967295,4294967295,4294967295,4294967295,4294967295,255,000000FF,000000FF]\r\n");
    EXPECT_TRUE(tp_uart_log().empty());
}

// =============================================================================
// TEST 06: Timer 2 Deadman Latches [T2FRZ ...] Once at >= 1500 ms Stall, Defers UART0 Output & Toggles LED0
// =============================================================================
TEST_F(AriesThinProbeTest, Test_06_Timer2Deadman_TriggersOnceAt1500MsStallAndTogglesLed)
{
    serialPort_t *port = openUart0();
    ASSERT_NE(port, nullptr);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    thejas32_host_mcycle_set(10000000ULL); // 100 ms
    ariesProbeInit();
    ariesProbeTickMain(100000U);

    // Under 1500 ms: healthy, no freeze dump
    thejas32_host_mcycle_advance(100000000ULL); // +1000 ms -> 1100 ms
    ariesProbeDeadmanEval(0x00205634U, 0x00201122U, 0x0023DF00U);
    EXPECT_FALSE(ariesProbeGetState()->freezeDumped);
    EXPECT_TRUE(tp_uart_log().empty());
    EXPECT_TRUE(tp_queued_uart_data(*port).empty());

    // >= 1500 ms without tickMain: latches snapshot with ZERO raw UART output in ISR context
    thejas32_host_mcycle_advance(60000000ULL); // +600 ms -> 1700 ms (1600 ms stall)
    ariesProbeDeadmanEval(0x00205634U, 0x00201122U, 0x0023DF00U);
    EXPECT_TRUE(ariesProbeGetState()->freezeDumped);
    EXPECT_TRUE(tp_uart_log().empty());

    // Foreground tick drains the latched [T2FRZ ...] record through the idle UART0 TX ring
    ariesProbeTickMain(1700000U);
    EXPECT_NE(tp_queued_uart_data(*port).find("[T2FRZ epc=0x00205634 ra=0x00201122 sp=0x0023DF00]\r\n"), std::string::npos);

    // Subsequent Timer 2 interrupts via handle_trap do not re-print [T2FRZ], and toggle LED0 (PA22)
    tp_uart_clear();
    const uint16_t pa22Before = thejas32_host_gpio_data[1][6]; // PA22 = bank 1 pin 6
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_TIMER2);
    handle_trap(0x8000000BUL, 0x00205634U, nullptr);
    EXPECT_TRUE(tp_uart_log().empty());
    EXPECT_NE(thejas32_host_gpio_data[1][6], pa22Before);
}

// =============================================================================
// Runtime Concurrency Audit Batch 1 — RT1-03 (Non-Blocking Timer 2 ISR)
// =============================================================================

TEST_F(AriesThinProbeTest, AuditRt1_03_Timer2DeadmanIsr_NeverBlocksOrWritesRawUart0WhenBusy)
{
    // Arrange: Open UART0 with an in-flight MSP frame prefix in the software TX
    // ring and hold hardware THRE low (LSR = 0x00) to simulate a busy transmitter.
    serialPort_t *port = openUart0();
    ASSERT_NE(port, nullptr);
    thejas32_host_mcycle_set(10000000ULL); // 100 ms
    ariesProbeInit();
    ariesProbeTickMain(100000U);

    THEJAS32_UART(0).UART_LSR = 0x00U;
    THEJAS32_UART(0).UART_DR = 0x5AU;
    for (uint8_t byte : {uint8_t('$'), uint8_t('M'), uint8_t('<'), uint8_t(0x00), uint8_t(0x01)}) {
        port->vTable->serialWrite(port, byte);
    }
    const std::string expectedPrefix = tp_queued_uart_data(*port);
    ASSERT_EQ(expectedPrefix.size(), 5U);
    tp_uart_clear();
    const uint32_t fencesBefore = thejas32_host_fence_count;

    // Act: Advance past the 1500 ms deadman stall and fire the real Timer 2 IRQ.
    thejas32_host_mcycle_advance(160000000ULL); // +1600 ms
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_TIMER2);
    handle_trap(0x8000000BUL, 0x00205634U, nullptr);

    // Assert: Deadman still latches freezeDumped, performs ZERO raw UART0 polling
    // or UART_DR writes inside the ISR, avoids the 54-byte THRE spin loop, and
    // leaves the in-flight software TX ring frame intact.
    EXPECT_TRUE(ariesProbeGetState()->freezeDumped);
    EXPECT_TRUE(tp_uart_log().empty())
        << "RT1-03: Timer 2 ISR emitted blocking raw UART output: " << tp_uart_log();
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0x5AU)
        << "RT1-03: Timer 2 ISR bypassed the UART0 TX ring and wrote UART_DR directly";
    EXPECT_LT(thejas32_host_fence_count - fencesBefore, 10U)
        << "RT1-03: Timer 2 ISR executed blocking per-byte UART MMIO writes";
    EXPECT_EQ(tp_queued_uart_data(*port).substr(0, expectedPrefix.size()), expectedPrefix);

    // Second Timer 2 IRQ still toggles PA22 LED0 cleanly with zero raw UART output.
    const uint16_t pa22Before = thejas32_host_gpio_data[1][6];
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_TIMER2);
    handle_trap(0x8000000BUL, 0x00205634U, nullptr);
    EXPECT_NE(thejas32_host_gpio_data[1][6], pa22Before);
    EXPECT_TRUE(tp_uart_log().empty());
}

TEST_F(AriesThinProbeTest, AuditRt1_03_Timer2DeadmanIsr_NeverPollsRawUart0EvenWhenIdle)
{
    // Arrange: Idle UART0 (THRE | TEMT = 0x60) with empty TX ring. Even when idle,
    // synchronously polling 54 bytes of [T2FRZ ...] takes 4.69 ms on the wire at
    // 115200 baud inside the Timer 2 ISR, delaying Timer 1 PWM and UART RX IRQs.
    serialPort_t *port = openUart0();
    ASSERT_NE(port, nullptr);
    thejas32_host_mcycle_set(10000000ULL);
    ariesProbeInit();
    ariesProbeTickMain(100000U);

    THEJAS32_UART(0).UART_LSR = 0x60U;
    THEJAS32_UART(0).UART_DR = 0x33U;
    tp_uart_clear();

    // Act: Fire real Timer 2 IRQ after a 1600 ms stall.
    thejas32_host_mcycle_advance(160000000ULL);
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_TIMER2);
    handle_trap(0x8000000BUL, 0x00205634U, nullptr);

    // Assert: Snapshot is latched without blocking early-UART emission in ISR context.
    EXPECT_TRUE(ariesProbeGetState()->freezeDumped);
    EXPECT_TRUE(tp_uart_log().empty())
        << "RT1-03: Timer 2 ISR polled raw UART0 while idle (4.69 ms wire stall)";
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0x33U);

    // Real-world flight consequence:
    // Emitting [T2FRZ ...] synchronously from Timer 2 blocks all interrupts for
    // >= 4.69 ms at 115200 baud (longer if THRE stalls) and can interleave raw
    // text into an active MSP/MAVLink frame.
}

// =============================================================================
// Runtime Concurrency Audit Batch 7 — RT7-01, RT7-02 & RT7-03 (Stack Margin,
// Thin Probe Peak Coverage & Watermark Rescan Cost)
// =============================================================================

TEST_F(AriesThinProbeTest, AuditRt7_01_StackCheckLowMargin_CoversUart1CrsfInterruptChain)
{
    // Arrange: On the archived ARIESV3 ELF, a single normal UART1+CRSF RX IRQ
    // chain consumes 304 B (trap_entry 128 + handle_trap 32 + uart1_isr 32 +
    // uartIrqHandler 48 + crsfDataReceive 64) before deeper callees run.
    constexpr unsigned kMeasuredUart1CrsfIrqStackBytes = 304U;
    std::string stackSrc;
    ASSERT_TRUE(tp_read_repo_text("src/main/drivers/stack_check.c", &stackSrc));

    const size_t defPos = stackSrc.find("#define STACK_LOW_MARGIN_BYTES");
    ASSERT_NE(defPos, std::string::npos);
    unsigned marginBytes = 0U;
    ASSERT_EQ(sscanf(stackSrc.c_str() + defPos, "#define STACK_LOW_MARGIN_BYTES %u", &marginBytes), 1);

    // Assert: Warning margin must strictly exceed the 304-byte interrupt chain.
    EXPECT_GT(marginBytes, kMeasuredUart1CrsfIrqStackBytes)
        << "RT7-01: STACK_LOW_MARGIN_BYTES=" << marginBytes
        << " is smaller than one 304 B UART1+CRSF interrupt frame chain";
}

TEST_F(AriesThinProbeTest, AuditRt7_02_ThinProbe_TracksStackPeakBeyondTaskMainOnly)
{
    // Arrange: Inspect aries_probe.c. Currently minSpSeen is updated solely
    // inside ariesProbeTickMain() and debug[7] inspects only _sstack[0], so
    // deeper frames in other tasks or ISRs go completely unreported.
    std::string probeSrc;
    ASSERT_TRUE(tp_read_repo_text("src/platform/ARIES/aries_probe.c", &probeSrc));

    const size_t isrPos = probeSrc.find("ariesProbeTimer2Isr(");
    const size_t initPos = probeSrc.find("void ariesProbeInit(", isrPos);
    ASSERT_TRUE(isrPos != std::string::npos && initPos != std::string::npos && isrPos < initPos);
    const std::string isrBody = probeSrc.substr(isrPos, initPos - isrPos);

    const bool isrTracksMinSp = (isrBody.find("minSpSeen") != std::string::npos);
    const bool scansWatermark = (probeSrc.find("_sstack[i]") != std::string::npos) ||
                                (probeSrc.find("_sstack[idx]") != std::string::npos) ||
                                (probeSrc.find("stackFreeSize(") != std::string::npos) ||
                                (probeSrc.find("stackUsedSize(") != std::string::npos);
    EXPECT_TRUE(isrTracksMinSp || scansWatermark)
        << "RT7-02: aries_probe.c updates minSpSeen only inside ariesProbeTickMain(), missing deeper task and ISR stack frames";
}

TEST_F(AriesThinProbeTest, AuditRt7_03_TaskStackCheck_DoesNotRescanUnchangedBottomEveryTick)
{
    // Arrange: Inspect taskStackCheck() in src/main/drivers/stack_check.c.
    // Resetting `p = stackLowMem` and stepping byte-by-byte executes ~20,480
    // instructions across 4 KiB of untouched stack (> 12,500 cycles / 125 us gyro slot).
    std::string stackSrc;
    ASSERT_TRUE(tp_read_repo_text("src/main/drivers/stack_check.c", &stackSrc));

    const size_t fnStart = stackSrc.find("void taskStackCheck(");
    const size_t fnEnd = stackSrc.find("uint32_t stackUsedSize(", fnStart);
    ASSERT_TRUE(fnStart != std::string::npos && fnEnd != std::string::npos && fnStart < fnEnd);
    const std::string fnBody = stackSrc.substr(fnStart, fnEnd - fnStart);

    const bool hasUncachedByteRescan = (fnBody.find("for (p = stackLowMem; p < scanLimit; ++p)") != std::string::npos);
    EXPECT_FALSE(hasUncachedByteRescan)
        << "RT7-03: taskStackCheck() rescans the entire untouched stack prefix byte-by-byte on every call";

    // Real-world flight consequence:
    // A 256 B warning margin overflows on a single UART1+CRSF IRQ chain, probe
    // minSpSeen hides deeper frames, and rescanning untouched bytes overruns 125 us slots.
}

} // namespace
