/*
 * Test Suite: C-DAC ARIES v3.0 Silicon Startup, .noinit, Flat INTR_CTRL & Alignment Edges (Wave 3 - Suite 14)
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 0 RVC, -mstrict-align)
 * References & Citations:
 *   - src/platform/ARIES/startup.S, link/aries_v3.ld, system.c, stub_drivers.c
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Step 1: Living Documentation.
 *   Covers all 6 low-level startup, dirty .noinit recovery, multi-IRQ simultaneous dispatch,
 *   stub_drivers null safety, clean systemReset teardown, and strict alignment edges.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    #include "../main/platform.h"
    #include "common/crc.h"
    #include "drivers/adc.h"
    #include "drivers/io.h"
    #include "drivers/persistent.h"
    #include "drivers/system.h"
    #include "msp/msp_protocol.h"
    #include "msp/msp_protocol_v2_common.h"
    #include "msp/msp_serial.h"
    #include "platform/ARIES/include/platform/bsp_thejas32.h"
    #include "aries_host_mmio.h"

    uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);
    void thejas32_interrupt_register(uint8_t irq, thejas32_irq_handler_t handler);
}

namespace {

static bool runtime_read_repo_file(const char *relPath, char *buf, size_t bufSize)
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

static std::vector<uint8_t> s_irqDispatchOrder;
static void isrUart0Test(void)  { s_irqDispatchOrder.push_back(THEJAS32_IRQ_UART0); }
static void isrTimer1Test(void) { s_irqDispatchOrder.push_back(THEJAS32_IRQ_TIMER1); }
static void isrGpio1Test(void)  { s_irqDispatchOrder.push_back(THEJAS32_IRQ_GPIO1); }

class AriesSiliconRuntimeEdgeTest : public ::testing::Test {
protected:
    void SetUp() override {
        thejas32_host_reset_all();
        IOInitGlobal();
        s_irqDispatchOrder.clear();
        thejas32_host_mcycle_set(100000ULL);
    }
};

// =============================================================================
// EDGE 01: startup.S .data Copy & .bss Word-Loop Bounds (4-Byte Aligned)
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime01_StartupWordLoopsAndBssBounds_4ByteAligned)
{
    static char sBuf[16384];
    static char ldBuf[16384];
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/startup.S", sBuf, sizeof(sBuf)));
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/link/aries_v3.ld", ldBuf, sizeof(ldBuf)));

    EXPECT_NE(strstr(sBuf, "beq t0, t1, copy_done"), nullptr); // In-SRAM LMA==VMA fast bypass
    EXPECT_NE(strstr(sBuf, "addi t0, t0, 4"), nullptr);
    EXPECT_NE(strstr(sBuf, "zero_bss_loop:"), nullptr);
    EXPECT_NE(strstr(ldBuf, "_sbss = .;"), nullptr);
    EXPECT_NE(strstr(ldBuf, ". = ALIGN(4);"), nullptr);
}

// =============================================================================
// EDGE 02: Dirty Uninitialized SRAM In .noinit Recovered On Cold Power-On
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime02_DirtyNoinitColdSram_ReinitializesBadMagicCleanly)
{
    // Cold SRAM powers up with arbitrary bit pattern across all persistent objects
    for (int id = 0; id < PERSISTENT_OBJECT_COUNT; id++) {
        persistentObjectWrite((persistentObjectId_e)id, 0xA5A55A5AU);
    }
    systemInit();
    EXPECT_EQ(persistentObjectRead(PERSISTENT_OBJECT_MAGIC), 0x42656631U);
    EXPECT_EQ(persistentObjectRead(PERSISTENT_OBJECT_RESET_REASON), 0U);
}

// =============================================================================
// EDGE 03: Flat INTR_CTRL Simultaneous UART0 + TIMER1 + GPIO1 Single-Trap Dispatch
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime03_SimultaneousMultiIrq_DispatchesAllPendingInSingleTrap)
{
    thejas32_interrupt_register(THEJAS32_IRQ_UART0,  isrUart0Test);
    thejas32_interrupt_register(THEJAS32_IRQ_TIMER1, isrTimer1Test);
    thejas32_interrupt_register(THEJAS32_IRQ_GPIO1,  isrGpio1Test);

    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0) |
                                     (1UL << THEJAS32_IRQ_TIMER1) |
                                     (1UL << THEJAS32_IRQ_GPIO1);

    handle_trap(0x8000000BUL, 0U, nullptr);

    ASSERT_EQ(s_irqDispatchOrder.size(), 3U);
    // __ctzsi2 dispatches lowest bit first: IRQ 0 (UART0), IRQ 8 (TIMER1), IRQ 11 (GPIO1)
    EXPECT_EQ(s_irqDispatchOrder[0], THEJAS32_IRQ_UART0);
    EXPECT_EQ(s_irqDispatchOrder[1], THEJAS32_IRQ_TIMER1);
    EXPECT_EQ(s_irqDispatchOrder[2], THEJAS32_IRQ_GPIO1);
}

// =============================================================================
// EDGE 04: stub_drivers.c Safe Null / Zero Defaults Prevent Null Pointer Panics
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime04_StubDriversSafeNullReturns_NoPanicOnOptionalApis)
{
    EXPECT_EQ(adcGetValue(ADC_BATTERY), 0U);
    EXPECT_EQ(adcGetValue(ADC_CURRENT), 0U);
    EXPECT_EQ(adcGetValue(ADC_RSSI), 0U);
}

// =============================================================================
// EDGE 05: systemReset Full Teardown Silences Timer1, Motors & All IRQs First
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime05_SystemResetFullShutdown_DisablesMotorsTimerAndIrqs)
{
    THEJAS32_INTR_CTRL.INTR_EN = 0xFFFFFFFFUL;
    THEJAS32_TIMER(1).Control = 0x03U;
    *thejas32_gpio_data_ptr(1U) = 1U;
    *thejas32_gpio_data_ptr(4U) = 1U;
    thejas32_host_mstatus = 0x8U;

    systemReset();

    EXPECT_EQ(THEJAS32_TIMER(1).Control, 0U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x8U)
        << "H19: systemReset() disarms INTR_EN without clearing mstatus.MIE via csrc";
    EXPECT_EQ(*thejas32_gpio_data_ptr(1U), 0U);
    EXPECT_EQ(*thejas32_gpio_data_ptr(4U), 0U);
    EXPECT_EQ(thejas32_host_reset_count, 1U);
    const uint32_t tok = thejas32_atomic_enter();
    thejas32_atomic_exit(tok);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
}

// =============================================================================
// EDGE 06: -mstrict-align Packed Wire Protocol Header Alignment Safety
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime06_StrictAlignPackedProtocolStructs_DecodedSafely)
{
    uint8_t rawUnaligned[16] = { 0x00, 0x01, 0x02, 0x2A, 0x08, 0x00 }; // Starts at offset +1 (odd address!)
    mspHeaderV2_t hdr;
    memcpy(&hdr, &rawUnaligned[1], sizeof(hdr));
    EXPECT_EQ(hdr.flags, 0x01U);
    EXPECT_EQ(hdr.cmd, 0x2A02U);
    EXPECT_EQ(hdr.size, 8U);
}

// =============================================================================
// EDGE 07: trap_entry x5 Save Order & Pure RV32I ISA Workaround (ET1031 Erratum)
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime07_TrapEntryPreservesX5AndBuildUsesPureRv32i)
{
    static char sBuf[16384];
    static char mkBuf[16384];
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/startup.S", sBuf, sizeof(sBuf)));
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/mk/ARIES.mk", mkBuf, sizeof(mkBuf)));

    const char *saveX5 = strstr(sBuf, "SREG x5,  5*REGBYTES(sp)");
    const char *clobberT0 = strstr(sBuf, "addi t0, sp, 128");
    ASSERT_NE(saveX5, nullptr);
    ASSERT_NE(clobberT0, nullptr);
    EXPECT_LT(saveX5, clobberT0); // x5 (t0) must be saved before addi t0, sp, 128

    EXPECT_NE(strstr(mkBuf, "-march=rv32i_zicsr"), nullptr);
    EXPECT_EQ(strstr(mkBuf, "-march=rv32im_zicsr"), nullptr);
}

// =============================================================================
// EDGE 08 (TDD Step 1 / Erratum 14): Async Trap Epilogue Must Repair MPIE=0
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime08_AsyncTrapEntryRepairsClearedMpie_AndPreservesSyncExceptionPath)
{
    static char sBuf[16384];
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/startup.S", sBuf, sizeof(sBuf)));

    const char *afterHandleTrap = strstr(sBuf, "jal handle_trap");
    const char *restoreLabel = strstr(sBuf, "LREG x1,  1*REGBYTES(sp)");
    ASSERT_NE(afterHandleTrap, nullptr);
    ASSERT_NE(restoreLabel, nullptr);
    ASSERT_LT(afterHandleTrap, restoreLabel);

    // 1. Synchronous exception path must still update mepc from handle_trap() return and enforce MPP=3
    const char *syncBranch = strstr(afterHandleTrap, "bgez s1");
    ASSERT_TRUE(syncBranch != nullptr && syncBranch < restoreLabel);
    const char *csrwMepc = strstr(syncBranch, "csrw mepc, a0");
    EXPECT_TRUE(csrwMepc != nullptr && csrwMepc < restoreLabel);

    // 2. Unified async IRQ (mcause < 0) release epilogue must repair MPIE (0x80) without probe scaffolding
    EXPECT_EQ(strstr(afterHandleTrap, ".L_probe_skip_mepc:"), nullptr)
        << "Audit 2: temporary .L_probe_skip_mepc probe label must be removed from startup.S!";
    EXPECT_EQ(strstr(afterHandleTrap, "probeTrapMode"), nullptr)
        << "Audit 2: temporary probeTrapMode symbol must be removed from startup.S!";
    EXPECT_EQ(strstr(afterHandleTrap, "ARIES_PROBE_DEBUG"), nullptr)
        << "Audit 2: ARIES_PROBE_DEBUG conditionals must be removed from startup.S!";

    const char *relCheck = strstr(afterHandleTrap, "bgez s1");
    ASSERT_TRUE(relCheck != nullptr && relCheck < restoreLabel);
    const char *relMpie = strstr(relCheck, "0x80");
    if (!relMpie || relMpie > restoreLabel) {
        relMpie = strstr(relCheck, "0x1880");
    }
    EXPECT_TRUE(relMpie != nullptr && relMpie < restoreLabel)
        << "Erratum 14: startup.S async IRQ epilogue must repair cleared mstatus.MPIE (0x80/0x1880) before mret!";
}

// =============================================================================
// EDGE 09 (TDD Step 1 / Erratum 13 + Audit A13): Atomic & Bounded INTR_EN RMW
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime09_InterruptEnableDisable_AtomicRmw_ThreadAndTrapSafety)
{
    static char sysBuf[32768];
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/system.c", sysBuf, sizeof(sysBuf)));

    // 1. Source contract: thejas32_interrupt_enable & _disable (directly or via shared helper)
    //    must wrap IRQ bitmask updates in atomic critical sections with zero unguarded RMW.
    const char *updFn = strstr(sysBuf, "thejas32_interrupt_update_bit(");
    const char *enFn = strstr(sysBuf, "void thejas32_interrupt_enable(");
    const char *disFn = strstr(sysBuf, "void thejas32_interrupt_disable(");
    ASSERT_NE(enFn, nullptr);
    ASSERT_NE(disFn, nullptr);
    ASSERT_LT(enFn, disFn);
    const char *disEnd = strstr(disFn, "uint32_t handle_trap(");
    ASSERT_NE(disEnd, nullptr);

    const char *helperAtomic = (updFn && updFn < enFn) ? strstr(updFn, "thejas32_atomic_enter") : nullptr;
    const char *enAtomic = strstr(enFn, "thejas32_atomic_enter");
    const char *enHelper = strstr(enFn, "thejas32_interrupt_update_bit(");
    const char *disAtomic = strstr(disFn, "thejas32_atomic_enter");
    const char *disHelper = strstr(disFn, "thejas32_interrupt_update_bit(");
    EXPECT_TRUE((enAtomic != nullptr && enAtomic < disFn) ||
                (enHelper != nullptr && enHelper < disFn && helperAtomic != nullptr && helperAtomic < enFn))
        << "thejas32_interrupt_enable() performs unguarded INTR_EN |= RMW!";
    EXPECT_TRUE((disAtomic != nullptr && disAtomic < disEnd) ||
                (disHelper != nullptr && disHelper < disEnd && helperAtomic != nullptr && helperAtomic < enFn))
        << "thejas32_interrupt_disable() performs unguarded INTR_EN &= RMW!";

    // 2. Runtime behavior across thread mode (0x1888), nested trap mode (0x1880), all 32 IRQs, and invalid IDs
    const uint32_t baselinePeers = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER0);
    THEJAS32_INTR_CTRL.INTR_EN = baselinePeers;
    thejas32_host_mstatus = 0x00001888U;

    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER1);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, baselinePeers | (1UL << THEJAS32_IRQ_TIMER1));
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    // Out-of-bounds IRQs (>= 32) must be safely ignored without UB shift or touching valid bits
    thejas32_interrupt_enable(32U);
    thejas32_interrupt_enable(255U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, baselinePeers | (1UL << THEJAS32_IRQ_TIMER1));

    // Trap context (MIE=0, MPIE=1): disabling TIMER1 inside ISR must preserve MPIE=1 & peers
    thejas32_host_mstatus = 0x00001880U;
    thejas32_interrupt_disable(THEJAS32_IRQ_TIMER1);
    thejas32_interrupt_disable(63U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, baselinePeers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);

    // Sweep remaining peripheral IRQs 1..31 toggling cleanly without clobbering UART0/TIMER0
    for (uint8_t irq = 1U; irq < 32U; irq++) {
        if (irq == THEJAS32_IRQ_TIMER0) {
            continue;
        }
        thejas32_interrupt_enable(irq);
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, baselinePeers | (1UL << irq));
        thejas32_interrupt_disable(irq);
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, baselinePeers);
    }
}

// =============================================================================
// EDGE 10 (TDD RED / Audit A14): systemReset & Bootloader Reset Disarm Timer0 + UART_IE
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime10_SystemResetDisarmsTimer0AndBothUartInterruptEnables)
{
    // Arrange: All peripheral IRQ sources actively firing before a warm soft reboot (systemReset -> _start
    // or jump to flasher_arduino.bin 0x00200000 which crashes with "\n\rTRAP\n\r" if stale Timer/UART IRQs fire!).
    THEJAS32_INTR_CTRL.INTR_EN = 0xFFFFFFFFUL;
    THEJAS32_TIMER(0).Control = 0x03U;
    THEJAS32_TIMER(1).Control = 0x03U;
    THEJAS32_UART(0).UART_IE = 0x0FU;
    THEJAS32_UART(1).UART_IE = 0x0FU;
    thejas32_host_mstatus = 0x00001888U;

    // Act: Soft reboot
    systemReset();

    // Assert: Peripheral generators must ALL be silenced alongside INTR_EN=0 so warm reset never inherits live IRQs
    EXPECT_EQ(THEJAS32_TIMER(0).Control, 0U) << "systemReset() left Timer 0 armed across warm reset!";
    EXPECT_EQ(THEJAS32_TIMER(1).Control, 0U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0U) << "systemReset() left UART0 UART_IE armed across warm reset!";
    EXPECT_EQ(THEJAS32_UART(1).UART_IE, 0U) << "systemReset() left UART1 UART_IE armed across warm reset!";
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    {
        const uint32_t tok = thejas32_atomic_enter();
        thejas32_atomic_exit(tok);
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    }

    // Repeat for bootloader / ROM halt path
    thejas32_host_reset_all();
    THEJAS32_INTR_CTRL.INTR_EN = 0xFFFFFFFFUL;
    THEJAS32_TIMER(0).Control = 0x03U;
    THEJAS32_TIMER(1).Control = 0x03U;
    THEJAS32_UART(0).UART_IE = 0x0FU;
    THEJAS32_UART(1).UART_IE = 0x0FU;
    thejas32_host_mstatus = 0x00001888U;

    systemResetToBootloader(BOOTLOADER_REQUEST_ROM);

    EXPECT_EQ(THEJAS32_TIMER(0).Control, 0U);
    EXPECT_EQ(THEJAS32_TIMER(1).Control, 0U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0U);
    EXPECT_EQ(THEJAS32_UART(1).UART_IE, 0U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
}

// =============================================================================
// EDGE 11 (TDD RED / H19): Real platform.h MMIO INTR_EN Atomic & Nesting Contract
// =============================================================================
TEST_F(AriesSiliconRuntimeEdgeTest, Runtime11_H19_MmioIntrEnAtomics_PreserveCsrsAndComposeNestedUpdates)
{
    static char hdrBuf[40960];
    ASSERT_TRUE(runtime_read_repo_file("src/platform/ARIES/include/platform/platform.h", hdrBuf, sizeof(hdrBuf)));

    // 1. Both host UNIT_TEST and RISC-V #else implementations in platform.h must mask INTR_EN = 0U,
    //    never execute `csrc mstatus` / `csrrci`, and follow INTR_EN = 0U with FENCE + readback.
    const char *firstEnter = strstr(hdrBuf, "thejas32_atomic_enter(void)");
    ASSERT_NE(firstEnter, nullptr);
    const char *secondEnter = strstr(firstEnter + 1U, "thejas32_atomic_enter(void)");
    const char *enterFn = secondEnter ? secondEnter : firstEnter;
    const char *exitFn = strstr(enterFn, "thejas32_atomic_exit(");
    const char *basepriFn = exitFn ? strstr(exitFn, "__get_BASEPRI(") : nullptr;
    ASSERT_TRUE(exitFn && basepriFn);

    const char *csrcHit = strstr(enterFn, "csrc mstatus");
    const char *csrsHit = strstr(enterFn, "csrs mstatus");
    EXPECT_TRUE(csrcHit == nullptr || csrcHit > basepriFn);
    EXPECT_TRUE(csrsHit == nullptr || csrsHit > basepriFn);

    const char *intrZero = strstr(enterFn, "THEJAS32_INTR_CTRL.INTR_EN = 0");
    EXPECT_TRUE(intrZero != nullptr && intrZero < exitFn)
        << "thejas32_atomic_enter() must mask THEJAS32_INTR_CTRL.INTR_EN = 0U (H19_INTR_AT)!";
    const char *enterFence = intrZero ? strstr(intrZero, "THEJAS32_MEMORY_FENCE()") : nullptr;
    EXPECT_TRUE(enterFence != nullptr && enterFence < exitFn);
    const char *enterReadback = enterFence ? strstr(enterFence, "(void)THEJAS32_INTR_CTRL.INTR_EN") : nullptr;
    EXPECT_TRUE(enterReadback != nullptr && enterReadback < exitFn)
        << "thejas32_atomic_enter() misses post-fence MMIO readback `(void)THEJAS32_INTR_CTRL.INTR_EN`!";

    const char *exitFence = strstr(exitFn, "THEJAS32_MEMORY_FENCE()");
    EXPECT_TRUE(exitFence != nullptr && exitFence < basepriFn);

    // 2. Runtime execution: nested enable/disable inside critical section must stay masked until outer exit
    const uint32_t initPeers = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER0) | (1UL << THEJAS32_IRQ_UART1);
    THEJAS32_INTR_CTRL.INTR_EN = initPeers;
    thejas32_host_mstatus = 0x00001888U;
    thejas32_host_mie = 0x00000800U;

    const uint32_t tok = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    thejas32_interrupt_disable(THEJAS32_IRQ_UART1);
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER1);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_atomic_exit(tok);

    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER0) | (1UL << THEJAS32_IRQ_TIMER1));
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    EXPECT_EQ(thejas32_host_mie, 0x00000800U);
}

// =============================================================================
// EDGE 12 (TDD RED / H19): handle_trap Unhandled IRQ Mask Not Resurrected by Peer ISR Atomics
// =============================================================================
static void runtime12_atomic_uart_isr(void)
{
    uint32_t prev = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_interrupt_enable(THEJAS32_IRQ_SPI0);
    thejas32_atomic_exit(prev);
}

TEST_F(AriesSiliconRuntimeEdgeTest, Runtime12_HandleTrap_UnhandledIrqClearedSafelyEvenWhenPeerIsrUsesAtomics)
{
    const uint32_t basePeers = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER0);
    thejas32_interrupt_register(15U, runtime12_atomic_uart_isr);
    THEJAS32_INTR_CTRL.INTR_EN = basePeers | (1UL << 14U) | (1UL << 15U);
    thejas32_host_mstatus = 0x00001880U;

    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << 14U) | (1UL << 15U);
    EXPECT_EQ(handle_trap(0x8000000BUL, 0x00202800U, nullptr), 0x00202800U);

    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN & (1UL << 14U), 0U)
        << "Unhandled IRQ 14 was re-enabled after peer IRQ 15 atomic exit!";
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_SPI0), 0U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN & (basePeers | (1UL << 15U)), basePeers | (1UL << 15U));
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
}

// =============================================================================
// Runtime Concurrency Audit Batch 6 — RT6-03 (Close Active I2C Before Reset)
// =============================================================================

TEST_F(AriesSiliconRuntimeEdgeTest, AuditRt6_03_SystemReset_ClosesActiveI2c0AndI2c2TransactionsBeforeJump)
{
    // Arrange: Simulate active polled I2C0 and I2C2 transactions mid-phase
    // (START asserted, STPS still 0, IER enabled) right before a warm reboot.
    THEJAS32_I2C(0).IER = 0xFFU;
    THEJAS32_I2C(0).CR  = 0x01U; // START
    THEJAS32_I2C(0).SR0 = 0x01U; // STAS active, STPS = 0

    THEJAS32_I2C(2).IER = 0xFFU;
    THEJAS32_I2C(2).CR  = 0x1DU; // START + RDLEN (mid-ADS1015 read)
    THEJAS32_I2C(2).SR0 = 0x80U; // RxC unread, STPS = 0

    // Act: Execute software reset (warm jump to _start clears BSS state).
    systemReset();

    // Assert: Both I2C controllers must disable interrupts, clear active START,
    // and issue STOP (0x02) before discarding software state across warm reboot.
    for (uint8_t ch : {uint8_t(0), uint8_t(2)}) {
        SCOPED_TRACE(unsigned(ch));
        EXPECT_EQ(THEJAS32_I2C(ch).IER, 0U)
            << "RT6-03: systemReset() left I2C" << unsigned(ch) << " IER enabled across warm reset";
        EXPECT_EQ(THEJAS32_I2C(ch).CR & 0x01U, 0U)
            << "RT6-03: systemReset() left I2C" << unsigned(ch) << " START active across warm reset";
        EXPECT_NE(THEJAS32_I2C(ch).CR & 0x02U, 0U)
            << "RT6-03: systemReset() did not issue STOP on I2C" << unsigned(ch) << " before reboot";
    }

    // Real-world flight consequence:
    // Discarding active polled I2C state across warm jump without closing the
    // bus phase can leave sensors or RX FIFOs mid-transfer on the next boot.
}

} // namespace
