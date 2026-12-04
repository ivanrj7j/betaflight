/*
 * Test Suite: C-DAC ARIES v3.0 RV32I H19 MMIO INTR_EN Atomics, Nesting, BASEPRI & Libatomic Shims
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, mimpid=0x80000004)
 * References:
 *   - knowledgebase/code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md
 *   - logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md
 *   - src/platform/ARIES/include/platform/platform.h
 *   - src/platform/ARIES/system.c
 *   - src/platform/ARIES/stub_drivers.c
 *   - src/main/build/atomic.h
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Step 1 (RED-First Silicon Contract):
 *   ET1031 hardware captures (com9_proxy_20261203_135814.txt) proved EVERY runtime CSR write
 *   toggling mstatus.MIE or mie.MEIE under active IRQs can corrupt GPR/pipeline state (even with
 *   H16_FEN_ATOM barriers or H20_NODIV 0-division code), whereas H19_INTR_AT (MMIO masking via
 *   THEJAS32_INTR_CTRL.INTR_EN + fence + MMIO readback) passed with 0 drops and 0 errors.
 *
 *   This suite exercises REAL platform.h, system.c, and stub_drivers.c code (NO mock re-implementations)
 *   covering:
 *     1. MMIO INTR_EN enter/exit serialization with mstatus.MIE and mie.MEIE immutability.
 *     2. Multi-level nested atomic enter/exit lock discipline (zero premature inner unmask).
 *     3. __disable_irq() / __enable_irq() MMIO lock & cold-boot-once CSR arming guard.
 *     4. Nested thejas32_interrupt_enable()/disable() inside active critical sections (zero clobber).
 *     5. Legacy/direct INTR_EN writes prior to atomic entry composed cleanly with inner updates.
 *     6. handle_trap() unhandled-IRQ bit masking immune to resurrection by peer-ISR atomics.
 *     7. All 8 libatomic __atomic_*_4 shims preserving MMIO lock, fences, and trap-context MPIE.
 *     8. systemReset(), systemResetToBootloader(), and failureMode() preserving IRQ shutdown across nesting.
 *     9. Persistent object 'Bef1' magic cold/warm recovery and USE_ADC=0 stub contract.
 *    10. Source-level H19 + BASEPRI safety invariants on src/platform/ARIES/include/platform/platform.h & system.c.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define ARIES_HOST_REAL_BASEPRI 1
extern "C" {
#include "../main/platform.h"
#include "build/atomic.h"
#include "drivers/adc.h"
#include "drivers/io.h"
#include "drivers/persistent.h"
#include "drivers/system.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "aries_host_mmio.h"

unsigned int aries_test___atomic_fetch_add_4(volatile void *ptr, unsigned int val, int memorder);
unsigned int aries_test___atomic_fetch_sub_4(volatile void *ptr, unsigned int val, int memorder);
unsigned int aries_test___atomic_fetch_and_4(volatile void *ptr, unsigned int val, int memorder);
unsigned int aries_test___atomic_fetch_or_4(volatile void *ptr, unsigned int val, int memorder);
unsigned int aries_test___atomic_exchange_4(volatile void *ptr, unsigned int val, int memorder);
bool aries_test___atomic_compare_exchange_4(volatile void *ptr, void *expected, unsigned int desired,
                                            bool weak, int success_memorder, int failure_memorder);
unsigned int aries_test___atomic_load_4(const volatile void *ptr, int memorder);
void aries_test___atomic_store_4(volatile void *ptr, unsigned int val, int memorder);

uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);
}

namespace {

static uint32_t s_isrAtomCount = 0U;

static void isr_that_enables_uart1_inside_atomic(void)
{
    uint32_t prev = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Inside ISR atomic section, MMIO INTR_EN must be 0U";
    thejas32_interrupt_enable(THEJAS32_IRQ_UART1);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Enabling an IRQ inside an ISR atomic section must stay masked until atomic exit";
    s_isrAtomCount++;
    thejas32_atomic_exit(prev);
}

static bool read_repo_text(const char *relPath, char *buf, size_t cap)
{
    const char *prefixes[] = { "", "../", "../../" };
    char full[512];
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
        snprintf(full, sizeof(full), "%s%s", prefixes[i], relPath);
        FILE *f = fopen(full, "rb");
        if (f) {
            const size_t n = fread(buf, 1, cap - 1U, f);
            fclose(f);
            buf[n] = '\0';
            return true;
        }
    }
    return false;
}

static size_t count_substr_in_range(const char *start, const char *end, const char *needle)
{
    size_t cnt = 0U;
    const size_t nlen = strlen(needle);
    for (const char *p = start; p && (p = strstr(p, needle)) != nullptr && p < end; p += nlen) {
        cnt++;
    }
    return cnt;
}

class AriesAtomicsH19Test : public ::testing::Test {
protected:
    void SetUp() override {
        thejas32_host_reset_all();
        s_isrAtomCount = 0U;
    }
};

// =============================================================================
// Test 1: H19 Enter/Exit Masks MMIO INTR_EN + Fences Without Mutating CSRs
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_01_AtomicEnterExit_MasksIntrEnMmioAndPreservesMstatusAndMie) {
    // Arrange: Normal post-boot runtime CSR state and active peripheral IRQs
    const uint32_t armedPeers = (1UL << THEJAS32_IRQ_UART0) |
                                (1UL << THEJAS32_IRQ_UART1) |
                                (1UL << THEJAS32_IRQ_TIMER0) |
                                (1UL << THEJAS32_IRQ_TIMER1) |
                                (1UL << THEJAS32_IRQ_GPIO0);
    THEJAS32_INTR_CTRL.INTR_EN = armedPeers;
    thejas32_host_mstatus = 0x00001888U; // MPP=3, MPIE=1, MIE=1
    thejas32_host_mie = 0x00000800U;     // MEIE armed
    const uint32_t fenceBefore = thejas32_host_fence_count;

    // Act 1: Enter critical section
    const uint32_t token = thejas32_atomic_enter();

    // Assert 1: Peripheral controller masked immediately at MMIO; CSRs untouched (ET1031 Erratum 15/16)
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "H19 contract: thejas32_atomic_enter() must mask THEJAS32_INTR_CTRL.INTR_EN to 0U!";
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U)
        << "ET1031 Erratum 15/16: thejas32_atomic_enter() must NEVER clear CSR mstatus.MIE!";
    EXPECT_EQ(thejas32_host_mie, 0x00000800U)
        << "ET1031 Erratum 15: thejas32_atomic_enter() must NEVER clear CSR mie.MEIE!";
    EXPECT_GT(thejas32_host_fence_count, fenceBefore)
        << "thejas32_atomic_enter() must issue a memory fence around MMIO masking";

    // Act 2: Exit critical section
    const uint32_t fenceMid = thejas32_host_fence_count;
    thejas32_atomic_exit(token);

    // Assert 2: Exact active peer mask restored with fence; CSRs still untouched
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, armedPeers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    EXPECT_EQ(thejas32_host_mie, 0x00000800U);
    EXPECT_GT(thejas32_host_fence_count, fenceMid);

    // Act 3: Cold/trap context with no IRQs enabled yet (INTR_EN=0) & MIE=0, MPIE=1 (0x1880)
    THEJAS32_INTR_CTRL.INTR_EN = 0U;
    thejas32_host_mstatus = 0x00001880U;
    const uint32_t trapToken = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
    thejas32_atomic_exit(trapToken);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
}

// =============================================================================
// Test 2: 3-Level Nested Atomic Sections Never Unmask Prematurely
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_02_NestedAtomicEnterExit_ThreeLevelsKeepIntrEnZeroUntilOutermostExit) {
    // Arrange
    const uint32_t peers = (1UL << THEJAS32_IRQ_UART0) |
                           (1UL << THEJAS32_IRQ_TIMER0) |
                           (1UL << THEJAS32_IRQ_TIMER1) |
                           (1UL << THEJAS32_IRQ_GPIO1);
    THEJAS32_INTR_CTRL.INTR_EN = peers;
    thejas32_host_mstatus = 0x00001888U;

    // Act & Assert: Nest 3 deep
    const uint32_t t1 = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    const uint32_t t2 = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    const uint32_t t3 = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    thejas32_atomic_exit(t3);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Exiting depth 3 must NOT unmask while depth 2 is still active";

    thejas32_atomic_exit(t2);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Exiting depth 2 must NOT unmask while depth 1 is still active";

    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    // Outermost exit releases the hardware mask cleanly
    thejas32_atomic_exit(t1);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
}

// =============================================================================
// Test 3: __disable_irq() / __enable_irq() MMIO Semantics & Cold-Boot CSR Guard
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_03_DisableEnableIrq_MasksViaIntrEnGuardsColdBootCsrAndSurvivesInnerAtomics) {
    // Part A: Cold boot (MIE=0, MEIE=0) calling __enable_irq() once arms CPU MEIE + MIE
    thejas32_host_mstatus = 0x00000000U;
    thejas32_host_mie = 0x00000000U;
    THEJAS32_INTR_CTRL.INTR_EN = 0U;
    __enable_irq();
    EXPECT_NE(thejas32_host_mie & 0x00000800U, 0U)
        << "Cold-boot __enable_irq() must arm mie.MEIE (0x800)";
    EXPECT_NE(thejas32_host_mstatus & 0x00000008U, 0U)
        << "Cold-boot __enable_irq() must arm mstatus.MIE (bit 3)";

    // Part B: Runtime (MIE already 1) __disable_irq() -> nested atomic -> __enable_irq()
    const uint32_t activePeers = (1UL << THEJAS32_IRQ_UART0) |
                                 (1UL << THEJAS32_IRQ_TIMER0) |
                                 (1UL << THEJAS32_IRQ_TIMER1);
    THEJAS32_INTR_CTRL.INTR_EN = activePeers;
    thejas32_host_mstatus = 0x00001888U;
    thejas32_host_mie = 0x00000800U;

    __disable_irq();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "__disable_irq() must mask peripheral IRQs via MMIO INTR_EN=0U";
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U)
        << "__disable_irq() must not trigger ET1031 csrc mstatus hazard at runtime";

    // An inner ATOMIC / thejas32_atomic_enter/exit while globally disabled must NOT unmask INTR_EN
    const uint32_t innerTok = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_atomic_exit(innerTok);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Exiting inner atomic section while __disable_irq() is held must keep INTR_EN == 0U!";

    // Re-enabling at runtime restores saved active peers without clearing/re-setting MIE
    __enable_irq();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, activePeers)
        << "__enable_irq() must restore previously enabled peripheral IRQs (UART0|TIMER0|TIMER1)";
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    EXPECT_EQ(thejas32_host_mie, 0x00000800U);
}

// =============================================================================
// Test 4: Nested thejas32_interrupt_enable()/disable() Inside Atomic Section
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_04_InterruptEnableDisableInsideAtomicSection_ComposedCleanlyWithoutClobber) {
    // Reproduces real callers: exti_aries.c EXTIEnable/EXTIDisable and serial_uart_aries.c thejas32_uart_poll_rx
    const uint32_t initialPeers = (1UL << THEJAS32_IRQ_UART0) |
                                  (1UL << THEJAS32_IRQ_UART1) |
                                  (1UL << THEJAS32_IRQ_TIMER0);
    THEJAS32_INTR_CTRL.INTR_EN = initialPeers;
    thejas32_host_mstatus = 0x00001888U;

    // 1. Enable GPIO0 and disable UART1 inside a 2-level nested critical section
    const uint32_t outer = thejas32_atomic_enter();
    ASSERT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    thejas32_interrupt_enable(THEJAS32_IRQ_GPIO0);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "thejas32_interrupt_enable() inside atomic block must NOT unmask GPIO0 prematurely!";

    const uint32_t inner = thejas32_atomic_enter();
    thejas32_interrupt_disable(THEJAS32_IRQ_UART1);
    thejas32_interrupt_enable(THEJAS32_IRQ_SPI0);
    thejas32_interrupt_enable(32U);  // Out-of-bounds ignored safely
    thejas32_interrupt_disable(64U); // Out-of-bounds ignored safely
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_atomic_exit(inner);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    thejas32_atomic_exit(outer);

    const uint32_t expectedAfter = (1UL << THEJAS32_IRQ_UART0) |
                                   (1UL << THEJAS32_IRQ_TIMER0) |
                                   (1UL << THEJAS32_IRQ_GPIO0) |
                                   (1UL << THEJAS32_IRQ_SPI0);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, expectedAfter)
        << "Outer exit must preserve inner enable(GPIO0|SPI0) AND inner disable(UART1) instead of overwriting with stale snapshot!";
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    // 2. Enabling when initially 0 IRQs enabled, inside atomic block, reveals on exit
    THEJAS32_INTR_CTRL.INTR_EN = 0U;
    const uint32_t coldOuter = thejas32_atomic_enter();
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER0);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_atomic_exit(coldOuter);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, (1UL << THEJAS32_IRQ_TIMER0));
}

// =============================================================================
// Test 5: Direct Unmasked INTR_EN Setup Followed by Atomic Enter + Nested Toggle
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_05_DirectIntrEnAssignmentThenNestedEnableDisable_PreservesAllPeers) {
    // Reproduces test/driver code that assigns THEJAS32_INTR_CTRL.INTR_EN directly while unlocked
    const uint32_t directMask = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_I2C0);
    THEJAS32_INTR_CTRL.INTR_EN = directMask;
    thejas32_host_mstatus = 0x00001888U;

    const uint32_t tok = thejas32_atomic_enter();
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER1);
    thejas32_interrupt_disable(THEJAS32_IRQ_I2C0);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    thejas32_atomic_exit(tok);

    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER1))
        << "Direct unmasked writes to INTR_EN before atomic entry must be captured as baseline!";
}

// =============================================================================
// Test 6: handle_trap() Unhandled IRQ Masking Never Resurrected by Peer ISR Atomics
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_06_HandleTrap_UnhandledIrqClearedPermanentlyDespitePeerIsrAtomics) {
    // Arrange: Arm TIMER0 (7), spurious unhandled IRQ 14 (handler NULL), and IRQ 15 whose ISR uses
    // thejas32_atomic_enter()/exit() + thejas32_interrupt_enable(UART1).
    thejas32_timer_init();
    thejas32_interrupt_register(15U, isr_that_enables_uart1_inside_atomic);
    thejas32_interrupt_enable(14U); // Spurious (unregistered)
    thejas32_interrupt_enable(15U);

    thejas32_host_mstatus = 0x00001880U; // Hardware trap entry (MPP=3, MPIE=1, MIE=0)
    thejas32_host_mie = 0x00000800U;

    // Fire BOTH unhandled IRQ 14 and atomic-using IRQ 15 in the same INTR_STATUS batch
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_TIMER0) | (1UL << 14U) | (1UL << 15U);
    const uint32_t retPc = handle_trap(0x8000000BUL, 0x00203000U, nullptr);

    EXPECT_EQ(retPc, 0x00203000U);
    EXPECT_EQ(s_isrAtomCount, 1U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN & (1UL << 14U), 0U)
        << "Unhandled IRQ 14 masked inside handle_trap() must stay 0 even after IRQ 15 atomic exit!";
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_UART1), 0U)
        << "IRQ 15 enabling UART1 via atomic section must take effect on exit";
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_TIMER0), 0U);
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << 15U), 0U);
}

// =============================================================================
// Test 7: Real stub_drivers.c __atomic_*_4 Under Thread, Trap & Nested Locks
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_07_RealStubDriversAtomics_MaskIntrEnFenceAndRespectOuterLock) {
    const uint32_t peers = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER0);
    THEJAS32_INTR_CTRL.INTR_EN = peers;
    thejas32_host_mstatus = 0x00001888U;
    thejas32_host_mie = 0x00000800U;

    volatile uint32_t word = 10U;
    const uint32_t f0 = thejas32_host_fence_count;

    EXPECT_EQ(aries_test___atomic_fetch_add_4(&word, 5U, 5), 10U);
    EXPECT_EQ(word, 15U);
    EXPECT_GE(thejas32_host_fence_count, f0 + 2U)
        << "Each H19 libatomic op must emit enter + exit MMIO barriers";
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    EXPECT_EQ(aries_test___atomic_fetch_sub_4(&word, 3U, 5), 15U);
    EXPECT_EQ(aries_test___atomic_fetch_or_4(&word, 0x100U, 5), 12U);
    EXPECT_EQ(aries_test___atomic_fetch_and_4(&word, 0x0FFU, 5), 0x10CU);
    EXPECT_EQ(aries_test___atomic_exchange_4(&word, 0x42U, 5), 12U);
    EXPECT_EQ(aries_test___atomic_load_4(&word, 5), 0x42U);

    unsigned int exp = 0x42U;
    EXPECT_TRUE(aries_test___atomic_compare_exchange_4(&word, &exp, 0x99U, false, 5, 5));
    EXPECT_EQ(word, 0x99U);
    EXPECT_FALSE(aries_test___atomic_compare_exchange_4(&word, &exp, 0x11U, false, 5, 5));
    EXPECT_EQ(exp, 0x99U);
    aries_test___atomic_store_4(&word, 77U, 5);
    EXPECT_EQ(word, 77U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    // Nested inside an outer atomic lock: inner __atomic_*_4 must NOT prematurely unmask INTR_EN!
    const uint32_t outer = thejas32_atomic_enter();
    ASSERT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(aries_test___atomic_fetch_add_4(&word, 3U, 5), 77U);
    EXPECT_EQ(word, 80U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "__atomic_fetch_add_4 inside an outer critical section leaked INTR_EN unmasked!";
    thejas32_atomic_exit(outer);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);

    // Trap context (MPP=3, MPIE=1, MIE=0): MPIE never disturbed
    thejas32_host_mstatus = 0x00001880U;
    EXPECT_EQ(aries_test___atomic_exchange_4(&word, 123U, 5), 80U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
}

// =============================================================================
// Test 8: systemReset() & failureMode() Keep INTR_EN Locked Across Post-Halt Atomics
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_08_SystemResetAndFailureMode_KeepIntrEnZeroAcrossNestedAtomics) {
    // 1. systemReset() disarms peripherals and locks IRQs via MMIO without clearing mstatus.MIE
    THEJAS32_INTR_CTRL.INTR_EN = 0xFFFFFFFFUL;
    THEJAS32_TIMER(0).Control = 0x03U;
    THEJAS32_TIMER(1).Control = 0x03U;
    THEJAS32_UART(0).UART_IE = 0x0FU;
    THEJAS32_UART(1).UART_IE = 0x0FU;
    thejas32_host_mstatus = 0x00001888U;

    systemReset();

    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(THEJAS32_TIMER(0).Control, 0U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U)
        << "H19: systemReset() shutdown should disarm INTR_EN without executing csrc mstatus, 8";
    const uint32_t postResetTok = thejas32_atomic_enter();
    thejas32_atomic_exit(postResetTok);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "Post-reset atomic enter/exit must keep INTR_EN == 0U until __enable_irq()";

    // 2. failureMode() stops motors and locks IRQs even if __atomic_* or logging runs afterward
    thejas32_host_reset_all();
    THEJAS32_INTR_CTRL.INTR_EN = (1UL << THEJAS32_IRQ_UART0) | (1UL << THEJAS32_IRQ_TIMER1);
    thejas32_host_mstatus = 0x00001888U;
    failureMode(FAILURE_GYRO_INIT_FAILED);

    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    volatile uint32_t sink = 1U;
    (void)aries_test___atomic_fetch_add_4(&sink, 1U, 5);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
        << "failureMode() IRQ lock must NOT be undone by subsequent atomic exit!";
}

// =============================================================================
// Test 9: Persistent 'Bef1' Magic Init & ADC=0 Guard
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_09_PersistentObjectMagicRecoveryAndAdcZeroStub) {
    persistentObjectWrite((persistentObjectId_e)0, 0xDEAD0001U);
    persistentObjectWrite((persistentObjectId_e)1, 0xCAFEBABEU);
    persistentObjectInit();
    EXPECT_EQ(persistentObjectRead((persistentObjectId_e)0), 0x42656631U); // 'Bef1'
    EXPECT_EQ(persistentObjectRead((persistentObjectId_e)1), 0U);

    persistentObjectWrite((persistentObjectId_e)1, 420000U);
    persistentObjectInit();
    EXPECT_EQ(persistentObjectRead((persistentObjectId_e)1), 420000U);

    EXPECT_EQ(adcGetValue((adcSource_e)0), 0U);
    EXPECT_EQ(adcGetValue((adcSource_e)1), 0U);
    EXPECT_EQ(adcGetValue((adcSource_e)2), 0U);
}

// =============================================================================
// Test 10 (RED Audit): Real platform.h & system.c Must Enforce H19 MMIO Contracts
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_10_SourceContracts_PlatformHAndSystemC_EnforceH19MmioAndSafeBasepri) {
    static char hdr[40960];
    ASSERT_TRUE(read_repo_text("src/platform/ARIES/include/platform/platform.h", hdr, sizeof(hdr)));

    // Locate atomic section inside platform.h
    const char *unitSec = strstr(hdr, "thejas32_atomic_enter(void)");
    ASSERT_NE(unitSec, nullptr);
    const char *fastCode = strstr(hdr, "#define FAST_CODE");
    ASSERT_NE(fastCode, nullptr);
    ASSERT_LT(unitSec, fastCode);

    // 1. ZERO CSR mstatus or mie toggling in enter/exit/__disable_irq/__set_BASEPRI across platform.h!
    //    Only __enable_irq() may execute one-shot cold-boot CSR arming guarded by !(mstatus & 8U).
    const char *enableIrqTarget = strstr(unitSec, "__enable_irq(void)");
    // Advance to the #else (target RISC-V) __enable_irq(void) if split
    const char *secondEnable = enableIrqTarget ? strstr(enableIrqTarget + 1U, "__enable_irq(void)") : nullptr;
    const char *targetEnable = secondEnable ? secondEnable : enableIrqTarget;
    ASSERT_NE(targetEnable, nullptr);

    EXPECT_EQ(count_substr_in_range(unitSec, fastCode, "csrc mstatus"), 0U)
        << "H19 VIOLATION: platform.h still emits forbidden `csrc mstatus` in atomic/IRQ primitives!";
    EXPECT_EQ(count_substr_in_range(unitSec, fastCode, "csrrci"), 0U)
        << "H19 VIOLATION: platform.h still emits forbidden `csrrci`!";
    EXPECT_EQ(count_substr_in_range(unitSec, targetEnable, "csrs mstatus"), 0U)
        << "H19 VIOLATION: platform.h still emits `csrs mstatus` inside atomic/BASEPRI helpers!";
    EXPECT_EQ(count_substr_in_range(unitSec, targetEnable, "csrc mie"), 0U);

    // 2. H19 MMIO serialization inside thejas32_atomic_enter / exit: INTR_EN = 0U + FENCE + readback
    const char *targetEnter = strstr(hdr, "thejas32_atomic_enter(void)");
    const char *secondEnter = targetEnter ? strstr(targetEnter + 1U, "thejas32_atomic_enter(void)") : nullptr;
    const char *enterBlock = secondEnter ? secondEnter : targetEnter;
    const char *exitBlock = enterBlock ? strstr(enterBlock, "thejas32_atomic_exit(") : nullptr;
    ASSERT_TRUE(enterBlock != nullptr && exitBlock != nullptr);

    const char *maskWrite = strstr(enterBlock, "THEJAS32_INTR_CTRL.INTR_EN = 0");
    EXPECT_TRUE(maskWrite != nullptr && maskWrite < exitBlock)
        << "thejas32_atomic_enter() must mask THEJAS32_INTR_CTRL.INTR_EN = 0U (H19_INTR_AT)";
    const char *fenceAfterMask = maskWrite ? strstr(maskWrite, "THEJAS32_MEMORY_FENCE()") : nullptr;
    EXPECT_TRUE(fenceAfterMask != nullptr && fenceAfterMask < exitBlock)
        << "thejas32_atomic_enter() must execute THEJAS32_MEMORY_FENCE() after clearing INTR_EN";
    const char *readback = fenceAfterMask ? strstr(fenceAfterMask, "(void)THEJAS32_INTR_CTRL.INTR_EN") : nullptr;
    EXPECT_TRUE(readback != nullptr && readback < exitBlock)
        << "thejas32_atomic_enter() must perform MMIO readback `(void)THEJAS32_INTR_CTRL.INTR_EN` after fence!";

    // 3. __set_BASEPRI(0) MUST NOT hardcode 8U (would enable SPI0 & wipe UART0/TIMER0/TIMER1 on H19!)
    const char *setBasepri = strstr(unitSec, "__set_BASEPRI(uint32_t");
    ASSERT_TRUE(setBasepri != nullptr && setBasepri < fastCode);
    const char *setBasepriMax = strstr(setBasepri, "__set_BASEPRI_MAX(uint32_t");
    ASSERT_TRUE(setBasepriMax != nullptr && setBasepriMax < fastCode);
    EXPECT_EQ(strstr(setBasepri, "thejas32_atomic_exit(8U)") != nullptr &&
              strstr(setBasepri, "thejas32_atomic_exit(8U)") < setBasepriMax, false)
        << "CRITICAL H19 BUG: __set_BASEPRI(0) still passes hardcoded 8U (mstatus.MIE bit = SPI0 in INTR_EN)!";

    // 4. __set_BASEPRI_MAX(0U) MUST be a no-op (never mask when basePri == 0)
    const char *nextAfterMax = strstr(setBasepriMax, "__set_BASEPRI_MAX_nb(");
    ASSERT_TRUE(nextAfterMax != nullptr && nextAfterMax < fastCode);
    const char *nzCheck = strstr(setBasepriMax, "basePri != 0U");
    const char *zCheck = strstr(setBasepriMax, "basePri == 0U");
    EXPECT_TRUE((nzCheck != nullptr && nzCheck < nextAfterMax) ||
                (zCheck != nullptr && zCheck < nextAfterMax))
        << "__set_BASEPRI_MAX(0U) must guard against basePri == 0U instead of unconditionally masking IRQs!";

    // 5. __enable_irq() must guard cold-boot CSR enabling with `(mstatus & 8U) == 0U` check
    const char *enableElse = strstr(targetEnable, "#else");
    const char *enableScanStart = enableElse ? enableElse : targetEnable;
    const char *csrsInEnable = strstr(enableScanStart, "csrs mstatus, 8");
    ASSERT_TRUE(csrsInEnable != nullptr && csrsInEnable < fastCode);
    const char *mieCheck = strstr(enableScanStart, "& 8U");
    EXPECT_TRUE(mieCheck != nullptr && mieCheck < csrsInEnable)
        << "__enable_irq() must check if MIE is already 1 before touching CSR mstatus/mie at runtime!";

    // 6. system.c handle_trap() unhandled-IRQ mask must synchronize via thejas32_interrupt_disable() or shadow
    static char sysBuf[40960];
    ASSERT_TRUE(read_repo_text("src/platform/ARIES/system.c", sysBuf, sizeof(sysBuf)));
    const char *ht = strstr(sysBuf, "uint32_t handle_trap(");
    const char *unexp = ht ? strstr(ht, "Unexpected interrupt") : nullptr;
    ASSERT_TRUE(ht != nullptr && unexp != nullptr);
    const char *rawMaskInTrap = strstr(ht, "THEJAS32_INTR_CTRL.INTR_EN &=");
    EXPECT_FALSE(rawMaskInTrap != nullptr && rawMaskInTrap < unexp)
        << "handle_trap() raw `INTR_EN &= ~(1UL << i)` can be overwritten if a peer ISR uses atomics; call thejas32_interrupt_disable()!";
}

static int atomic_early_return_helper(bool doReturn)
{
    ATOMIC_BLOCK(1U) {
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
            << "ATOMIC_BLOCK inside helper must mask real MMIO INTR_EN == 0U";
        if (doReturn) {
            return 77;
        }
    }
    return 0;
}

// =============================================================================
// Test 11 (Audit 1 Critical-2): Real ATOMIC_BLOCK Inside __disable_irq() Must Not Leak lock_depth
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_11_RealBasepriAtomicBlock_InsideDisableIrq_DoesNotLeakLockDepthAndRestoresIntrEn) {
    // Arrange: Arm UART0 + TIMER0 + TIMER1 and normal runtime MIE=1 CSR state
    const uint32_t peers = (1UL << THEJAS32_IRQ_UART0) |
                           (1UL << THEJAS32_IRQ_TIMER0) |
                           (1UL << THEJAS32_IRQ_TIMER1);
    THEJAS32_INTR_CTRL.INTR_EN = peers;
    thejas32_host_mstatus = 0x00001888U;
    thejas32_host_mie = 0x00000800U;

    // Act 1: Globally disable IRQs, then enter & exit both ATOMIC_BLOCK and ATOMIC_BLOCK_NB
    __disable_irq();
    ASSERT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    ASSERT_EQ(thejas32_intr_state.global_disabled, 1U);
    ASSERT_EQ(thejas32_intr_state.lock_depth, 0U);

    // Note: Test_12 verifies standalone ATOMIC_BLOCK actually routes to platform.h instead of mock atomic_BASEPRI.
    ATOMIC_BLOCK(NVIC_BUILD_PRIORITY(1, 0)) {
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
        EXPECT_EQ(thejas32_intr_state.lock_depth, 0U)
            << "Audit 1 Critical-2: __set_BASEPRI_MAX inside __disable_irq() must NOT increment lock_depth!";
        ATOMIC_BLOCK(1U) {
            EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
            EXPECT_EQ(thejas32_intr_state.lock_depth, 0U);
        }
        ATOMIC_BLOCK_NB(2U) {
            EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
            EXPECT_EQ(thejas32_intr_state.lock_depth, 0U);
        }
    }
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
    EXPECT_EQ(thejas32_intr_state.lock_depth, 0U)
        << "Audit 1 Critical-2: lock_depth leaked across ATOMIC_BLOCK exit inside __disable_irq()!";

    // Act 2: Re-enable IRQs
    __enable_irq();

    // Assert: INTR_EN restores exact peer mask cleanly; CSRs untouched
    EXPECT_EQ(thejas32_intr_state.global_disabled, 0U);
    EXPECT_EQ(thejas32_intr_state.lock_depth, 0U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers)
        << "Audit 1 Critical-2: Leaked lock_depth permanently prevented __enable_irq() from restoring INTR_EN!";
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
    EXPECT_EQ(thejas32_host_mie, 0x00000800U);

    // Real-world flight consequence:
    // Any driver using ATOMIC_BLOCK (e.g. SPI bus or telemetry) while __disable_irq() is active
    // permanently bricks UART0/Timer0/Timer1 interrupts once __enable_irq() returns.
}

// =============================================================================
// Test 12 (Audit 1 Critical-2): Real ATOMIC_BLOCK Exercises platform.h (Not UNIT_TEST Stub)
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_12_RealBasepriAtomicBlock_UnlockedNestedEarlyReturnAndDisableComposition) {
    // Arrange
    const uint32_t peers = (1UL << THEJAS32_IRQ_UART0) |
                           (1UL << THEJAS32_IRQ_TIMER0) |
                           (1UL << THEJAS32_IRQ_SPI0);
    THEJAS32_INTR_CTRL.INTR_EN = peers;
    thejas32_host_mstatus = 0x00001888U;
    thejas32_host_mie = 0x00000800U;

    // Act: Enter real ATOMIC_BLOCK -> nested ATOMIC_BLOCK -> early return -> inner enter/exit -> inner __disable_irq/__enable_irq
    ATOMIC_BLOCK(NVIC_BUILD_PRIORITY(0, 1)) {
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
            << "Audit 1 Critical-2: ATOMIC_BLOCK() is masked by UNIT_TEST atomic_BASEPRI instead of testing real platform.h!";
        EXPECT_EQ(thejas32_intr_state.lock_depth, 1U);

        EXPECT_EQ(atomic_early_return_helper(true), 77);
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
        EXPECT_EQ(thejas32_intr_state.lock_depth, 1U);

        const uint32_t tok = thejas32_atomic_enter();
        EXPECT_EQ(thejas32_intr_state.lock_depth, 2U);
        thejas32_atomic_exit(tok);
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);
        EXPECT_EQ(thejas32_intr_state.lock_depth, 1U);

        __disable_irq();
        __enable_irq();
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U)
            << "__enable_irq() inside an active ATOMIC_BLOCK must keep INTR_EN == 0U until outer ATOMIC_BLOCK exits!";
    }

    // Assert: Outermost ATOMIC_BLOCK exit cleanly restores INTR_EN and clears lock_depth
    EXPECT_EQ(thejas32_intr_state.lock_depth, 0U);
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
    EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);

    // Also verify ATOMIC_BLOCK(0U) is a safe no-op when unlocked
    ATOMIC_BLOCK(0U) {
        EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);
        EXPECT_EQ(thejas32_intr_state.lock_depth, 0U);
    }
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, peers);

    // Real-world flight consequence:
    // Stubbing BASEPRI under UNIT_TEST hides real IRQ-masking composition defects across host test runs.
}

// =============================================================================
// Test 13 (Audit 1 Critical-1 & Critical-2): Pre-Unlock Fence Order & Bare-Metal __errno/__getreent
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_13_PreUnlockFenceOrderAndBaremetalReentErrnoContract) {
    // Part A (Critical-2): In platform.h, THEJAS32_MEMORY_FENCE() MUST execute BEFORE restoring INTR_EN
    // in both thejas32_atomic_exit() and __enable_irq(), and __set_BASEPRI_MAX must check global_disabled.
    static char hdr[40960];
    ASSERT_TRUE(read_repo_text("src/platform/ARIES/include/platform/platform.h", hdr, sizeof(hdr)));

    const char *exitFn = strstr(hdr, "thejas32_atomic_exit(uint32_t");
    const char *disFn = strstr(hdr, "__disable_irq(void)");
    ASSERT_TRUE(exitFn != nullptr && disFn != nullptr && exitFn < disFn);

    const char *exitFence = strstr(exitFn, "THEJAS32_MEMORY_FENCE()");
    const char *exitUnlock = strstr(exitFn, "THEJAS32_INTR_CTRL.INTR_EN = thejas32_intr_state.saved_en");
    ASSERT_TRUE(exitUnlock != nullptr && exitUnlock < disFn);
    EXPECT_TRUE(exitFence != nullptr && exitFence < exitUnlock)
        << "Audit 1 Critical-2: thejas32_atomic_exit() must emit THEJAS32_MEMORY_FENCE() BEFORE writing INTR_EN = saved_en!";

    const char *enFn = strstr(hdr, "__enable_irq(void)");
    const char *fastCode = strstr(hdr, "#define FAST_CODE");
    ASSERT_TRUE(enFn != nullptr && fastCode != nullptr && enFn < fastCode);
    const char *enFence = strstr(enFn, "THEJAS32_MEMORY_FENCE()");
    const char *enUnlock = strstr(enFn, "THEJAS32_INTR_CTRL.INTR_EN = thejas32_intr_state.saved_en");
    ASSERT_TRUE(enUnlock != nullptr && enUnlock < fastCode);
    EXPECT_TRUE(enFence != nullptr && enFence < enUnlock)
        << "Audit 1 Critical-2: __enable_irq() must emit THEJAS32_MEMORY_FENCE() BEFORE writing INTR_EN = saved_en!";

    const char *setMaxFn = strstr(hdr, "__set_BASEPRI_MAX(uint32_t");
    const char *setMaxNbFn = strstr(hdr, "__set_BASEPRI_MAX_nb(uint32_t");
    ASSERT_TRUE(setMaxFn != nullptr && setMaxNbFn != nullptr && setMaxFn < setMaxNbFn);
    const char *gdGuard = strstr(setMaxFn, "global_disabled");
    EXPECT_TRUE(gdGuard != nullptr && gdGuard < setMaxNbFn)
        << "Audit 1 Critical-2: __set_BASEPRI_MAX() must check global_disabled == 0U!";

    // Part B (Critical-1): system.c must provide non-NULL bare-metal __getreent() and __errno()
    // overriding libnosys.a(getreent.o) NULL return (which causes mcause=7 store fault at 0x00000000).
    static char sysBuf[40960];
    ASSERT_TRUE(read_repo_text("src/platform/ARIES/system.c", sysBuf, sizeof(sysBuf)));
    EXPECT_NE(strstr(sysBuf, "__getreent(void)"), nullptr)
        << "Audit 1 Critical-1: system.c must implement non-NULL bare-metal __getreent() (ref: ESP32/system.c)!";
    EXPECT_NE(strstr(sysBuf, "__errno(void)"), nullptr)
        << "Audit 1 Critical-1: system.c must implement bare-metal __errno() pointing into static .bss storage!";

    // Real-world flight consequence:
    // Without a pre-unlock fence, RVWMO/compiler reordering can expose uninitialized critical-section state
    // to an ISR; without __getreent/__errno, sqrtf(x<0) or CLI strtoull overflow traps at address 0x0.
}

// =============================================================================
// Test 14 (Audit 1 High-3): systemReset() & Bootloader Reset Disarm Timer 2 Alongside Timer 0/1 & UARTs
// =============================================================================
TEST_F(AriesAtomicsH19Test, Test_14_SystemResetAndBootloader_DisarmTimer2AlongsideTimer0AndUarts) {
    // Arrange: Arm Timer 0, Timer 1, Timer 2 (e.g., deadman watchdog), UART0, UART1, and INTR_EN
    THEJAS32_INTR_CTRL.INTR_EN = 0xFFFFFFFFUL;
    THEJAS32_TIMER(0).Control = 0x03U;
    THEJAS32_TIMER(1).Control = 0x03U;
    THEJAS32_TIMER(2).Control = 0x03U;
    THEJAS32_TIMER(2).LoadCount = 150000000UL;
    THEJAS32_UART(0).UART_IE = 0x01U;
    THEJAS32_UART(1).UART_IE = 0x01U;
    THEJAS32_UART(2).UART_IE = 0x01U;
    thejas32_host_mstatus = 0x00001888U;

    // Act 1: Soft system reset
    systemReset();

    // Assert 1: Timer 2 stopped & cleared alongside Timer 0, Timer 1, UART0..2, and INTR_EN
    EXPECT_EQ(THEJAS32_TIMER(2).Control, 0U)
        << "Audit 1 High-3: systemReset() omitted disarming THEJAS32_TIMER(2)!";
    EXPECT_EQ(THEJAS32_TIMER(0).Control, 0U);
    EXPECT_EQ(THEJAS32_TIMER(1).Control, 0U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0U);
    EXPECT_EQ(THEJAS32_UART(1).UART_IE, 0U);
    EXPECT_EQ(THEJAS32_UART(2).UART_IE, 0U)
        << "Audit 3 High-2: thejas32_disarm_peripherals_for_reset() omitted THEJAS32_UART(2).UART_IE!";
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN, 0U);

    // Act 2: Re-arm Timer 2 and invoke bootloader reset
    THEJAS32_TIMER(2).Control = 0x03U;
    systemResetToBootloader(BOOTLOADER_REQUEST_ROM);
    EXPECT_EQ(THEJAS32_TIMER(2).Control, 0U)
        << "Audit 1 High-3: systemResetToBootloader() must also disarm THEJAS32_TIMER(2)!";

    // Real-world flight consequence:
    // Leaving Timer 2 active across a soft reboot fires IRQ 9 prematurely before the fresh image installs handlers.
}

} // namespace
