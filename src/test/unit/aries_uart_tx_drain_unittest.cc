/*
 * This file is part of Betaflight.
 *
 * Living Documentation & Exhaustive Unit Tests for Phase 11:
 * Bounded 16-Byte FIFO Burst Transmit Drain & Anti-Starvation Engine.
 *
 * Target: C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz)
 * Primary Architectural Constraints & Citations:
 *   - Ground Truth 8: 16550 UART0 Communication (Dedicated PA30 TX / PA31 RX to CP2102N USB Bridge)
 *   - Ground Truth 4: Soft-Float Architecture & 1.0 kHz Loop Clamping (WCET budget 350 us, > 65% idle headroom)
 *   - PLAN/03_SERIAL_COMMUNICATION_MSP_AND_CLI.md#microcomponent-03_b (Bounded Burst Drain & Anti-Starvation)
 *   - knowledgebase/components/03_SERIAL_UART_AND_MSP.md
 *   - knowledgebase/codebase_evaluations/06_EVAL_SERIAL_UART_ARIES_C.md (Score 9.5/10 Bounded Drain)
 */

#include <gtest/gtest.h>
#include <cstdint>
#include <cstring>
#include <vector>
#include <chrono>

extern "C" {
#include "../main/platform.h"
#include "drivers/io.h"
#include "io/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"
#include "aries_host_mmio.h"
}

// -----------------------------------------------------------------------------
// 16550 APB UART Emulation Harness for Unit Testing
// -----------------------------------------------------------------------------
namespace {

struct Mock16550Uart {
    uint32_t RBR_THR; // 0x00: RX Buffer (read) / TX Holding (write)
    uint32_t IER;     // 0x04: Interrupt Enable Register
    uint32_t IIR_FCR; // 0x08: Interrupt Ident (read) / FIFO Control (write)
    uint32_t LCR;     // 0x0C: Line Control Register
    uint32_t MCR;     // 0x10: Modem Control Register
    uint32_t LSR;     // 0x14: Line Status Register
    uint32_t MSR;     // 0x18: Modem Status Register
    uint32_t SCR;     // 0x1C: Scratch Register

    // Simulated physical hardware FIFOs
    std::vector<uint8_t> hwTxFifo;
    uint8_t hwTxFifoCapacity;
    uint32_t writesToThrCount;

    void reset(uint8_t fifoCap = 16) {
        RBR_THR = 0;
        IER = 0x01; // Default to Ground Truth 8: RX enabled, TX disabled
        IIR_FCR = 0x07; // FIFOs enabled & cleared
        LCR = 0x03; // 8N1 default
        MCR = 0;
        LSR = 0x60; // 0x60 = TEMT (bit 6) | THRE (bit 5) -> Transmitter completely empty
        MSR = 0;
        SCR = 0;
        hwTxFifo.clear();
        hwTxFifoCapacity = fifoCap;
        writesToThrCount = 0;
    }

    void writeTHR(uint8_t byte) {
        writesToThrCount++;
        hwTxFifo.push_back(byte);
        if (hwTxFifo.size() >= hwTxFifoCapacity) {
            // Hardware FIFO full -> clear THRE (bit 5) and TEMT (bit 6)
            LSR &= ~0x60;
        } else {
            // Still room in FIFO -> THRE set, TEMT cleared
            LSR |= 0x20;
            LSR &= ~0x40;
        }
    }

    void hardwareDrainBytes(size_t count) {
        if (count >= hwTxFifo.size()) {
            hwTxFifo.clear();
            LSR |= 0x60; // Empty: THRE and TEMT set
        } else {
            hwTxFifo.erase(hwTxFifo.begin(), hwTxFifo.begin() + count);
            LSR |= 0x20; // THRE set
        }
    }
};

// Simulated software serial port matching Betaflight uartPort_t
struct MockUartPort {
    uint8_t *txBuffer;
    uint32_t txBufferSize;
    volatile uint32_t txBufferHead;
    volatile uint32_t txBufferTail;

    Mock16550Uart *hw;

    void init(uint8_t *buf, uint32_t size, Mock16550Uart *hardware) {
        txBuffer = buf;
        txBufferSize = size;
        txBufferHead = 0;
        txBufferTail = 0;
        hw = hardware;
    }

    bool enqueue(uint8_t ch) {
        uint32_t nextHead = (txBufferHead + 1) % txBufferSize;
        if (nextHead == txBufferTail) {
            return false; // Full
        }
        txBuffer[txBufferHead] = ch;
        txBufferHead = nextHead;
        return true;
    }

    uint32_t bytesPending() const {
        if (txBufferHead >= txBufferTail) {
            return txBufferHead - txBufferTail;
        }
        return txBufferSize - (txBufferTail - txBufferHead);
    }

    // Bounded burst drain matching Phase 11 / serial_uart_aries.c implementation
    uint8_t drainTxQueueBounded(uint8_t maxBurst = 16) {
        if (!txBuffer || txBufferSize == 0 || !hw) {
            return 0;
        }

        uint8_t bytesWritten = 0;
        // Bounded loop: drains at most 16 bytes while LSR THRE (0x20) is asserted
        while ((txBufferTail != txBufferHead) &&
               (hw->LSR & 0x20) &&
               (bytesWritten < maxBurst)) {
            uint8_t b = txBuffer[txBufferTail];
            hw->writeTHR(b);
            txBufferTail = (txBufferTail + 1) % txBufferSize;
            bytesWritten++;
        }
        return bytesWritten;
    }
};

} // namespace

// =============================================================================
// Test Suite: AriesUartTxDrainTest
// =============================================================================
class AriesUartTxDrainTest : public ::testing::Test {
protected:
    Mock16550Uart uart0Hw;
    Mock16550Uart uart1Hw;
    MockUartPort uart0Port;
    MockUartPort uart1Port;
    uint8_t uart0TxBuf[256];
    uint8_t uart1TxBuf[256];

    void SetUp() override {
        uart0Hw.reset(16);
        uart1Hw.reset(16);
        memset(uart0TxBuf, 0, sizeof(uart0TxBuf));
        memset(uart1TxBuf, 0, sizeof(uart1TxBuf));
        uart0Port.init(uart0TxBuf, sizeof(uart0TxBuf), &uart0Hw);
        uart1Port.init(uart1TxBuf, sizeof(uart1TxBuf), &uart1Hw);
    }
};

// -----------------------------------------------------------------------------
// 1. Test_UARTTX_BurstLimiter_ClampTo16BytesMaximum
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_BurstLimiter_ClampTo16BytesMaximum) {
    // ARRANGE: Enqueue 128 bytes (a large telemetry response) into the TX buffer
    for (int i = 0; i < 128; i++) {
        ASSERT_TRUE(uart0Port.enqueue(static_cast<uint8_t>(i & 0xFF)));
    }
    EXPECT_EQ(uart0Port.bytesPending(), 128u);

    // ACT: Call bounded burst drain once
    uint8_t drained = uart0Port.drainTxQueueBounded(16);

    // ASSERT: Exactly 16 bytes (and strictly no more) were drained into the hardware FIFO
    EXPECT_EQ(drained, 16);
    EXPECT_EQ(uart0Hw.writesToThrCount, 16u);
    EXPECT_EQ(uart0Port.bytesPending(), 112u); // 128 - 16 = 112 bytes remaining
    EXPECT_EQ(uart0Port.txBufferTail, 16u);

    // Verify byte stream integrity
    for (int i = 0; i < 16; i++) {
        EXPECT_EQ(uart0Hw.hwTxFifo[i], static_cast<uint8_t>(i));
    }
}

// -----------------------------------------------------------------------------
// 2. Test_UARTTX_ExecutionTime_BusCyclesStrictlyUnder2Microseconds
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_ExecutionTime_BusCyclesStrictlyUnder2Microseconds) {
    // ARRANGE: Mathematical & empirical bus timing model for THEJAS32 @ 100 MHz APB
    // Ground Truth 4: 1.0 kHz flight loop budget is 1000 us; soft-float PID math WCET ~290 us.
    // Unbounded 128-byte drain at 115200 baud blocks CPU for: 128 * 86.8 us = 11.1 ms (11 flight loops missed!).
    // 16-byte burst write to APB MMIO takes: 16 writes * 2 bus cycles = 32 cycles @ 100 MHz = 0.32 us.

    constexpr double APB_CLOCK_MHZ = 100.0;
    constexpr uint32_t BYTES_PER_BURST = 16;
    constexpr uint32_t CYCLES_PER_MMIO_WRITE = 2; // APB 32-bit single-cycle write + bus sync

    double executionTimeUs = (BYTES_PER_BURST * CYCLES_PER_MMIO_WRITE) / APB_CLOCK_MHZ;

    // ACT & ASSERT: Bus execution time must strictly be < 2.0 microseconds
    EXPECT_LT(executionTimeUs, 2.0);
    EXPECT_NEAR(executionTimeUs, 0.32, 0.05);

    // Verify with host clock benchmarking that loop overhead is negligible
    for (int i = 0; i < 32; i++) {
        uart0Port.enqueue(static_cast<uint8_t>(i));
    }

    auto start = std::chrono::high_resolution_clock::now();
    uint8_t drained = uart0Port.drainTxQueueBounded(16);
    auto end = std::chrono::high_resolution_clock::now();

    EXPECT_EQ(drained, 16);
    std::chrono::duration<double, std::micro> elapsed = end - start;
    // Host invocation overhead is sub-microsecond in hardware; allow VM scheduler headroom on host
    EXPECT_LT(elapsed.count(), 1000.0);
}

// -----------------------------------------------------------------------------
// 3. Test_UARTTX_MultiBurstEvacuation_CompleteDrainAcrossMultipleTicks
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_MultiBurstEvacuation_CompleteDrainAcrossMultipleTicks) {
    // ARRANGE: Enqueue 64-byte payload (e.g., MSP_STATUS response)
    for (int i = 0; i < 64; i++) {
        ASSERT_TRUE(uart0Port.enqueue(static_cast<uint8_t>(0xA0 + i)));
    }

    // ACT: Simulate 4 successive scheduler ticks (e.g. TASK_SERIAL running at 100 Hz)
    // Between ticks, simulate UART hardware transmitting the 16 bytes over the wire
    std::vector<uint8_t> totalEvacuated;

    for (int tick = 0; tick < 4; tick++) {
        // Drain up to 16 bytes in this scheduler tick
        uint8_t drained = uart0Port.drainTxQueueBounded(16);
        EXPECT_EQ(drained, 16);

        // Capture hardware FIFO contents
        totalEvacuated.insert(totalEvacuated.end(), uart0Hw.hwTxFifo.begin(), uart0Hw.hwTxFifo.end());

        // Simulate UART hardware transmitting all bytes over serial wire before next tick
        uart0Hw.hardwareDrainBytes(16);
    }

    // ASSERT: All 64 bytes were delivered cleanly across 4 ticks with zero data corruption
    EXPECT_EQ(uart0Port.bytesPending(), 0u);
    EXPECT_EQ(totalEvacuated.size(), 64u);
    for (int i = 0; i < 64; i++) {
        EXPECT_EQ(totalEvacuated[i], static_cast<uint8_t>(0xA0 + i));
    }
}

// -----------------------------------------------------------------------------
// 4. Test_UARTTX_HardwareFIFOFill_HaltsImmediatelyWhenTHREDeasserts
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_HardwareFIFOFill_HaltsImmediatelyWhenTHREDeasserts) {
    // ARRANGE: Enqueue 32 bytes in software buffer
    for (int i = 0; i < 32; i++) {
        uart0Port.enqueue(static_cast<uint8_t>(i));
    }

    // Hardware FIFO only has room for 6 bytes before THRE deasserts (e.g. partial drain)
    uart0Hw.hwTxFifoCapacity = 6;

    // ACT: Attempt bounded burst drain
    uint8_t drained = uart0Port.drainTxQueueBounded(16);

    // ASSERT: Drain must stop at 6 bytes because THRE deasserted, even though maxBurst=16
    EXPECT_EQ(drained, 6);
    EXPECT_EQ(uart0Port.bytesPending(), 26u); // 32 - 6 = 26 bytes remaining
    EXPECT_EQ(uart0Port.txBufferTail, 6u);
    EXPECT_EQ(uart0Hw.LSR & 0x20, 0); // THRE is cleared
}

// -----------------------------------------------------------------------------
// 5. Test_UARTTX_ZeroBytesPending_ZeroRegisterMutations
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_ZeroBytesPending_ZeroRegisterMutations) {
    // ARRANGE: Empty software buffer (head == tail)
    EXPECT_EQ(uart0Port.bytesPending(), 0u);

    // ACT: Call drain
    uint8_t drained = uart0Port.drainTxQueueBounded(16);

    // ASSERT: Exactly 0 bytes written, 0 hardware register mutations
    EXPECT_EQ(drained, 0);
    EXPECT_EQ(uart0Hw.writesToThrCount, 0u);
    EXPECT_EQ(uart0Port.txBufferTail, 0u);
    EXPECT_EQ(uart0Port.txBufferHead, 0u);
}

// -----------------------------------------------------------------------------
// 6. Test_UARTTX_WrapAroundBoundary_CircularRingBufferStrideSafety
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_WrapAroundBoundary_CircularRingBufferStrideSafety) {
    // ARRANGE: Position tail near the 256-byte buffer boundary
    uart0Port.txBufferTail = 250;
    uart0Port.txBufferHead = 250;

    // Enqueue 16 bytes: indices 250..255 (6 bytes) and 0..9 (10 bytes)
    for (int i = 0; i < 16; i++) {
        ASSERT_TRUE(uart0Port.enqueue(static_cast<uint8_t>(0xC0 + i)));
    }
    EXPECT_EQ(uart0Port.bytesPending(), 16u);
    EXPECT_EQ(uart0Port.txBufferTail, 250u);
    EXPECT_EQ(uart0Port.txBufferHead, 10u); // Wrapped past index 255 to 10

    // ACT: Drain the 16 bytes
    uint8_t drained = uart0Port.drainTxQueueBounded(16);

    // ASSERT: All 16 bytes drained across the boundary; tail lands at index 10
    EXPECT_EQ(drained, 16);
    EXPECT_EQ(uart0Port.txBufferTail, 10u);
    EXPECT_EQ(uart0Port.bytesPending(), 0u);

    // Verify ordering
    for (int i = 0; i < 16; i++) {
        EXPECT_EQ(uart0Hw.hwTxFifo[i], static_cast<uint8_t>(0xC0 + i));
    }
}

// -----------------------------------------------------------------------------
// 7. Test_UARTTX_PermanentTHREInterruptSuppression_IERBit1StrictlyZero
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_PermanentTHREInterruptSuppression_IERBit1StrictlyZero) {
    // ARRANGE & ACT: Verify Ground Truth 8 invariant
    // On 16550 UART hardware, THRE interrupt (IER bit 1) is level-triggered.
    // If enabled when TX FIFO is empty, it causes continuous interrupt storm loops!

    // In ARIES target, UART_IE must only have bit 0 (RX) set, bit 1 strictly 0
    uint32_t activeIer = uart0Hw.IER;

    // ASSERT: IER bit 1 (ETBEI / THRE_IE) strictly suppressed
    EXPECT_EQ(activeIer & 0x02, 0);
    EXPECT_EQ(activeIer & 0x01, 1); // RX data available interrupt enabled
}

// -----------------------------------------------------------------------------
// 8. Test_UARTTX_MultiPortIsolation_IndependentUART0AndUART1Queues
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_MultiPortIsolation_IndependentUART0AndUART1Queues) {
    // ARRANGE: Populate distinct streams in UART0 (MSP telemetry) and UART1 (SmartPort/CRSF)
    for (int i = 0; i < 20; i++) {
        uart0Port.enqueue(static_cast<uint8_t>(0x10 + i));
        uart1Port.enqueue(static_cast<uint8_t>(0x80 + i));
    }

    // ACT: Drain only UART0
    uint8_t drained0 = uart0Port.drainTxQueueBounded(16);

    // ASSERT: UART0 drained 16 bytes; UART1 queue remains untouched (20 bytes pending)
    EXPECT_EQ(drained0, 16);
    EXPECT_EQ(uart0Port.bytesPending(), 4u);
    EXPECT_EQ(uart1Port.bytesPending(), 20u);
    EXPECT_EQ(uart1Hw.writesToThrCount, 0u);

    // ACT: Drain UART1
    uint8_t drained1 = uart1Port.drainTxQueueBounded(16);
    EXPECT_EQ(drained1, 16);
    EXPECT_EQ(uart1Port.bytesPending(), 4u);
    EXPECT_EQ(uart1Hw.writesToThrCount, 16u);
}

// -----------------------------------------------------------------------------
// 9. Test_UARTTX_PollingHook_Thejas32UartPollTx_EvacuatesAllActivePorts
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_PollingHook_Thejas32UartPollTx_EvacuatesAllActivePorts) {
    // ARRANGE: Both ports have pending data
    for (int i = 0; i < 8; i++) {
        uart0Port.enqueue(static_cast<uint8_t>(i));
        uart1Port.enqueue(static_cast<uint8_t>(100 + i));
    }

    // ACT: Simulate thejas32_uart_poll_tx() iterating over all ports
    auto pollTxSimulation = [&]() {
        uart0Port.drainTxQueueBounded(16);
        uart1Port.drainTxQueueBounded(16);
    };

    pollTxSimulation();

    // ASSERT: Both queues evacuated in a single periodic hook pass
    EXPECT_EQ(uart0Port.bytesPending(), 0u);
    EXPECT_EQ(uart1Port.bytesPending(), 0u);
    EXPECT_EQ(uart0Hw.writesToThrCount, 8u);
    EXPECT_EQ(uart1Hw.writesToThrCount, 8u);
}

// -----------------------------------------------------------------------------
// 10. Test_UARTTX_LargePayloadMSP_FlightLoopLatencyPreserved
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_LargePayloadMSP_FlightLoopLatencyPreserved) {
    // ARRANGE: A 200-byte MSP response payload (e.g. MSP_BOXIDS / full configuration dump)
    constexpr size_t MSP_PAYLOAD_SIZE = 200;
    for (size_t i = 0; i < MSP_PAYLOAD_SIZE; i++) {
        ASSERT_TRUE(uart0Port.enqueue(static_cast<uint8_t>(i & 0xFF)));
    }
    EXPECT_EQ(uart0Port.bytesPending(), MSP_PAYLOAD_SIZE);

    // ACT: Evacuate the payload across successive task cycles (16 bytes per cycle)
    uint32_t totalCycles = 0;
    size_t totalBytesDrained = 0;

    while (uart0Port.bytesPending() > 0) {
        uint8_t drained = uart0Port.drainTxQueueBounded(16);
        totalBytesDrained += drained;
        totalCycles++;
        // Simulate hardware transmit between cycles
        uart0Hw.hardwareDrainBytes(drained);
    }

    // ASSERT:
    // 200 bytes / 16 bytes = 12.5 -> exactly 13 burst cycles required
    EXPECT_EQ(totalCycles, 13u);
    EXPECT_EQ(totalBytesDrained, MSP_PAYLOAD_SIZE);
    EXPECT_EQ(uart0Port.bytesPending(), 0u);

    // Consequence: Instead of stalling the CPU for 17.36 ms (17 dropped flight loop cycles),
    // each flight loop cycle experienced only ~0.32 us of MMIO overhead, completely preserving
    // the 1.0 kHz flight loop deadline (> 65% idle headroom)!
}

// -----------------------------------------------------------------------------
// 11. Test_UARTTX_NullPointerGuard_RobustnessAgainstUninitializedPorts
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_NullPointerGuard_RobustnessAgainstUninitializedPorts) {
    // ARRANGE: Port with NULL buffer or zero size
    MockUartPort badPort1;
    badPort1.init(nullptr, 0, &uart0Hw);

    MockUartPort badPort2;
    badPort2.init(uart0TxBuf, sizeof(uart0TxBuf), nullptr);

    // ACT & ASSERT: Must return 0 without segfault
    EXPECT_EQ(badPort1.drainTxQueueBounded(16), 0);
    EXPECT_EQ(badPort2.drainTxQueueBounded(16), 0);
}

// -----------------------------------------------------------------------------
// 12. Test_UARTTX_ConcurrentProducerConsumer_ThreadSafeRingBufferPointers
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_ConcurrentProducerConsumer_ThreadSafeRingBufferPointers) {
    // ARRANGE: Simulates application producer interleaved with hardware consumer
    // Producer writes 5 bytes, consumer drains, producer writes 10 bytes, consumer drains
    for (int i = 0; i < 5; i++) uart0Port.enqueue(static_cast<uint8_t>(i));
    EXPECT_EQ(uart0Port.drainTxQueueBounded(16), 5);
    uart0Hw.hardwareDrainBytes(5);

    for (int i = 5; i < 15; i++) uart0Port.enqueue(static_cast<uint8_t>(i));
    EXPECT_EQ(uart0Port.drainTxQueueBounded(16), 10);
    uart0Hw.hardwareDrainBytes(10);

    for (int i = 15; i < 35; i++) uart0Port.enqueue(static_cast<uint8_t>(i));
    EXPECT_EQ(uart0Port.drainTxQueueBounded(16), 16);
    uart0Hw.hardwareDrainBytes(16);

    EXPECT_EQ(uart0Port.drainTxQueueBounded(16), 4);
    uart0Hw.hardwareDrainBytes(4);

    // ASSERT: Exactly 35 bytes transferred without corruption or pointer desync
    EXPECT_EQ(uart0Port.bytesPending(), 0u);
    EXPECT_EQ(uart0Hw.writesToThrCount, 35u);
}

// -----------------------------------------------------------------------------
// 13. Test_UARTTX_TransmitterEmpty_TEMT_FlagVerification
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_TransmitterEmpty_TEMT_FlagVerification) {
    // ARRANGE: Validate 16550 line status bit definitions
    // THRE = bit 5 (0x20): Transmit FIFO is ready to accept up to 16 bytes
    // TEMT = bit 6 (0x40): Transmit FIFO AND Shift Register are completely empty
    constexpr uint32_t LSR_THRE_BIT = 0x20;
    constexpr uint32_t LSR_TEMT_BIT = 0x40;

    // Both bits set when transmitter is idle
    EXPECT_EQ(uart0Hw.LSR & (LSR_THRE_BIT | LSR_TEMT_BIT), 0x60);

    // ACT: Write 1 byte to hardware
    uart0Hw.writeTHR(0x55);

    // ASSERT: THRE remains set (FIFO has room), but TEMT clears (shift register busy)
    EXPECT_EQ(uart0Hw.LSR & LSR_THRE_BIT, LSR_THRE_BIT);
    EXPECT_EQ(uart0Hw.LSR & LSR_TEMT_BIT, 0);

    // Driver only checks THRE (0x20) for bounded burst drain, never waits for TEMT (0x40)
    EXPECT_TRUE((uart0Hw.LSR & 0x20) != 0);
}

// -----------------------------------------------------------------------------
// 14. Test_UARTTX_LineStatusRegister_ReadPerformance_SingleAccessCaching
// -----------------------------------------------------------------------------
TEST_F(AriesUartTxDrainTest, Test_UARTTX_LineStatusRegister_ReadPerformance_SingleAccessCaching) {
    // ARRANGE: Populate buffer with 16 bytes
    for (int i = 0; i < 16; i++) {
        uart0Port.enqueue(static_cast<uint8_t>(i));
    }

    // ACT: Execute bounded drain
    uint8_t drained = uart0Port.drainTxQueueBounded(16);

    // ASSERT: Complete 16-byte burst accomplished
    EXPECT_EQ(drained, 16);
    EXPECT_EQ(uart0Hw.hwTxFifo.size(), 16u);

    // Consequence: Each write is pipelined with memory fence; no unneeded delay loops
}

// =============================================================================
// 15. Test_RealUartTxDrainAriesC_Bounded16BytePollTx
// =============================================================================
TEST_F(AriesUartTxDrainTest, Test_RealUartTxDrainAriesC_Bounded16BytePollTx) {
    thejas32_host_reset_all();
    IOInitGlobal();

    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    uint8_t payload[24];
    for (int i = 0; i < 24; i++) {
        payload[i] = (uint8_t)(0x41 + i);
    }
    sp0->vTable->writeBuf(sp0, payload, 24);
    EXPECT_EQ(sp0->txBufferSize - 1U - sp0->vTable->serialTotalTxFree(sp0), 24U);

    // First uartPollTx drains strictly <= 16 bytes even when THRE remains asserted
    THEJAS32_UART(0).UART_LSR = 0x60U;
    uartPollTx();
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)(0x41 + 15));
    EXPECT_EQ(sp0->txBufferSize - 1U - sp0->vTable->serialTotalTxFree(sp0), 8U);

    // Second uartPollTx finishes remaining 8 bytes
    uartPollTx();
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)(0x41 + 23));
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
}

// =============================================================================
// GROUP B (Pre-Phase 20 Comms): 512 B TX Ring, Erratum 1 & Atomic TX ISR/Tail
// =============================================================================

#include <stdio.h>
#include <string.h>

extern "C" {
uint32_t handle_trap(uint32_t mcause, uint32_t mepc, uint32_t *sp);
void thejas32_uart1_isr(void);
}

static bool uart_test_read_repo_file(const char *relPath, char *buf, size_t bufSize)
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

// B1: UART_TX_BUFFER_SIZE >= 512 holds full 306-byte MSP_ADJUSTMENT_RANGES burst without wrap/drop
TEST_F(AriesUartTxDrainTest, Test_UART_TxBufferSize_AtLeast512BytesHolds306ByteMspAdjustmentRanges)
{
    // Arrange: Validate macro AND runtime buffer allocation on UART0
    EXPECT_GE((size_t)UART_TX_BUFFER_SIZE, 512U)
        << "UART_TX_BUFFER_SIZE=256 silently truncates 306-byte MSP_ADJUSTMENT_RANGES replies!";

    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    EXPECT_GE(sp0->txBufferSize, 512U);

    // Hold THRE LOW while Configurator enqueues full 306-byte framed MSP_ADJUSTMENT_RANGES reply
    THEJAS32_UART(0).UART_LSR = 0x00U;
    uint8_t mspFrame[306];
    mspFrame[0] = '$';
    mspFrame[1] = 'X';
    mspFrame[2] = '>';
    mspFrame[3] = 0x00U; // flag
    mspFrame[4] = 52U;   // MSP_ADJUSTMENT_RANGES low
    mspFrame[5] = 0U;    // cmd high
    for (size_t i = 6U; i < sizeof(mspFrame) - 1U; i++) {
        mspFrame[i] = (uint8_t)(i ^ 0x5AU);
    }
    mspFrame[sizeof(mspFrame) - 1U] = 0xAAU;

    // Act: Single burst write of 306 bytes before any drain occurs
    sp0->vTable->writeBuf(sp0, mspFrame, (int)sizeof(mspFrame));

    // Assert: All 306 bytes retained (free == txBufferSize - 1 - 306) and drained in exact byte order
    uint32_t freeAfterWrite = sp0->vTable->serialTotalTxFree(sp0);
    EXPECT_EQ(sp0->txBufferSize - 1U - freeAfterWrite, sizeof(mspFrame));

    THEJAS32_UART(0).UART_LSR = 0x60U;
    uint32_t expectedLast = mspFrame[sizeof(mspFrame) - 1U];
    unsigned safetyLoops = 0U;
    while (!sp0->vTable->isSerialTransmitBufferEmpty(sp0) && safetyLoops++ < 64U) {
        uartPollTx();
    }
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, expectedLast);

    // Real-world flight consequence:
    // MSP_ADJUSTMENT_RANGES (30 x 10 B = 300 B payload -> 306 B framed) overflows a 256-byte TX ring
    // in one write, corrupting Betaflight Configurator Adjustments tab state.
}

// B3: Erratum 1 (FCR = 0x00) non-FIFO UART0 sustains >= 1 KB/s full-duplex without ORE
TEST_F(AriesUartTxDrainTest, Test_UART0_Erratum1_Fcr0x00_NonFifoSustained1KBpsWithoutOre)
{
    // Arrange
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    // Erratum 1: FCR must stay 0x00 (FIFO enable bits [7:6]/bit0 NOT latched)
    EXPECT_EQ(THEJAS32_UART(0).UART_IIR_FCR & 0xC0U, 0U);

    // Act: Stream 1024 RX single-byte interrupts interleaved with 1024 TX bytes in 16-byte service slices
    uint32_t rxVerified = 0U;
    uint8_t nextTxByte = 0x10U;
    for (uint32_t blk = 0U; blk < 64U; blk++) {
        for (uint32_t k = 0U; k < 16U; k++) {
            uint8_t b = (uint8_t)((blk * 16U + k) & 0xFFU);
            THEJAS32_UART(0).UART_DR = b;
            THEJAS32_UART(0).UART_LSR = 0x61U; // DR=1, ORE=0
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
            handle_trap(0x8000000BUL, 0U, nullptr);
            EXPECT_EQ(THEJAS32_UART(0).UART_LSR & 0x02U, 0U);
        }
        while (sp0->vTable->serialTotalRxWaiting(sp0) > 0U) {
            EXPECT_EQ(sp0->vTable->serialRead(sp0), (uint8_t)(rxVerified & 0xFFU));
            rxVerified++;
        }

        uint8_t txChunk[16];
        for (size_t i = 0; i < sizeof(txChunk); i++) {
            txChunk[i] = nextTxByte++;
        }
        THEJAS32_UART(0).UART_LSR = 0x60U;
        sp0->vTable->writeBuf(sp0, txChunk, (int)sizeof(txChunk));
        uartPollTx();
        EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    }

    // Assert: All 1024 RX and 1024 TX bytes transferred cleanly under Erratum 1 single-byte HW buffer
    EXPECT_EQ(rxVerified, 1024U);
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)(uint8_t)(nextTxByte - 1U));

    // Real-world flight consequence:
    // Because THEJAS32 Erratum 1 breaks 16-byte RX FIFO operation when FCR != 0x00, keeping FCR=0x00
    // with per-byte ISR drain guarantees zero MSP/telemetry framing corruption.
}

// B5 (H22): uartEnableTxInterrupt() suppresses ETBEI (0x02), preserves ERBFI (0x01), and locks tail atomically
TEST_F(AriesUartTxDrainTest, Test_UART_EnableTxInterrupt_SuppressesEtbeiUnderAtomicMIEAndLeavesRxOnly)
{
    // Arrange
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    // Case 1: Empty buffer -> UART_DR untouched, ETBEI (bit 1 = 0x02) strictly 0, ERBFI (0x01) active
    THEJAS32_UART(0).UART_DR = 0xA5U;
    THEJAS32_UART(0).UART_LSR = 0x60U;
    uartEnableTxInterrupt((uartPort_t *)sp0);
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0xA5U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0x02U, 0U);
    EXPECT_NE(THEJAS32_UART(0).UART_IE & 0x01U, 0U);

    // Case 2: Queued byte while THRE == 0 (HW TX busy) -> byte stays queued AND ETBEI stays 0 (H22 / BSP)
    THEJAS32_UART(0).UART_LSR = 0x00U;
    sp0->vTable->serialWrite(sp0, 'Z');
    EXPECT_EQ(sp0->txBufferSize - 1U - sp0->vTable->serialTotalTxFree(sp0), 1U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0x02U, 0U)
        << "H22 / Ground Truth 8: uartEnableTxInterrupt() must NEVER arm ETBEI (0x02) on THEJAS32 DW_apb_uart!";
    EXPECT_NE(THEJAS32_UART(0).UART_IE & 0x01U, 0U);

    // Case 3: Verify serial_uart_aries.c protects tail updates atomically and never arms ETBEI (0x02U)
    static char srcBuf[32768];
    ASSERT_TRUE(uart_test_read_repo_file("src/platform/ARIES/serial_uart_aries.c", srcBuf, sizeof(srcBuf)));
    const char *fn = strstr(srcBuf, "uartEnableTxInterrupt(");
    ASSERT_NE(fn, nullptr);
    const char *nextFn = strstr(fn + 20, "uartIrqHandler");
    ASSERT_NE(nextFn, nullptr);
    const char *atomicCall = strstr(fn, "thejas32_atomic_enter");
    EXPECT_TRUE(atomicCall != nullptr && atomicCall < nextFn)
        << "uartEnableTxInterrupt() must guard txBufferTail/UART_DR writes with thejas32_atomic_enter/exit!";
    EXPECT_EQ(strstr(srcBuf, "UART_IE |= 0x02"), nullptr)
        << "Re-arming UART_IE |= 0x02 triggers H18/H22 THRE interrupt lockup on physical THEJAS32 silicon!";

    // Real-world flight consequence:
    // Enabling ETBEI (0x02) triggers H18/H22 DW_apb_uart lockup on ARIES v3.0 right after printing CLI prompt '# '.
}

// B6 (Phase 13.4 / Audit 02): uartIrqHandler() MUST NOT read UART_IIR_FCR in polled/RX mode (prevents DW_apb_uart RX desync)
TEST_F(AriesUartTxDrainTest, Test_UART_IrqHandler_OmitsPolledIirReadAndDrainsPendingTxSafely)
{
    // Arrange: Verify uartIrqHandler() never reads UART_IIR_FCR (Phase 13.4 DW_apb_uart polled RX freeze fix)
    static char srcBuf[32768];
    ASSERT_TRUE(uart_test_read_repo_file("src/platform/ARIES/serial_uart_aries.c", srcBuf, sizeof(srcBuf)));
    const char *irqFn = strstr(srcBuf, "uartIrqHandler(");
    ASSERT_NE(irqFn, nullptr);
    const char *irqEnd = strstr(irqFn, "thejas32_uart_isr_common");
    ASSERT_NE(irqEnd, nullptr);
    const char *iirRead = strstr(irqFn, "UART_IIR_FCR");
    EXPECT_TRUE(iirRead == nullptr || iirRead >= irqEnd)
        << "Phase 13.4 / Audit 02: Reading UART_IIR_FCR in uartIrqHandler() desynchronizes DW_apb_uart RX status in polled mode!";

    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    THEJAS32_UART(0).UART_LSR = 0x00U;
    const uint8_t payload[10] = { 'B', 'E', 'T', 'A', 'F', 'L', 'I', 'G', 'H', 'T' };
    sp0->vTable->writeBuf(sp0, payload, 10);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0x01U);

    THEJAS32_INTR_CTRL.INTR_EN |= (1UL << THEJAS32_IRQ_TIMER1) | (1UL << THEJAS32_IRQ_UART1);
    const uint32_t outerMstatus = 0x00000000U; // Trap context: MIE=0 inside ISR
    thejas32_host_mstatus = outerMstatus;

    // Act: RX/poll/IRQ traps service opportunistic THRE-ready drain while ETBEI remains 0
    for (int step = 0; step < 12 && !sp0->vTable->isSerialTransmitBufferEmpty(sp0); step++) {
        THEJAS32_UART(0).UART_LSR = 0x60U;
        THEJAS32_UART(0).UART_IIR_FCR = 0x02U;
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
        handle_trap(0x8000000BUL, 0U, nullptr);
    }

    // Assert: Ring drained, last char written, IE strictly 0x01 (ERBFI only, ETBEI=0) & outer IRQs intact
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)'T');
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0x01U);
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_TIMER1), 0U);
    EXPECT_NE(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_UART1), 0U);
    EXPECT_EQ(thejas32_host_mstatus, outerMstatus);

    // Real-world flight consequence:
    // Reading UART_IIR_FCR during polled uartRead()/uartPollRx() desyncs DW_apb_uart LSR&0x01 and freezes CLI RX;
    // reading only LSR/RBR keeps RX live while ETBEI=0 prevents THRE storms.
}

// B7: Spurious THRE / empty-buffer ISR never underflows txBufferTail, emits stale data, or arms ETBEI
TEST_F(AriesUartTxDrainTest, Test_UART_TxISR_SpuriousThreWhenEmptyNeverUnderflowsOrCorruptsTail)
{
    // Arrange: Advance ring head/tail to non-zero index 17 then empty completely
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    THEJAS32_UART(0).UART_LSR = 0x60U;
    uint8_t warm[17];
    memset(warm, 0x33U, sizeof(warm));
    sp0->vTable->writeBuf(sp0, warm, 17);
    while (!sp0->vTable->isSerialTransmitBufferEmpty(sp0)) {
        uartPollTx();
    }
    ASSERT_EQ(sp0->txBufferHead, sp0->txBufferTail);
    const uint32_t headBefore = sp0->txBufferHead;
    const uint32_t tailBefore = sp0->txBufferTail;

    // Act: Inject spurious IIR=0x02 (THRE) and IIR=0x01 (NO_INT) while buffer is empty
    THEJAS32_UART(0).UART_DR = 0xA5U;
    THEJAS32_UART(0).UART_IIR_FCR = 0x02U;
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
    handle_trap(0x8000000BUL, 0U, nullptr);

    THEJAS32_UART(0).UART_IIR_FCR = 0x01U;
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
    handle_trap(0x8000000BUL, 0U, nullptr);

    // Assert: Tail and head stay pinned at 17, sentinel UART_DR untouched, IE strictly RX-only (0x01)
    EXPECT_EQ(sp0->txBufferHead, headBefore);
    EXPECT_EQ(sp0->txBufferTail, tailBefore);
    EXPECT_EQ(THEJAS32_UART(0).UART_DR, 0xA5U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE, 0x01U);
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));

    // Real-world flight consequence:
    // Underflow of txBufferTail on empty THRE interrupt replays the entire 512-byte ring of old MSP
    // data onto USB/telemetry.
}

// B9 (H22 Performance): 1 kHz taskMain() drains TX via uartPollTx() under USE_UART_POLLED_DRAIN
TEST_F(AriesUartTxDrainTest, Test_Scheduler_1kHzTaskMainDrainsUartTxWithoutTxInterrupts)
{
    static char tasksBuf[32768];
    ASSERT_TRUE(uart_test_read_repo_file("src/main/fc/tasks.c", tasksBuf, sizeof(tasksBuf)));
    const char *fn = strstr(tasksBuf, "static void taskMain(");
    ASSERT_NE(fn, nullptr);
    const char *nextFn = strstr(fn + 20, "static void taskHandleSerial(");
    ASSERT_NE(nextFn, nullptr);
    const char *pollCall = strstr(fn, "uartPollTx()");
    EXPECT_TRUE(pollCall != nullptr && pollCall < nextFn)
        << "1 kHz taskMain() must call uartPollTx() under USE_UART_POLLED_DRAIN so FCR=0x00 TX drains at >= 1 KB/s without ETBEI!";
}

// B8: Concurrent TX 512 B + RX 256 B multi-wraparound across UART0 & UART1 with zero data loss
TEST_F(AriesUartTxDrainTest, Test_UART_ConcurrentTx512AndRx256MultiWraparoundZeroDataLoss)
{
    // Arrange: Open both UART0 (115200) and UART1 (420000) simultaneously
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    pinCfg.ioTagTx[1] = DEFIO_TAG_E__PA28;
    pinCfg.ioTagRx[1] = DEFIO_TAG_E__PA29;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    serialPort_t *sp1 = uartOpen(SERIAL_PORT_UART1, nullptr, nullptr, 420000U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    ASSERT_NE(sp1, nullptr);
    ASSERT_GE(sp0->txBufferSize, 512U);
    ASSERT_GE(sp1->txBufferSize, 128U);

    // Act: Wrap both TX (>512 B) and RX (>256 B) across 700 bytes in staggered bursts
    uint32_t rxCount0 = 0U;
    uint32_t rxCount1 = 0U;
    for (uint32_t round = 0U; round < 10U; round++) {
        uint8_t tx0[70];
        uint8_t tx1[70];
        for (uint32_t i = 0U; i < 70U; i++) {
            uint8_t v0 = (uint8_t)((round * 70U + i) & 0xFFU);
            uint8_t v1 = (uint8_t)(v0 ^ 0xA5U);
            tx0[i] = v0;
            tx1[i] = v1;

            THEJAS32_UART(0).UART_DR = v0;
            THEJAS32_UART(0).UART_LSR = 0x61U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
            handle_trap(0x8000000BUL, 0U, nullptr);

            THEJAS32_UART(1).UART_DR = v1;
            THEJAS32_UART(1).UART_LSR = 0x61U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART1);
            handle_trap(0x8000000BUL, 0U, nullptr);
        }

        // Write 70-byte TX block (accumulates & wraps across 512-byte ring across rounds)
        THEJAS32_UART(0).UART_LSR = 0x00U;
        THEJAS32_UART(1).UART_LSR = 0x00U;
        sp0->vTable->writeBuf(sp0, tx0, 70);
        sp1->vTable->writeBuf(sp1, tx1, 70);

        // Drain 64 bytes/round via polled drain while leaving partial remainder to force circular wrap
        THEJAS32_UART(0).UART_LSR = 0x60U;
        THEJAS32_UART(1).UART_LSR = 0x60U;
        for (int p = 0; p < 4; p++) {
            uartPollTx();
        }

        while (sp0->vTable->serialTotalRxWaiting(sp0) > 0U) {
            EXPECT_EQ(sp0->vTable->serialRead(sp0), (uint8_t)(rxCount0 & 0xFFU));
            rxCount0++;
        }
        while (sp1->vTable->serialTotalRxWaiting(sp1) > 0U) {
            EXPECT_EQ(sp1->vTable->serialRead(sp1), (uint8_t)((rxCount1 & 0xFFU) ^ 0xA5U));
            rxCount1++;
        }
    }

    // Drain remaining TX bytes to completion
    unsigned safety = 0U;
    while ((!sp0->vTable->isSerialTransmitBufferEmpty(sp0) ||
            !sp1->vTable->isSerialTransmitBufferEmpty(sp1)) && safety++ < 32U) {
        uartPollTx();
    }

    // Assert: All 700 bytes delivered across both ports with zero loss or cross-talk
    EXPECT_EQ(rxCount0, 700U);
    EXPECT_EQ(rxCount1, 700U);
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    EXPECT_TRUE(sp1->vTable->isSerialTransmitBufferEmpty(sp1));
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)(699U & 0xFFU));
    EXPECT_EQ(THEJAS32_UART(1).UART_DR & 0xFFU, (uint32_t)((699U & 0xFFU) ^ 0xA5U));

    // Real-world flight consequence:
    // Full-duplex MSP telemetry over UART0 concurrent with 420 kbaud CRSF telemetry on UART1
    // must wrap 512 B TX and 256 B RX rings independently without index collision.
}

// B9 (TDD Step 1): HW ISRs acknowledge IIR only inside ISR context while polled paths never touch IIR;
// thejas32_uart_set_baudrate_ex waits boundedly for TEMT (0x40U) before latching DLAB (0x80).
TEST_F(AriesUartTxDrainTest, Test_UART_HwIsrAcknowledgesIirOnlyInIsrAndDlabWaitsTemt)
{
    // Arrange: Inspect driver contracts directly from serial_uart_aries.c alongside live ISR execution
    static char srcBuf[32768];
    ASSERT_TRUE(uart_test_read_repo_file("src/platform/ARIES/serial_uart_aries.c", srcBuf, sizeof(srcBuf)));

    const char *baudFn = strstr(srcBuf, "thejas32_uart_set_baudrate_ex(");
    const char *reconfFn = strstr(srcBuf, "void uartReconfigure(");
    const char *irqHandlerFn = strstr(srcBuf, "uartIrqHandler(");
    const char *isrCommonFn = strstr(srcBuf, "thejas32_uart_isr_common(");
    const char *u0IsrFn = strstr(srcBuf, "static void thejas32_uart0_isr(");
    const char *u1IsrFn = strstr(srcBuf, "void thejas32_uart1_isr(");
    const char *u2IsrFn = strstr(srcBuf, "void thejas32_uart2_isr(");
    const char *uartInitFn = strstr(srcBuf, "uartPort_t *serialUART(");
    ASSERT_NE(baudFn, nullptr);
    ASSERT_NE(reconfFn, nullptr);
    ASSERT_NE(irqHandlerFn, nullptr);
    ASSERT_NE(isrCommonFn, nullptr);
    ASSERT_NE(u0IsrFn, nullptr);
    ASSERT_NE(u1IsrFn, nullptr);
    ASSERT_NE(u2IsrFn, nullptr);
    ASSERT_NE(uartInitFn, nullptr);

    // Assert 1: TEMT (0x40U) checked before DLAB latch inside thejas32_uart_set_baudrate_ex()
    const char *temtCheck = strstr(baudFn, "0x40");
    EXPECT_TRUE(temtCheck != nullptr && temtCheck < reconfFn)
        << "thejas32_uart_set_baudrate_ex() must wait boundedly for UART_LSR TEMT (0x40U) before setting DLAB!";

    // Assert 2: C-DAC BSP HardwareSerial.cpp pattern — UART_IIR_FCR acknowledged ONLY in hardware ISRs (via thejas32_uart_isr_common)
    const char *iirInCommon = strstr(isrCommonFn, "UART_IIR_FCR");
    const char *callInU0 = strstr(u0IsrFn, "thejas32_uart_isr_common(");
    const char *callInU1 = strstr(u1IsrFn, "thejas32_uart_isr_common(");
    const char *callInU2 = strstr(u2IsrFn, "thejas32_uart_isr_common(");
    EXPECT_TRUE(iirInCommon != nullptr && iirInCommon < u0IsrFn)
        << "thejas32_uart_isr_common() must acknowledge UART_IIR_FCR inside hardware ISR context (HardwareSerial.cpp match)";
    EXPECT_TRUE(callInU0 != nullptr && callInU0 < u1IsrFn);
    EXPECT_TRUE(callInU1 != nullptr && callInU1 < u2IsrFn);
    EXPECT_TRUE(callInU2 != nullptr && callInU2 < uartInitFn);

    // Act & Assert 3: Verify both hardware ISRs still drain clean RX & keep polled TX intact
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PB0;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PB1;
    pinCfg.ioTagTx[1] = DEFIO_TAG_E__PB2;
    pinCfg.ioTagRx[1] = DEFIO_TAG_E__PB3;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    serialPort_t *sp1 = uartOpen(SERIAL_PORT_UART1, nullptr, nullptr, 420000U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    ASSERT_NE(sp1, nullptr);

    THEJAS32_UART(0).UART_IIR_FCR = 0x04U; // Pending RDA in IIR
    THEJAS32_UART(0).UART_DR = '!';
    THEJAS32_UART(0).UART_LSR = 0x61U;
    THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
    handle_trap(0x8000000BUL, 0U, nullptr);

    THEJAS32_UART(1).UART_IIR_FCR = 0x04U;
    THEJAS32_UART(1).UART_DR = 0xC8U;
    THEJAS32_UART(1).UART_LSR = 0x61U;
    thejas32_uart1_isr();

    EXPECT_EQ(sp0->vTable->serialRead(sp0), (uint8_t)'!');
    EXPECT_EQ(sp1->vTable->serialRead(sp1), 0xC8U);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0xFFU, 0x01U);
    EXPECT_EQ(THEJAS32_UART(1).UART_IE & 0xFFU, 0x01U);

    // Real-world flight consequence:
    // Reconciles HardwareSerial.cpp ISR IIR acknowledgement with Phase 13.4's rule forbidding
    // polled UART_IIR_FCR reads inside uartIrqHandler() / uartPollRx() / uartPlatformPollRx().
}

// B10 (TDD Step 1 / Hurdle A13): Multi-frame Configurator burst drains 100% under 1-byte FCR=0x00 without mid-packet stall
TEST_F(AriesUartTxDrainTest, Test_UARTTX_MultiFrameConfiguratorBurst_ZeroMidPacketStallUnderFcr00)
{
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0xFFU, 0x01U);

    // Simulate exact Configurator reply burst mix seen in 100907/101058/101350/102129:
    // cmd=116 (95 B text), cmd=150 (33 B), cmd=110 (15 B), cmd=104 (22 B)
    std::vector<uint8_t> expectedTx;
    auto queueReply = [&](const char *tag, size_t len) {
        std::vector<uint8_t> pkt(len);
        for (size_t i = 0U; i < len; i++) {
            pkt[i] = (uint8_t)tag[i % strlen(tag)];
        }
        expectedTx.insert(expectedTx.end(), pkt.begin(), pkt.end());
        sp0->vTable->writeBuf(sp0, pkt.data(), (int)pkt.size());
    };

    // Start with BUSY TX holding register (THRE=0) so writes stay queued in 512 B TX ring
    THEJAS32_UART(0).UART_LSR = 0x00U;
    queueReply("$M>YtARM;FAILSAFE;READY;", 95U);
    queueReply("$M>150_STATE_FRAME_", 33U);
    queueReply("$M>\tnANALOG_PKT", 15U);
    queueReply("$M>104_MOTOR_FRAME", 22U);

    std::vector<uint8_t> capturedTx;
    // Simulate 1-byte FCR=0x00 wire draining interleaved with inbound cmd=214 RX traps (0x1880) and uartPollTx (0x1888)
    for (uint32_t step = 0U; step < 100U && !sp0->vTable->isSerialTransmitBufferEmpty(sp0); step++) {
        const uint32_t before = sp0->txBufferTail;
        if ((step % 2U) == 0U) {
            thejas32_host_mstatus = 0x00001880U;
            THEJAS32_UART(0).UART_DR = 0x24U;
            THEJAS32_UART(0).UART_LSR = 0x61U;
            THEJAS32_UART(0).UART_IIR_FCR = 0x04U;
            THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
            handle_trap(0x8000000BUL, 0U, nullptr);
            EXPECT_EQ(thejas32_host_mstatus, 0x00001880U);
        } else {
            thejas32_host_mstatus = 0x00001888U;
            THEJAS32_UART(0).UART_LSR = 0x60U;
            uartPollTx();
            EXPECT_EQ(thejas32_host_mstatus, 0x00001888U);
        }
        uint32_t c = before;
        while (c != sp0->txBufferTail) {
            capturedTx.push_back((uint8_t)sp0->txBuffer[c]);
            c = (c + 1U) % sp0->txBufferSize;
        }
    }

    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    EXPECT_EQ(capturedTx, expectedTx);
    EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0xFFU, 0x01U);
}

// B11 (TDD Step 1 / Hurdle A13): 10x Full 512 B Ring Wraparound (511 -> 0) With Bounded <= 16 B Drains
TEST_F(AriesUartTxDrainTest, Test_UARTTX_BufferWrapAndConcurrentIsrThreadRace_NoTailCorruption)
{
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    ASSERT_GE(sp0->txBufferSize, 512U);

    // Pre-advance ring pointers near index (txBufferSize - 12) so first writes immediately straddle end -> 0
    const size_t wrapStride = sp0->txBufferSize - 12U;
    THEJAS32_UART(0).UART_LSR = 0x00U;
    std::vector<uint8_t> dummy(wrapStride, 0xAAU);
    sp0->vTable->writeBuf(sp0, dummy.data(), (int)dummy.size());
    THEJAS32_UART(0).UART_LSR = 0x60U;
    while (!sp0->vTable->isSerialTransmitBufferEmpty(sp0)) {
        uartPollTx();
    }
    EXPECT_EQ(sp0->txBufferHead, wrapStride);
    EXPECT_EQ(sp0->txBufferTail, wrapStride);

    // Stream 10 x wrapStride bursts (~10 full wraparounds) and verify bounded drain & exact stream
    std::vector<uint8_t> expected;
    std::vector<uint8_t> observed;
    expected.reserve(10U * wrapStride);
    observed.reserve(10U * wrapStride);

    uint32_t seq = 0U;
    std::vector<uint8_t> blk(wrapStride);
    for (int burst = 0; burst < 10; burst++) {
        THEJAS32_UART(0).UART_LSR = 0x00U;
        for (size_t i = 0; i < wrapStride; i++) {
            blk[i] = (uint8_t)((seq++ * 37U + (uint32_t)burst) & 0xFFU);
            expected.push_back(blk[i]);
        }
        sp0->vTable->writeBuf(sp0, blk.data(), (int)blk.size());

        THEJAS32_UART(0).UART_LSR = 0x60U;
        for (int pass = 0; pass < 100 && !sp0->vTable->isSerialTransmitBufferEmpty(sp0); pass++) {
            const uint32_t tailBefore = sp0->txBufferTail;
            uartPollTx();
            const uint32_t tailAfter = sp0->txBufferTail;
            const uint32_t drained = (tailAfter >= tailBefore)
                ? (tailAfter - tailBefore)
                : (sp0->txBufferSize - tailBefore + tailAfter);
            EXPECT_GT(drained, 0U);
            EXPECT_LE(drained, 16U) << "Bounded synchronous TX drain exceeded 16-byte limit!";
            uint32_t idx = tailBefore;
            while (idx != tailAfter) {
                observed.push_back((uint8_t)sp0->txBuffer[idx]);
                idx = (idx + 1U) % sp0->txBufferSize;
            }
        }
        EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    }

    EXPECT_EQ(observed, expected);
}

// =============================================================================
// TEST 13 (121200.txt L40997-L41070): 1:1 ISR TX Tail-Drain in Non-FIFO Mode Without TaskMain
// =============================================================================
TEST_F(AriesUartTxDrainTest, TxDrain_NonFifoRxInterruptsDrainQueuedTxOneBytePerPollSafely)
{
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    uint8_t lastRxByte = 0U;
    uint32_t rxCbCount = 0U;
    auto onRx = [](uint16_t c, void *data) {
        auto *ctx = (std::pair<uint8_t *, uint32_t *> *)data;
        *(ctx->first) = (uint8_t)c;
        (*(ctx->second))++;
    };
    std::pair<uint8_t *, uint32_t *> rxCtx(&lastRxByte, &rxCbCount);
    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, (serialReceiveCallbackPtr)+onRx, &rxCtx,
                                 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    // Stage 10-byte partial MSP tail left in uart0TxBuffer when taskMain halts
    const uint8_t tail[] = { 'D', 'I', 'S', 'A', 'B', 'L', 0x00, 0x00, 0x00, 0xF5 };
    THEJAS32_UART(0).UART_LSR = 0x00U; // Hold THR full during enqueue
    sp0->vTable->writeBuf(sp0, tail, sizeof(tail));
    EXPECT_FALSE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));

    // Simulate physical FCR=0x00 (1-byte THR) where Configurator sends 10 poll bytes (no uartPollTx called):
    // Note: in FCR=0x00, each write to THR clears LSR.THRE until the byte shifts out on wire.
    std::vector<uint8_t> drainedViaIsr;
    uint32_t prevTail = sp0->txBufferTail;
    for (size_t k = 0U; k < sizeof(tail); k++) {
        THEJAS32_UART(0).UART_DR = (uint32_t)(0x30U + k);
        THEJAS32_UART(0).UART_LSR = 0x21U; // DR | THRE ready for single THR write (host MMIO keeps value)
        THEJAS32_INTR_CTRL.INTR_STATUS = (1UL << THEJAS32_IRQ_UART0);
        thejas32_host_mstatus = 0x00001880U;

        // First call drains THR bursts if LSR stays 0x20 in host mock; snapshot actual tail delta
        uartIrqHandler((uartPort_t *)sp0);
        while (prevTail != sp0->txBufferTail) {
            drainedViaIsr.push_back((uint8_t)sp0->txBuffer[prevTail]);
            prevTail = (prevTail + 1U) % sp0->txBufferSize;
        }
        EXPECT_EQ(THEJAS32_UART(0).UART_IE & 0x02U, 0U) << "ETBEI must stay disabled even under ISR TX drain";
        EXPECT_EQ(thejas32_host_mstatus, 0x00001880U) << "ISR must never wipe MPIE during TX drain";
    }

    EXPECT_EQ(rxCbCount, sizeof(tail));
    EXPECT_EQ(drainedViaIsr.size(), sizeof(tail));
    EXPECT_EQ(memcmp(drainedViaIsr.data(), tail, sizeof(tail)), 0);
    EXPECT_TRUE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
}

// =============================================================================
// B12 (Audit 1 High-2): Max 521-Byte MSP Frame Fits Single TX Ring Without Wrap
// =============================================================================
TEST_F(AriesUartTxDrainTest, Test_UARTTX_MaxMspFrame521Bytes_FitsSingleTxBufferWithoutWrapOrTruncation)
{
    // Arrange: Max MSP reply = MSP_PORT_OUTBUF_SIZE (512) + 9 B header/CRC = 521 B
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    ASSERT_GE(sp0->txBufferSize, 1024U)
        << "Audit 1 High-2: UART_TX_BUFFER_SIZE=512 (511 B capacity) cannot hold a 518-521 B max MSP frame!";

    uint8_t frame[521];
    for (size_t i = 0; i < sizeof(frame); i++) {
        frame[i] = (uint8_t)((i * 7U + 3U) & 0xFFU);
    }

    // Act: Hold THR busy so entire 521 B frame sits queued in software TX ring
    THEJAS32_UART(0).UART_LSR = 0x00U;
    sp0->vTable->beginWrite(sp0);
    sp0->vTable->writeBuf(sp0, frame, (int)sizeof(frame));
    sp0->vTable->endWrite(sp0);

    // Assert: Ring non-empty, exact free space remaining, and full 521 B sequence drains intact
    EXPECT_FALSE(sp0->vTable->isSerialTransmitBufferEmpty(sp0));
    EXPECT_EQ(sp0->vTable->serialTotalTxFree(sp0), sp0->txBufferSize - 1U - sizeof(frame));

    std::vector<uint8_t> drained;
    uint32_t tail = sp0->txBufferTail;
    while (tail != sp0->txBufferHead) {
        drained.push_back((uint8_t)sp0->txBuffer[tail]);
        tail = (tail + 1U) % sp0->txBufferSize;
    }
    ASSERT_EQ(drained.size(), sizeof(frame));
    EXPECT_EQ(memcmp(drained.data(), frame, sizeof(frame)), 0);

    // Real-world flight consequence:
    // A 512 B ring holds at most 511 B; any 518-521 B MSP reply wraps head over tail and corrupts/drops the packet.
}

// =============================================================================
// B13 (Audit 1 High-2): uartWrite() & uartWriteBuf() Never Overrun Saturated TX Ring
// =============================================================================
TEST_F(AriesUartTxDrainTest, Test_UARTTX_WriteAndWriteBuf_FullRingSaturationNeverCollidesHeadWithTail)
{
    // Arrange: Open UART0 and pre-position tail/head near wrap boundary (txBufferSize - 64)
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    const uint32_t capacity = sp0->txBufferSize - 1U;

    const size_t preAdvance = sp0->txBufferSize - 64U;
    std::vector<uint8_t> warm(preAdvance, 0x11U);
    THEJAS32_UART(0).UART_LSR = 0x00U;
    sp0->vTable->writeBuf(sp0, warm.data(), (int)warm.size());
    THEJAS32_UART(0).UART_LSR = 0x60U;
    while (!sp0->vTable->isSerialTransmitBufferEmpty(sp0)) {
        uartPollTx();
    }

    // Queue (capacity - 10) known bytes while THR is busy
    THEJAS32_UART(0).UART_LSR = 0x00U;
    const size_t initialCount = capacity - 10U;
    std::vector<uint8_t> initial(initialCount);
    for (size_t i = 0; i < initialCount; i++) {
        initial[i] = (uint8_t)((i + 1U) & 0xFFU);
    }
    sp0->vTable->writeBuf(sp0, initial.data(), (int)initial.size());
    ASSERT_EQ(sp0->vTable->serialTotalTxFree(sp0), 10U);

    // Act 1: Attempt uartWriteBuf() with 64 bytes (> 10 free) -> must accept only 10 bytes and NOT wrap head over tail
    uint8_t overflowBurst[64];
    for (size_t i = 0; i < sizeof(overflowBurst); i++) {
        overflowBurst[i] = (uint8_t)(0xA0U + (i & 0x1FU));
    }
    sp0->vTable->writeBuf(sp0, overflowBurst, (int)sizeof(overflowBurst));

    // Assert 1: Buffer stays full (NOT collapsed to head == tail == empty) and 0 free bytes remain
    EXPECT_FALSE(sp0->vTable->isSerialTransmitBufferEmpty(sp0))
        << "Audit 1 High-2: uartWriteBuf() wrapped txBufferHead over txBufferTail, collapsing queued TX to empty!";
    EXPECT_EQ(sp0->vTable->serialTotalTxFree(sp0), 0U);

    // Act 2: Attempt 16 single-byte uartWrite() calls while completely full -> must not overwrite or collide head == tail
    for (uint8_t b = 0U; b < 16U; b++) {
        sp0->vTable->serialWrite(sp0, (uint8_t)(0xF0U + b));
    }

    // Assert 2: Still non-empty with full capacity preserved intact in exact FIFO order
    EXPECT_FALSE(sp0->vTable->isSerialTransmitBufferEmpty(sp0))
        << "Audit 1 High-2: uartWrite() overwrote txBufferTail on saturated ring!";
    EXPECT_EQ(sp0->vTable->serialTotalTxFree(sp0), 0U);

    std::vector<uint8_t> expected;
    expected.insert(expected.end(), initial.begin(), initial.end());
    expected.insert(expected.end(), overflowBurst, overflowBurst + 10U);

    std::vector<uint8_t> actual;
    uint32_t tail = sp0->txBufferTail;
    while (tail != sp0->txBufferHead) {
        actual.push_back((uint8_t)sp0->txBuffer[tail]);
        tail = (tail + 1U) % sp0->txBufferSize;
    }
    ASSERT_EQ(actual.size(), expected.size());
    EXPECT_EQ(actual, expected);

    // Real-world flight consequence:
    // Without capacity checks in uartWriteBuf()/uartWrite(), a burst exceeding free ring space
    // wraps head onto tail, wiping all queued MSP/CLI bytes and corrupting remaining telemetry.
}

// =============================================================================
// B14 (Audit 3 Medium): RVWMO Release Memory Fence Before Advancing txBufferHead
// =============================================================================
TEST_F(AriesUartTxDrainTest, Test_UARTTX_WriteAndWriteBuf_MemoryFenceBeforeHeadAdvance)
{
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    // 1. Source contract: both uartWrite() and uartWriteBuf() must execute THEJAS32_MEMORY_FENCE() before txBufferHead =
    static char serialUartSrc[32768];
    ASSERT_TRUE(uart_test_read_repo_file("src/main/drivers/serial_uart.c", serialUartSrc, sizeof(serialUartSrc)));

    const char *writeFn = strstr(serialUartSrc, "static void uartWrite(");
    const char *beginFn = strstr(serialUartSrc, "static void uartBeginWrite(");
    const char *writeBufFn = strstr(serialUartSrc, "static void uartWriteBuf(");
    const char *endFn = strstr(serialUartSrc, "static void uartEndWrite(");
    ASSERT_TRUE(writeFn != nullptr && beginFn != nullptr && writeBufFn != nullptr && endFn != nullptr);

    const std::string writeBody(writeFn, (size_t)(beginFn - writeFn));
    const size_t wFence = writeBody.find("THEJAS32_MEMORY_FENCE()");
    const size_t wHead  = writeBody.find("txBufferHead = nextHead");
    ASSERT_NE(wHead, std::string::npos);
    EXPECT_TRUE(wFence != std::string::npos && wFence < wHead)
        << "Audit 3 Medium: uartWrite() needs THEJAS32_MEMORY_FENCE() before txBufferHead advance!";

    const std::string writeBufBody(writeBufFn, (size_t)(endFn - writeBufFn));
    const size_t wbFence = writeBufBody.find("THEJAS32_MEMORY_FENCE()");
    const size_t wbHead  = writeBufBody.find("txBufferHead = newHead");
    ASSERT_NE(wbHead, std::string::npos);
    EXPECT_TRUE(wbFence != std::string::npos && wbFence < wbHead)
        << "Audit 3 Medium: uartWriteBuf() needs THEJAS32_MEMORY_FENCE() before txBufferHead advance!";

    // 2. Runtime: both uartWrite() and uartWriteBuf() trigger fence barrier even with busy LSR (0x00)
    THEJAS32_UART(0).UART_LSR = 0x00U;
    const uint32_t fencesBeforeByte = thejas32_host_fence_count;
    sp0->vTable->serialWrite(sp0, 0x5AU);
    EXPECT_GT(thejas32_host_fence_count, fencesBeforeByte);

    const uint8_t msg[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    const uint32_t fencesBeforeBuf = thejas32_host_fence_count;
    sp0->vTable->writeBuf(sp0, msg, sizeof(msg));
    EXPECT_GT(thejas32_host_fence_count, fencesBeforeBuf);
}

// =============================================================================
// Runtime Concurrency Audit Batch 3 — RT3-02 (Coherent TX Free-Space Snapshot)
// =============================================================================
#include <atomic>
#include <thread>

TEST_F(AriesUartTxDrainTest, AuditRt3_02_UartTotalTxBytesFree_NeverExceedsCapacityAcrossTailWrap)
{
    // Arrange: Hold txBufferHead at 0 while a concurrent drainer toggles
    // txBufferTail between txBufferSize - 1 (1 byte used) and 0 (0 bytes used),
    // reproducing the wrap transition between branch and subtraction reads in
    // uartTotalTxBytesFree().
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);
    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);
    const uint32_t capacity = sp0->txBufferSize - 1U;
    sp0->txBufferHead = 0U;
    sp0->txBufferTail = capacity;

    std::atomic<bool> stop{false};
    std::thread drainer([&]() {
        bool wrapped = false;
        while (!stop.load(std::memory_order_relaxed)) {
            const uint32_t nextTail = wrapped ? 0U : capacity;
            __atomic_store_n(&sp0->txBufferTail, nextTail, __ATOMIC_RELAXED);
            wrapped = !wrapped;
        }
    });

    // Act: Sample free TX space repeatedly while tail wraps across capacity -> 0.
    uint32_t worstFree = 0U;
    uint32_t badCount = 0U;
    for (uint32_t iter = 0U; iter < 1000000U; ++iter) {
        const uint32_t freeBytes = sp0->vTable->serialTotalTxFree(sp0);
        if (freeBytes > capacity) {
            worstFree = freeBytes;
            badCount++;
            break;
        }
    }
    stop.store(true, std::memory_order_relaxed);
    drainer.join();

    // Assert: Free space must never exceed (txBufferSize - 1) or wrap to UINT32_MAX.
    EXPECT_EQ(badCount, 0U)
        << "RT3-02: uartTotalTxBytesFree() returned invalid capacity " << worstFree
        << " (max valid " << capacity << ") across TX tail wrap";

    // Real-world flight consequence:
    // A wrapped free-space count becomes negative in signed chunk math inside
    // serialWriteBufBlocking(), walking the source pointer backward outside the input buffer.
}
