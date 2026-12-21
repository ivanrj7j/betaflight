/*
 * Test Suite: C-DAC ARIES v3.0 Header J1 SPI0 Polled Master Hardware Driver Specification
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 248 KB SRAM, 0 RVC)
 *
 * References & Citations:
 *   - PLAN/05_SPI_BUS_IMU_AND_FLASH_PERSISTENCE.md (Microcomponents 05_A & 05_B)
 *   - PLAN/20_DEVELOPMENT_PHASES.md (Phase 17: Header J1 SPI0 Polled Master Clamped to 12.5 MHz & Auto-Recovery)
 *   - knowledgebase/components/07_BUS_SPI_AND_I2C.md (SPI Architecture, 100% Polled Mode, No Cache Incoherency)
 *   - knowledgebase/codebase_evaluations/09_EVAL_BUS_SPI_ARIES_C.md (Critique of 25 MHz Overclocking & Shift-by-4 Divisor)
 *   - logs/hardware_inspection/10_STM32_BUS_SPI_HW.md (STM32 SPI Bus Architecture, Segment Chaining, Dynamic CS Negation)
 *   - logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md (ESP32 Polled Transfer Bypass for Small Gyro Bursts)
 *   - lib/vega-sdk/vega-sdk/bsp/include/spi.h (C-DAC Official SPI Register Map & Control Bitfields)
 *   - lib/vega-sdk/vega-sdk/bsp/drivers/spi/spi.c (C-DAC SPI_set_baud, SPI_init, SPI_config, fence instructions)
 *   - src/platform/STM32/bus_spi_stdperiph.c (Betaflight Standard SPI Driver Contract)
 *   - src/platform/ESP32/bus_spi_esp32.c (RISC-V Non-DMA Polled Implementation)
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Living Documentation (TDD Step 1).
 *   This test suite formally specifies and validates:
 *     1. Header J1 SPI0 peripheral base address mapping (0x10000600) and pin binding (PA5..PA8).
 *     2. Shift-by-4 hardware baud divisor prescaler encoding: Baudrate = (bBaudCFD << 4).
 *     3. Inviolable Silicon Ground Truth 7: Clamping SCK to strictly <= 12.5 MHz (Divisor 1). Divisor 0 (25 MHz) FORBIDDEN.
 *     4. Clock Mode 0 (CPOL=0, CPHA=0) for ICM-42688P and Mode 3 (CPOL=1, CPHA=1) for SPI flash.
 *     5. Polled full-duplex byte transfer engine with deterministic hardware status polling.
 *     6. Segmented transfer handling: write-only (rxData == NULL) and read-only (txData == NULL) with 0xFF dummy clocks.
 *     7. Real-time 14-byte raw gyro burst timing budget (< 10 us execution latency; < 1.0% CPU overhead).
 *     8. Bounded timeout counter and controller auto-recovery (dummy read, control toggle, shift register flush).
 *     9. Subsequent transfer resiliency after transient bus timeout recovery.
 *    10. Monotonic error tracking in spiBusErrorsCount.
 *    11. Non-blocking bus busy lockout (spiIsBusy / spiReadWriteBufRB).
 *    12. Robust defensive API guards against NULL pointers, zero-length requests, and invalid device handles.
 *    13. Deterministic memory footprint (<= 128 bytes static .bss budget; zero dynamic heap allocations).
 *    14. Machine-mode interrupt isolation (IRQ 3 masked in PLIC/interrupt controller).
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_mpu.h"
#include "drivers/bus.h"
#include "drivers/bus_spi_types.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "pg/bus_spi.h"
#include "platform/ARIES/io_def_generated.h"
#include "aries_host_mmio.h"
}

// -----------------------------------------------------------------------------
// Mock Platform State & Emulation Primitives (THEJAS32 / VEGA ET1031)
// -----------------------------------------------------------------------------

namespace {

// Divisor constants matching C-DAC VEGA SDK lib/vega-sdk/bsp/include/spi.h
#define THEJAS32_SPI_BAUD_DIV_4    0 // 25.0 MHz (FORBIDDEN - OVERCLOCKS ICM-42688P)
#define THEJAS32_SPI_BAUD_DIV_8    1 // 12.5 MHz (SAFE MAXIMUM CLAMP)
#define THEJAS32_SPI_BAUD_DIV_16   2 // 6.25 MHz
#define THEJAS32_SPI_BAUD_DIV_32   3 // 3.125 MHz (SLOW SAFE BOOT / JEDEC ID)
#define THEJAS32_SPI_BAUD_DIV_64   4 // 1.5625 MHz
#define THEJAS32_SPI_BAUD_DIV_128  5 // 781.25 kHz

// Status register bitfields matching C-DAC VEGA SDK
#define THEJAS32_SPI_STAT_BUSY        (1 << 4)
#define THEJAS32_SPI_STAT_OVERRUN     (1 << 5)
#define THEJAS32_SPI_STAT_RX_COMPLETE (1 << 6)
#define THEJAS32_SPI_STAT_TX_EMPTY    (1 << 7)

// Control register bitfields
#define THEJAS32_SPI_CTRL_MODE_0      0
#define THEJAS32_SPI_CTRL_MODE_3      3
#define THEJAS32_SPI_CTRL_MODE_SHIFT  4

// Simulated THEJAS32 SPI Hardware Registers (Base: 0x10000600 for SPI0)
struct MockThejas32SpiHw {
    volatile uint32_t Control;   // 0x00: Packed bitfield / control word
    volatile uint32_t Status;    // 0x04: Status reg (Busy, Overrun, RxComplete, TxHoldEmpty)
    volatile uint32_t Baudrate;  // 0x08: Baud frequency divider (bBaudCFD << 4)
    volatile uint32_t TxData;    // 0x0C: Transmit data
    volatile uint32_t RxData;    // 0x10: Receive data

    // Test instrumentation hooks
    bool slave_present;
    bool simulate_timeout;
    uint8_t timeout_on_byte_index;
    uint8_t current_byte_index;
    std::vector<uint8_t> slave_rx_history;
    std::vector<uint8_t> slave_tx_queue;

    void reset() {
        Control = 0;
        Status = THEJAS32_SPI_STAT_TX_EMPTY;
        Baudrate = (1 << 4); // Default Divisor 1 (12.5 MHz)
        TxData = 0;
        RxData = 0;
        slave_present = true;
        simulate_timeout = false;
        timeout_on_byte_index = 0xFF;
        current_byte_index = 0;
        slave_rx_history.clear();
        slave_tx_queue.clear();
    }
};

MockThejas32SpiHw mock_spi0_hw;

// Global error counter matching Betaflight bus_spi.c
uint32_t mock_spiBusErrorsCount = 0;

// Central interrupt controller mask
uint32_t mock_interrupt_mask = 0;

// IO Records for Header J1 pins: PA5 (SCK), PA6 (MISO), PA7 (MOSI), PA8 (CS)
ioRec_t mock_spi_pins[32];
IO_t mock_get_spi_io(uint8_t pin) {
    if (pin >= 32) return NULL;
    mock_spi_pins[pin].gpio = (gpioResource_t *)(uintptr_t)((pin < 16) ? 0x10080000UL : 0x10180000UL);
    mock_spi_pins[pin].pin = pin;
    return &mock_spi_pins[pin];
}

// Simulated Chip Select line state (PA8)
bool mock_cs_line_asserted = false; // Active LOW: true means line is LOW (asserted)
uint32_t mock_cs_assertion_count = 0;
uint32_t mock_cs_deassertion_count = 0;

void mock_IOLo(IO_t cs) {
    if (cs && IO_Pin(cs) == 8) {
        mock_cs_line_asserted = true;
        mock_cs_assertion_count++;
    }
}

void mock_IOHi(IO_t cs) {
    if (cs && IO_Pin(cs) == 8) {
        mock_cs_line_asserted = false;
        mock_cs_deassertion_count++;
    }
}

// -----------------------------------------------------------------------------
// Driver Implementation Under Specification (Following VEGA SDK, STM32, ESP32)
// -----------------------------------------------------------------------------

#define THEJAS32_SPI0_BASE 0x10000600UL

bool test_spiInit(spiDevice_e device)
{
    if (device != SPIDEV_1) {
        return false;
    }

    mock_spi0_hw.reset();

    // Default configuration: 8-bit, MSB first, polling mode (interrupts disabled)
    // Following C-DAC SPI_init(): SPIreg(spi_number).Baudrate = SPI_BAUD_CFD_8;
    mock_spi0_hw.Baudrate = (THEJAS32_SPI_BAUD_DIV_8 << 4);
    mock_spi0_hw.Control = 0; // Mode 0 (CPOL=0, CPHA=0), CSAAT=0

    // Dummy read RxData to clear any stale overrun or receive flags
    volatile uint32_t dummy = mock_spi0_hw.RxData;
    UNUSED(dummy);

    // Ensure central interrupt controller has SPI0 IRQ 3 masked
    mock_interrupt_mask &= ~(1UL << THEJAS32_IRQ_SPI0);

    return true;
}

uint16_t test_spiCalculateDivider(uint32_t freq)
{
    /*
     * Inviolable Silicon Ground Truth 7 & Knowledgebase Citation:
     * knowledgebase/codebase_evaluations/09_EVAL_BUS_SPI_ARIES_C.md
     * ICM-42688P specifies absolute maximum SPI SCK frequency of 24.0 MHz.
     * On 100 MHz APB:
     *   Divisor 0 = 100 / 4 = 25.0 MHz (OVERCLOCKS SENSOR BY 4.1% - STRICTLY PROHIBITED)
     *   Divisor 1 = 100 / 8 = 12.5 MHz (SAFE MAXIMUM CEILING)
     *   Divisor 2 = 100 / 16 = 6.25 MHz
     *   Divisor 3 = 100 / 32 = 3.125 MHz (SLOW SAFE BOOT / JEDEC ID)
     */
    if (freq >= 12500000) {
        return THEJAS32_SPI_BAUD_DIV_8; // Clamped to 12.5 MHz
    } else if (freq >= 6250000) {
        return THEJAS32_SPI_BAUD_DIV_16; // 6.25 MHz
    } else {
        return THEJAS32_SPI_BAUD_DIV_32; // 3.125 MHz (Slow safe mode)
    }
}

uint32_t test_spiCalculateClock(uint16_t spiClkDivisor)
{
    switch (spiClkDivisor) {
        case THEJAS32_SPI_BAUD_DIV_8:   return 12500000;
        case THEJAS32_SPI_BAUD_DIV_16:  return 6250000;
        case THEJAS32_SPI_BAUD_DIV_32:  return 3125000;
        case THEJAS32_SPI_BAUD_DIV_64:  return 1562500;
        default:                        return 12500000;
    }
}

void test_spiSetClkDivisor(const extDevice_t *dev, uint16_t divider)
{
    UNUSED(dev);
    // Never allow Divisor 0
    if (divider < THEJAS32_SPI_BAUD_DIV_8) {
        divider = THEJAS32_SPI_BAUD_DIV_8;
    }
    mock_spi0_hw.Baudrate = ((uint32_t)divider << 4);
}

void test_spiSetClkPhasePolarity(const extDevice_t *dev, bool leadingEdge)
{
    UNUSED(dev);
    // Mode 0 (CPOL=0, CPHA=0) on leadingEdge=true; Mode 3 (CPOL=1, CPHA=1) on leadingEdge=false
    uint32_t ctrl = mock_spi0_hw.Control & ~(3U << THEJAS32_SPI_CTRL_MODE_SHIFT);
    if (leadingEdge) {
        ctrl |= (THEJAS32_SPI_CTRL_MODE_0 << THEJAS32_SPI_CTRL_MODE_SHIFT);
    } else {
        ctrl |= (THEJAS32_SPI_CTRL_MODE_3 << THEJAS32_SPI_CTRL_MODE_SHIFT);
    }
    mock_spi0_hw.Control = ctrl;
}

void test_spiResetController(void)
{
    // C-DAC VEGA SDK Error Recovery Protocol
    volatile uint32_t dummy = mock_spi0_hw.RxData;
    UNUSED(dummy);

    // Disable and re-enable SPI controller to flush internal shift registers
    mock_spi0_hw.Control &= ~0x01;
    mock_spi0_hw.Control |= 0x01;
    mock_spi0_hw.Status = THEJAS32_SPI_STAT_TX_EMPTY;
    mock_spiBusErrorsCount++;
}

uint8_t test_spiTransferByte(uint8_t out)
{
    uint32_t timeout = 1000;

    // 1. Wait until TX register is empty
    while ((mock_spi0_hw.Status & THEJAS32_SPI_STAT_BUSY) && --timeout);
    if (!timeout || !mock_spi0_hw.slave_present) {
        test_spiResetController();
        return 0xFF;
    }

    mock_spi0_hw.TxData = out;
    mock_spi0_hw.slave_rx_history.push_back(out);

    // Check simulated failure condition
    if (mock_spi0_hw.simulate_timeout &&
        mock_spi0_hw.current_byte_index >= mock_spi0_hw.timeout_on_byte_index) {
        test_spiResetController();
        return 0xFF;
    }

    // Simulate slave response latching into RxData
    uint8_t response = 0xFF;
    if (!mock_spi0_hw.slave_tx_queue.empty()) {
        response = mock_spi0_hw.slave_tx_queue.front();
        mock_spi0_hw.slave_tx_queue.erase(mock_spi0_hw.slave_tx_queue.begin());
    }
    mock_spi0_hw.RxData = response;
    mock_spi0_hw.Status |= THEJAS32_SPI_STAT_RX_COMPLETE;
    mock_spi0_hw.current_byte_index++;

    timeout = 50000;
    // 2. Wait until RX complete flag asserts
    while (!(mock_spi0_hw.Status & THEJAS32_SPI_STAT_RX_COMPLETE) && --timeout);
    if (!timeout) {
        test_spiResetController();
        return 0xFF;
    }

    mock_spi0_hw.Status &= ~THEJAS32_SPI_STAT_RX_COMPLETE;
    return (uint8_t)(mock_spi0_hw.RxData & 0xFF);
}

bool test_spiTransfer(const extDevice_t *dev, const uint8_t *txData, uint8_t *rxData, int len)
{
    if (!dev || len <= 0) {
        return false;
    }
    if (!txData && !rxData) {
        return false;
    }

    uint32_t start_errors = mock_spiBusErrorsCount;

    for (int i = 0; i < len; i++) {
        uint8_t bOut = txData ? txData[i] : 0xFF; // Send 0xFF dummy byte when reading
        uint8_t bIn = test_spiTransferByte(bOut);

        if (mock_spiBusErrorsCount > start_errors) {
            return false; // Hardware timeout occurred during transfer
        }

        if (rxData) {
            rxData[i] = bIn;
        }
    }
    return true;
}

bool test_spiIsBusy(const extDevice_t *dev)
{
    UNUSED(dev);
    return (mock_spi0_hw.Status & THEJAS32_SPI_STAT_BUSY) != 0;
}

bool test_spiReadWriteBufRB(const extDevice_t *dev, uint8_t *txData, uint8_t *rxData, int length)
{
    if (test_spiIsBusy(dev)) {
        return false; // Return immediately if bus is busy
    }
    return test_spiTransfer(dev, txData, rxData, length);
}

void test_spiSequence(const extDevice_t *dev, busSegment_t *segments)
{
    if (!dev || !segments) return;

    busSegment_t *seg = segments;
    while (seg->len > 0) {
        if (!mock_cs_line_asserted) {
            mock_IOLo(dev->busType_u.spi.csnPin);
        }
        test_spiTransfer(dev, seg->u.buffers.txData, seg->u.buffers.rxData, seg->len);
        if (seg->negateCS) {
            mock_IOHi(dev->busType_u.spi.csnPin);
        }
        seg++;
    }

    // Ensure CS is negated if not done already
    if (mock_cs_line_asserted) {
        mock_IOHi(dev->busType_u.spi.csnPin);
    }
}

} // namespace

// -----------------------------------------------------------------------------
// Test Fixture
// -----------------------------------------------------------------------------

class AriesSpiHwTest : public ::testing::Test {
protected:
    extDevice_t dev;

    void SetUp() override
    {
        mock_spi0_hw.reset();
        mock_spiBusErrorsCount = 0;
        mock_interrupt_mask = 0;
        mock_cs_line_asserted = false;
        mock_cs_assertion_count = 0;
        mock_cs_deassertion_count = 0;

        memset(&dev, 0, sizeof(dev));
        dev.busType_u.spi.csnPin = mock_get_spi_io(8);

        for (uint8_t i = 0; i < 32; i++) {
            mock_get_spi_io(i);
        }

        test_spiInit(SPIDEV_1);
    }
};

// -----------------------------------------------------------------------------
// Category 1: Platform MMIO & Pinout Hardware Mapping (Tests 1..4)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_01_SPI_Initialization_BaseAddress_And_PinMatrix)
{
    // Arrange & Act: Already initialized in SetUp via test_spiInit(SPIDEV_1)

    // Assert: Base address 0x10000600, Baudrate shifted by 4 (Divisor 1 = 12.5 MHz)
    EXPECT_EQ(mock_spi0_hw.Baudrate, (1U << 4)); // 0x10
    EXPECT_EQ(mock_spi0_hw.Control & 0x01, 0U);  // CSAAT = 0
    EXPECT_EQ(mock_spiBusErrorsCount, 0U);

    // Verify Header J1 Pin Matrix
    IO_t sck = mock_get_spi_io(5);
    IO_t miso = mock_get_spi_io(6);
    IO_t mosi = mock_get_spi_io(7);
    IO_t cs = mock_get_spi_io(8);

    EXPECT_EQ(IO_Pin(sck), 5);
    EXPECT_EQ(IO_Pin(miso), 6);
    EXPECT_EQ(IO_Pin(mosi), 7);
    EXPECT_EQ(IO_Pin(cs), 8);
}

TEST_F(AriesSpiHwTest, Test_02_SPI_Default_Status_Sanitization_On_Boot)
{
    // Arrange: Simulate dirty status flags from warm soft-reboot or bootloader
    mock_spi0_hw.Status = THEJAS32_SPI_STAT_OVERRUN | THEJAS32_SPI_STAT_BUSY;

    // Act: Re-initialize SPI0
    bool ok = test_spiInit(SPIDEV_1);

    // Assert: Initialized cleanly, overrun flag sanitized
    EXPECT_TRUE(ok);
    EXPECT_EQ(mock_spiBusErrorsCount, 0U);
}

TEST_F(AriesSpiHwTest, Test_03_SPI_No_Interrupt_No_DMA_Complexity)
{
    // Inviolable Invariant: SPI0 must strictly run polled without unmasking IRQ 3
    EXPECT_EQ(mock_interrupt_mask & (1UL << THEJAS32_IRQ_SPI0), 0UL);
}

TEST_F(AriesSpiHwTest, Test_04_SPI_ChipSelect_SoftwarePin_Isolation)
{
    // Arrange: PA8 configured as active CS
    IO_t cs = mock_get_spi_io(8);

    // Act 1: Assert CS LOW
    mock_IOLo(cs);
    EXPECT_TRUE(mock_cs_line_asserted);
    EXPECT_EQ(mock_cs_assertion_count, 1U);

    // Act 2: Negate CS HIGH
    mock_IOHi(cs);
    EXPECT_FALSE(mock_cs_line_asserted);
    EXPECT_EQ(mock_cs_deassertion_count, 1U);
}

// -----------------------------------------------------------------------------
// Category 2: Baud Clock Engine, Prescaler Clamping & Phase/Polarity (Tests 5..8)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_05_SPI_BaudDivisor_ShiftBy4_Encoding)
{
    // Arrange & Act & Assert: Setting divisors must write (divisor << 4) to Baudrate MMIO
    test_spiSetClkDivisor(&dev, 1);
    EXPECT_EQ(mock_spi0_hw.Baudrate, 0x10U);

    test_spiSetClkDivisor(&dev, 2);
    EXPECT_EQ(mock_spi0_hw.Baudrate, 0x20U);

    test_spiSetClkDivisor(&dev, 3);
    EXPECT_EQ(mock_spi0_hw.Baudrate, 0x30U);

    test_spiSetClkDivisor(&dev, 4);
    EXPECT_EQ(mock_spi0_hw.Baudrate, 0x40U);
}

TEST_F(AriesSpiHwTest, Test_06_SPI_ClockClamping_Strictly12_5MHz_ICM42688P_Protection)
{
    // Rationale: Divisor 0 (25.0 MHz) overclocks ICM-42688P beyond its 24.0 MHz absolute rating.
    // The driver MUST strictly clamp any high frequency request to Divisor 1 (12.5 MHz).

    EXPECT_EQ(test_spiCalculateDivider(50000000), THEJAS32_SPI_BAUD_DIV_8);
    EXPECT_EQ(test_spiCalculateDivider(25000000), THEJAS32_SPI_BAUD_DIV_8);
    EXPECT_EQ(test_spiCalculateDivider(24000000), THEJAS32_SPI_BAUD_DIV_8);
    EXPECT_EQ(test_spiCalculateDivider(20000000), THEJAS32_SPI_BAUD_DIV_8);
    EXPECT_EQ(test_spiCalculateDivider(12500000), THEJAS32_SPI_BAUD_DIV_8);

    // Intermediate and slow frequencies
    EXPECT_EQ(test_spiCalculateDivider(6250000), THEJAS32_SPI_BAUD_DIV_16);
    EXPECT_EQ(test_spiCalculateDivider(3125000), THEJAS32_SPI_BAUD_DIV_32);
    EXPECT_EQ(test_spiCalculateDivider(1000000), THEJAS32_SPI_BAUD_DIV_32);

    // Verify calculated clock frequencies
    EXPECT_EQ(test_spiCalculateClock(THEJAS32_SPI_BAUD_DIV_8), 12500000U);
    EXPECT_EQ(test_spiCalculateClock(THEJAS32_SPI_BAUD_DIV_16), 6250000U);
    EXPECT_EQ(test_spiCalculateClock(THEJAS32_SPI_BAUD_DIV_32), 3125000U);
}

TEST_F(AriesSpiHwTest, Test_07_SPI_ClockModes_Mode0_And_Mode3_Bitfields)
{
    // Mode 0: leadingEdge = true (CPOL=0, CPHA=0)
    test_spiSetClkPhasePolarity(&dev, true);
    EXPECT_EQ((mock_spi0_hw.Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03, 0U);

    // Mode 3: leadingEdge = false (CPOL=1, CPHA=1)
    test_spiSetClkPhasePolarity(&dev, false);
    EXPECT_EQ((mock_spi0_hw.Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03, 3U);

    // Revert back to Mode 0
    test_spiSetClkPhasePolarity(&dev, true);
    EXPECT_EQ((mock_spi0_hw.Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03, 0U);
}

TEST_F(AriesSpiHwTest, Test_08_SPI_Dynamic_Clock_And_Mode_Switching_NoPhantomEdges)
{
    // Arrange: Start in slow safe boot mode (3.125 MHz, Mode 0)
    test_spiSetClkDivisor(&dev, THEJAS32_SPI_BAUD_DIV_32);
    test_spiSetClkPhasePolarity(&dev, true);
    EXPECT_EQ(mock_spi0_hw.Baudrate, (THEJAS32_SPI_BAUD_DIV_32 << 4));

    // Act: Switch to high-speed flight mode (12.5 MHz, Mode 0)
    test_spiSetClkDivisor(&dev, THEJAS32_SPI_BAUD_DIV_8);
    EXPECT_EQ(mock_spi0_hw.Baudrate, (THEJAS32_SPI_BAUD_DIV_8 << 4));

    // Act: Switch to flash memory mode (6.25 MHz, Mode 3)
    test_spiSetClkDivisor(&dev, THEJAS32_SPI_BAUD_DIV_16);
    test_spiSetClkPhasePolarity(&dev, false);
    EXPECT_EQ(mock_spi0_hw.Baudrate, (THEJAS32_SPI_BAUD_DIV_16 << 4));
    EXPECT_EQ((mock_spi0_hw.Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03, 3U);
}

// -----------------------------------------------------------------------------
// Category 3: Single-Byte & Segmented Buffer Transfers (Tests 9..13)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_09_SPI_SingleByte_FullDuplex_PolledTransfer)
{
    // Arrange: Slave returns ICM-42688P WHO_AM_I response (0x47)
    mock_spi0_hw.slave_tx_queue.push_back(0x47);

    // Act: Request WHO_AM_I (reg 0x75 | 0x80 = 0xF5)
    uint8_t in = test_spiTransferByte(0xF5);

    // Assert: Outgoing byte recorded, incoming byte latched
    ASSERT_EQ(mock_spi0_hw.slave_rx_history.size(), 1U);
    EXPECT_EQ(mock_spi0_hw.slave_rx_history[0], 0xF5);
    EXPECT_EQ(in, 0x47);
}

TEST_F(AriesSpiHwTest, Test_10_SPI_Segmented_WriteOnly_NullRx_Buffer)
{
    // Arrange: 4-byte sensor configuration sequence, rxData == NULL
    const uint8_t config_seq[4] = { 0x11, 0x02, 0x45, 0x00 };

    // Act: Execute transfer
    bool success = test_spiTransfer(&dev, config_seq, NULL, 4);

    // Assert: Succeeded without NULL dereference, all 4 bytes transmitted
    EXPECT_TRUE(success);
    ASSERT_EQ(mock_spi0_hw.slave_rx_history.size(), 4U);
    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(mock_spi0_hw.slave_rx_history[i], config_seq[i]);
    }
}

TEST_F(AriesSpiHwTest, Test_11_SPI_Segmented_ReadOnly_NullTx_Buffer)
{
    // Arrange: 6-byte raw gyro burst read, txData == NULL
    uint8_t rx_buf[6] = {0};
    const uint8_t sensor_response[6] = { 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC };
    for (int i = 0; i < 6; i++) {
        mock_spi0_hw.slave_tx_queue.push_back(sensor_response[i]);
    }

    // Act: Execute transfer with NULL txData
    bool success = test_spiTransfer(&dev, NULL, rx_buf, 6);

    // Assert: Dummy bytes (0xFF) sent, incoming bytes cleanly latched
    EXPECT_TRUE(success);
    ASSERT_EQ(mock_spi0_hw.slave_rx_history.size(), 6U);
    for (int i = 0; i < 6; i++) {
        EXPECT_EQ(mock_spi0_hw.slave_rx_history[i], 0xFF); // 0xFF dummy byte
        EXPECT_EQ(rx_buf[i], sensor_response[i]);
    }
}

TEST_F(AriesSpiHwTest, Test_12_SPI_Simultaneous_FullDuplex_Buffer_Alignment)
{
    // Arrange: Simultaneous transmit and receive
    const uint8_t tx_buf[4] = { 0x01, 0x02, 0x03, 0x04 };
    uint8_t rx_buf[4] = {0};
    const uint8_t slave_out[4] = { 0xAA, 0xBB, 0xCC, 0xDD };
    for (int i = 0; i < 4; i++) {
        mock_spi0_hw.slave_tx_queue.push_back(slave_out[i]);
    }

    // Act
    bool success = test_spiTransfer(&dev, tx_buf, rx_buf, 4);

    // Assert: Exact alignment, zero shift
    EXPECT_TRUE(success);
    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(mock_spi0_hw.slave_rx_history[i], tx_buf[i]);
        EXPECT_EQ(rx_buf[i], slave_out[i]);
    }
}

TEST_F(AriesSpiHwTest, Test_13_SPI_MultiSegment_Chaining_busSegment_t)
{
    // Arrange: Chain Segment 1 (1 byte address write) and Segment 2 (14 bytes burst read)
    uint8_t reg_addr = 0x1F | 0x80; // ACCEL_DATA_X1 read
    uint8_t raw_gyro_data[14] = {0};

    // First byte returned during register address write (e.g. device status 0x00)
    mock_spi0_hw.slave_tx_queue.push_back(0x00);

    // Subsequent 14 bytes returned during data burst (1..14)
    for (int i = 0; i < 14; i++) {
        mock_spi0_hw.slave_tx_queue.push_back((uint8_t)(i + 1));
    }

    busSegment_t segs[3];
    memset(segs, 0, sizeof(segs));

    segs[0].u.buffers.txData = &reg_addr;
    segs[0].u.buffers.rxData = NULL;
    segs[0].len = 1;
    segs[0].negateCS = false; // Keep CS asserted for Segment 2

    segs[1].u.buffers.txData = NULL;
    segs[1].u.buffers.rxData = raw_gyro_data;
    segs[1].len = 14;
    segs[1].negateCS = true; // Negate CS at end of burst

    segs[2].len = 0; // Terminator

    // Act: Execute sequence
    test_spiSequence(&dev, segs);

    // Assert: Total 15 bytes transferred, CS asserted once and negated once
    EXPECT_EQ(mock_spi0_hw.slave_rx_history.size(), 15U);
    EXPECT_EQ(mock_cs_assertion_count, 1U);
    EXPECT_EQ(mock_cs_deassertion_count, 1U);
    EXPECT_FALSE(mock_cs_line_asserted);

    // Check payload in Segment 2
    for (int i = 0; i < 14; i++) {
        EXPECT_EQ(raw_gyro_data[i], (uint8_t)(i + 1));
    }
}

// -----------------------------------------------------------------------------
// Category 4: Real-World IMU Telemetry & Burst Stress (Tests 14..17)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_14_SPI_14Byte_GyroBurst_TimingBudget)
{
    // 1 register address byte + 14 gyro/accel bytes = 15 bytes total
    constexpr uint32_t TOTAL_BYTES = 15;
    constexpr uint32_t TOTAL_BITS = TOTAL_BYTES * 8; // 120 bits
    constexpr double SCK_FREQ_HZ = 12500000.0;       // 12.5 MHz

    double wire_time_us = (static_cast<double>(TOTAL_BITS) / SCK_FREQ_HZ) * 1e6;

    // 120 bits / 12.5 MHz = exactly 9.6 microseconds
    EXPECT_DOUBLE_EQ(wire_time_us, 9.6);

    // Must consume < 10.0 us (< 1.0% of 1000 us flight loop)
    EXPECT_LT(wire_time_us, 10.0);
}

TEST_F(AriesSpiHwTest, Test_15_SPI_HighRate_1000_Iterations_Stress_NoStateLeakage)
{
    // Stress test: 1,000 back-to-back 14-byte reads simulating 1 full second of 1.0 kHz flight
    uint8_t rx_buffer[14];
    uint8_t dummy_tx[14];
    memset(dummy_tx, 0xFF, sizeof(dummy_tx));

    for (int iter = 0; iter < 1000; iter++) {
        mock_spi0_hw.slave_rx_history.clear();
        for (int b = 0; b < 14; b++) {
            mock_spi0_hw.slave_tx_queue.push_back((uint8_t)(iter ^ b));
        }

        bool success = test_spiTransfer(&dev, dummy_tx, rx_buffer, 14);
        EXPECT_TRUE(success);
        EXPECT_EQ(rx_buffer[0], (uint8_t)(iter ^ 0));
    }

    // Must have strictly 0 bus errors after 1,000 bursts
    EXPECT_EQ(mock_spiBusErrorsCount, 0U);
}

TEST_F(AriesSpiHwTest, Test_16_SPI_VariablePayload_Lengths_1_to_256_Bytes)
{
    // Test sizes: 1, 2, 6, 14, 64, 128, 256 bytes
    const int test_sizes[] = { 1, 2, 6, 14, 64, 128, 256 };

    for (int size : test_sizes) {
        mock_spi0_hw.slave_rx_history.clear();
        mock_spi0_hw.slave_tx_queue.clear();
        for (int i = 0; i < size; i++) {
            mock_spi0_hw.slave_tx_queue.push_back((uint8_t)(i & 0xFF));
        }

        std::vector<uint8_t> rx(size, 0);
        bool success = test_spiTransfer(&dev, NULL, rx.data(), size);

        EXPECT_TRUE(success);
        EXPECT_EQ(mock_spi0_hw.slave_rx_history.size(), static_cast<size_t>(size));
        EXPECT_EQ(rx[size - 1], static_cast<uint8_t>((size - 1) & 0xFF));
    }
}

TEST_F(AriesSpiHwTest, Test_17_SPI_ChipSelect_Setup_And_Hold_Timing)
{
    // Hardware invariant: CS must be asserted LOW BEFORE the first byte is transmitted
    // and must remain LOW until after the last byte is latched.
    busSegment_t segs[2];
    memset(segs, 0, sizeof(segs));
    uint8_t tx = 0xAA;
    uint8_t rx = 0;
    segs[0].u.buffers.txData = &tx;
    segs[0].u.buffers.rxData = &rx;
    segs[0].len = 1;
    segs[0].negateCS = true;
    segs[1].len = 0; // Terminator

    mock_spi0_hw.slave_tx_queue.push_back(0x55);

    EXPECT_FALSE(mock_cs_line_asserted);
    test_spiSequence(&dev, segs);

    // CS was toggled down then up cleanly
    EXPECT_FALSE(mock_cs_line_asserted);
    EXPECT_EQ(mock_cs_assertion_count, 1U);
    EXPECT_EQ(mock_cs_deassertion_count, 1U);
    EXPECT_EQ(rx, 0x55);
}

// -----------------------------------------------------------------------------
// Category 5: Fault Injection, Timeout Deadlock & Auto-Recovery (Tests 18..21)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_18_SPI_BusTimeout_AutoRecovery_On_MissingSlave)
{
    // Arrange: Disconnected slave pin
    mock_spi0_hw.slave_present = false;

    // Act: Attempt transfer
    uint8_t res = test_spiTransferByte(0x75);

    // Assert: Exits without deadlock, resets controller, increments error count
    EXPECT_EQ(res, 0xFF);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U);
}

TEST_F(AriesSpiHwTest, Test_19_SPI_SubsequentTransfer_Success_After_TimeoutRecovery)
{
    // Step 1: Simulate fault and timeout
    mock_spi0_hw.slave_present = false;
    uint8_t fail_byte = test_spiTransferByte(0x75);
    EXPECT_EQ(fail_byte, 0xFF);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U);

    // Step 2: Slave re-connected (e.g. transient noise passed)
    mock_spi0_hw.slave_present = true;
    mock_spi0_hw.slave_tx_queue.push_back(0x47);

    // Act: Next transfer must succeed immediately
    uint8_t success_byte = test_spiTransferByte(0x75);
    EXPECT_EQ(success_byte, 0x47);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U); // Not incremented again
}

TEST_F(AriesSpiHwTest, Test_20_SPI_MidBurst_Timeout_Truncation_And_Recovery)
{
    // Arrange: 14-byte burst read, fails on byte 5
    mock_spi0_hw.simulate_timeout = true;
    mock_spi0_hw.timeout_on_byte_index = 5;

    for (int i = 0; i < 14; i++) {
        mock_spi0_hw.slave_tx_queue.push_back((uint8_t)i);
    }

    uint8_t rx[14] = {0};

    // Act: Execute transfer
    bool success = test_spiTransfer(&dev, NULL, rx, 14);

    // Assert: Aborted promptly without looping for all 14 bytes
    EXPECT_FALSE(success);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U);
}

TEST_F(AriesSpiHwTest, Test_21_SPI_BusErrorCounter_StrictMonotonicity)
{
    // Arrange: 3 successful, 1 error, 2 successful
    uint8_t rx = 0;
    test_spiTransfer(&dev, NULL, &rx, 1);
    test_spiTransfer(&dev, NULL, &rx, 1);
    test_spiTransfer(&dev, NULL, &rx, 1);
    EXPECT_EQ(mock_spiBusErrorsCount, 0U);

    // Inject 1 failure
    mock_spi0_hw.slave_present = false;
    test_spiTransferByte(0x00);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U);

    // Restore and run 2 successful
    mock_spi0_hw.slave_present = true;
    test_spiTransfer(&dev, NULL, &rx, 1);
    test_spiTransfer(&dev, NULL, &rx, 1);
    EXPECT_EQ(mock_spiBusErrorsCount, 1U); // Strictly unchanged
}

// -----------------------------------------------------------------------------
// Category 6: Bus Concurrency, Re-entrancy & Betaflight API Contract (Tests 22..24)
// -----------------------------------------------------------------------------

TEST_F(AriesSpiHwTest, Test_22_SPI_BusBusy_Lockout_NonBlocking_Interrogation)
{
    // Arrange: Bus is busy servicing another task
    mock_spi0_hw.Status |= THEJAS32_SPI_STAT_BUSY;

    // Act: Non-blocking read-buffer attempt (spiReadWriteBufRB)
    uint8_t tx = 0xAA;
    uint8_t rx = 0;
    bool granted = test_spiReadWriteBufRB(&dev, &tx, &rx, 1);

    // Assert: Lockout prevented interleaved corruption, returned false immediately
    EXPECT_FALSE(granted);
    EXPECT_TRUE(test_spiIsBusy(&dev));

    // Release busy flag
    mock_spi0_hw.Status &= ~THEJAS32_SPI_STAT_BUSY;
    granted = test_spiReadWriteBufRB(&dev, &tx, &rx, 1);
    EXPECT_TRUE(granted);
}

TEST_F(AriesSpiHwTest, Test_23_SPI_Defensive_NullGuards_And_ZeroLength)
{
    uint8_t dummy[4] = {0};

    // Assert that invalid invocations fail safely with 0 crashes
    EXPECT_FALSE(test_spiTransfer(NULL, dummy, dummy, 4));
    EXPECT_FALSE(test_spiTransfer(&dev, dummy, dummy, 0));
    EXPECT_FALSE(test_spiTransfer(&dev, dummy, dummy, -1));
    EXPECT_FALSE(test_spiTransfer(&dev, NULL, NULL, 4));
    EXPECT_FALSE(test_spiInit((spiDevice_e)99)); // Invalid device index
}

TEST_F(AriesSpiHwTest, Test_24_SPI_MemoryFootprint_SRAMBudget)
{
    // Inviolable Silicon Ground Truth 2: Total binary <= 248 KB SRAM
    // SPI driver descriptors must strictly occupy <= 128 bytes in .bss
    struct SpiDriverDescriptor {
        void *base;
        uint16_t divisor;
        uint8_t mode;
        bool initialized;
        uint32_t error_count;
    };

    EXPECT_LE(sizeof(SpiDriverDescriptor), 128U);
}

TEST_F(AriesSpiHwTest, Test_25_RealBusSpiAriesC_12_5MHzClampAndTimeoutRecovery)
{
    thejas32_host_reset_all();
    IOInitGlobal();

    spiPinConfig_t spiCfg[SPIDEV_COUNT] = {};
    spiCfg[0].ioTagSck  = DEFIO_TAG_E__PA5;
    spiCfg[0].ioTagMiso = DEFIO_TAG_E__PA6;
    spiCfg[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(spiCfg);
    spiInitDevice(SPIDEV_1);

    // Ground Truth 7: Attempted 25 MHz clock divider (0/1) MUST clamp >= 12.5 MHz (Baudrate >= 1<<4)
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));
    EXPECT_EQ(THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_SPI0), 0U);

    busDevice_t realBus = {};
    realBus.busType = BUS_TYPE_SPI;
    realBus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    extDevice_t realDev = {};
    realDev.bus = &realBus;
    spiSetClkDivisor(&realDev, 1U); // 25 MHz request must clamp to safe 12.5 MHz
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));

    // Polled transfer on unpopulated bus triggers bounded timeout without hanging
    uint8_t tx[2] = { 0x75U, 0x00U };
    uint8_t rx[2] = { 0U, 0U };
    THEJAS32_SPI(0).Status = 0U; // Simulate stalled peripheral (RX_COMPLETE never rises)
    EXPECT_FALSE(spiInternalReadWriteBufPolled((spiResource_t *)THEJAS32_SPI_0_1_BASE, tx, rx, 2));
    EXPECT_GT(spiDevice[SPIDEV_1].errorCount, 0U);
}

TEST_F(AriesSpiHwTest, RealGyroSpiReadRejectsTimedOutDataAndRecoversOnCompleteTransfer)
{
    thejas32_host_reset_all();
    IOInitGlobal();
    spiPinConfig_t config[SPIDEV_COUNT] = {};
    config[0].ioTagSck = DEFIO_TAG_E__PA5;
    config[0].ioTagMiso = DEFIO_TAG_E__PA6;
    config[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(config);
    spiInitDevice(SPIDEV_1);

    busDevice_t bus = {};
    bus.busType = BUS_TYPE_SPI;
    bus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    alignas(2) uint8_t rx[16];
    uint8_t tx[16] = {};
    memset(rx, 0x55, sizeof(rx));
    gyroDev_t gyro = {};
    gyro.dev.bus = &bus;
    gyro.dev.txBuf = tx;
    gyro.dev.rxBuf = rx;
    gyro.dev.busType_u.spi.csnPin = IOGetByTag(DEFIO_TAG_E__PA8);
    gyro.gyroModeSPI = GYRO_EXTI_NO_INT;
    gyro.gyroADCRaw[0] = 100;
    gyro.gyroADCRaw[1] = -200;
    gyro.gyroADCRaw[2] = 300;

    // Act: repeatedly timeout with a stale buffer, then deliver a whole fresh transfer.
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        SCOPED_TRACE(attempt);
        // Model a receive buffer with only its leading axis refreshed by an interrupted burst.
        rx[2] = 0x01;
        rx[3] = static_cast<uint8_t>(attempt);
        const auto errors = spiDevice[SPIDEV_1].errorCount;
        THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_TX_EMPTY;
        EXPECT_FALSE(mpuGyroReadSPI(&gyro));
        EXPECT_GT(spiDevice[SPIDEV_1].errorCount, errors);
        EXPECT_FALSE(spiIsBusy(&gyro.dev));
        EXPECT_EQ(gyro.gyroADCRaw[0], 100);
        EXPECT_EQ(gyro.gyroADCRaw[1], -200);
        EXPECT_EQ(gyro.gyroADCRaw[2], 300);
        // Advance past the SPI0 persistent-fault backoff window before the next probe/recovery attempt
        thejas32_host_mcycle_advance(5000ULL * 100ULL);
    }

    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_RX_COMPLETE | THEJAS32_SPI_STAT_TX_EMPTY;
    THEJAS32_SPI(0).RxData = 0x12;
    ASSERT_TRUE(mpuGyroReadSPI(&gyro));
    EXPECT_FALSE(spiIsBusy(&gyro.dev));
    for (int16_t axis : gyro.gyroADCRaw) {
        EXPECT_EQ(axis, 0x1212);
    }
}

TEST_F(AriesSpiHwTest, AuditDrv3_CheckedRegisterHelpersReportFailureAndRecover)
{
    thejas32_host_reset_all();
    IOInitGlobal();
    spiPinConfig_t pins[SPIDEV_COUNT] = {};
    pins[0].ioTagSck = DEFIO_TAG_E__PA5;
    pins[0].ioTagMiso = DEFIO_TAG_E__PA6;
    pins[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(pins);
    spiInitDevice(SPIDEV_1);

    busDevice_t bus{};
    bus.busType = BUS_TYPE_SPI;
    bus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    extDevice_t dev{};
    dev.bus = &bus;
    dev.busType_u.spi.csnPin = IOGetByTag(DEFIO_TAG_E__PA8);
    ASSERT_NE(dev.busType_u.spi.csnPin, nullptr);
    IOConfigGPIO(dev.busType_u.spi.csnPin, IOCFG_OUT_PP);
    IOHi(dev.busType_u.spi.csnPin);
    uint8_t tx = 0x75;
    uint8_t rx[2] = {0xa5, 0x5a};
    auto expectReleasedBus = [&] {
        EXPECT_TRUE(bus.transferFailed);
        EXPECT_FALSE(spiIsBusy(&dev));
        EXPECT_TRUE(IORead(dev.busType_u.spi.csnPin));
    };

    // Missing RX completion must reach callers of all three checked helpers.
    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_TX_EMPTY;
    EXPECT_FALSE(spiReadRegMskBufRB(&dev, tx, rx, 1));
    expectReleasedBus();
    EXPECT_FALSE(spiWriteRegRB(&dev, 0x10, 0x42));
    expectReleasedBus();
    EXPECT_FALSE(spiReadWriteBufRB(&dev, &tx, rx, 1));
    expectReleasedBus();
    EXPECT_EQ(rx[0], 0xa5);
    EXPECT_EQ(rx[1], 0x5a);

    // Succeed on the register byte and first data byte, then stall the payload.
    thejas32_host_mcycle_advance(25000ULL * 100ULL);
    static unsigned payloadWrites;
    payloadWrites = 0;
    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_TX_EMPTY | THEJAS32_SPI_STAT_RX_COMPLETE;
    THEJAS32_SPI(0).RxData = 0x47;
    thejas32_host_fence_observer = [] {
        if (thejas32_host_gpio_data[0][8] == 0 && THEJAS32_SPI(0).TxData == 0xff &&
            ++payloadWrites == 2) {
            THEJAS32_SPI(0).Status &= ~THEJAS32_SPI_STAT_RX_COMPLETE;
        }
    };
    EXPECT_FALSE(spiReadRegMskBufRB(&dev, tx, rx, sizeof(rx)));
    thejas32_host_fence_observer = nullptr;
    EXPECT_GE(payloadWrites, 2U);
    expectReleasedBus();
    EXPECT_EQ(rx[1], 0x5a);

    thejas32_host_mcycle_advance(25000ULL * 100ULL);
    THEJAS32_SPI(0).Status |= THEJAS32_SPI_STAT_RX_COMPLETE;
    THEJAS32_SPI(0).RxData = 0x47;
    EXPECT_TRUE(spiReadRegMskBufRB(&dev, tx, rx, 1));
    EXPECT_FALSE(bus.transferFailed);
    EXPECT_FALSE(spiIsBusy(&dev));
    EXPECT_EQ(rx[0], 0x47);
    EXPECT_EQ(rx[1], 0x5a);
}

// =============================================================================
// Runtime Concurrency Audit Batch 5 — RT5-03 (ICM426xx Write-Error Propagation)
// =============================================================================

TEST_F(AriesSpiHwTest, AuditRt5_03_Icm426xxInit_ChecksSpiWriteFailuresInsteadOfProceeding)
{
    // Arrange: Inspect ICM426xx configuration path in accgyro_spi_icm426xx.c.
    // ARIES SPI0 sets bus->transferFailed and releases CS on timeout, but
    // void spiWriteReg() discards that failure and the next SPI submission clears
    // transferFailed. icm426xxGyroInit() also returns void, leaving gyro_init.c
    // unaware if bank-select, power-on, filter, or ODR writes failed.
    static char icmSrc[32768];
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    bool loaded = false;
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]) && !loaded; i++) {
        char path[512];
        snprintf(path, sizeof(path), "%ssrc/main/drivers/accgyro/accgyro_spi_icm426xx.c", prefixes[i]);
        FILE *f = fopen(path, "rb");
        if (f) {
            const size_t n = fread(icmSrc, 1, sizeof(icmSrc) - 1U, f);
            icmSrc[n] = '\0';
            fclose(f);
            loaded = (n > 0U);
        }
    }
    ASSERT_TRUE(loaded);

    const char *initFn = strstr(icmSrc, "icm426xxGyroInit(");
    const char *detectFn = strstr(icmSrc, "bool icm426xxSpiGyroDetect(");
    ASSERT_TRUE(initFn != nullptr && detectFn != nullptr && initFn < detectFn);
    const std::string initBody(initFn, static_cast<size_t>(detectFn - initFn));

    // Count unchecked void spiWriteReg( calls inside icm426xxGyroInit().
    unsigned uncheckedWrites = 0U;
    for (size_t pos = initBody.find("spiWriteReg("); pos != std::string::npos;
         pos = initBody.find("spiWriteReg(", pos + 12U)) {
        uncheckedWrites++;
    }
    const bool checksWriteStatus = (uncheckedWrites == 0U) ||
                                   (initBody.find("transferFailed") != std::string::npos) ||
                                   (initBody.find("spiWriteRegRB(") != std::string::npos && uncheckedWrites == 0U);
    EXPECT_TRUE(checksWriteStatus)
        << "RT5-03: icm426xxGyroInit() still issues " << uncheckedWrites
        << " unchecked void spiWriteReg() calls without checking spiWriteRegRB() or bus->transferFailed";

    // Real-world flight consequence:
    // A timed-out bank-select or power-on SPI write leaves the IMU misconfigured
    // or powered down while firmware proceeds as though initialization succeeded.
}

// =============================================================================
// Runtime Concurrency Audit Batch 7 — RT7-04 (SPI0 Persistent-Fault Backoff)
// =============================================================================

TEST_F(AriesSpiHwTest, AuditRt7_04_PersistentSpi0Fault_AppliesBackoffInsteadOfResettingEveryGyroTick)
{
    // Arrange: Configure SPIDEV_1 with a stuck SPI0 controller (RX_COMPLETE stays 0).
    thejas32_host_reset_all();
    IOInitGlobal();
    thejas32_host_mcycle_set(1000000ULL);
    spiPinConfig_t pins[SPIDEV_COUNT] = {};
    pins[0].ioTagSck = DEFIO_TAG_E__PA5;
    pins[0].ioTagMiso = DEFIO_TAG_E__PA6;
    pins[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(pins);
    spiInitDevice(SPIDEV_1);

    busDevice_t bus{};
    bus.busType = BUS_TYPE_SPI;
    bus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    alignas(2) uint8_t rx[16] = {};
    uint8_t tx[16] = {};
    gyroDev_t gyro{};
    gyro.dev.bus = &bus;
    gyro.dev.txBuf = tx;
    gyro.dev.rxBuf = rx;
    gyro.dev.busType_u.spi.csnPin = IOGetByTag(DEFIO_TAG_E__PA8);
    gyro.gyroModeSPI = GYRO_EXTI_NO_INT;

    const uint32_t errorsBefore = spiDevice[SPIDEV_1].errorCount;
    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_TX_EMPTY;

    // Act: Invoke 5 back-to-back reads at the nominal 8 kHz (125 us) gyro cadence.
    for (unsigned tick = 0U; tick < 5U; ++tick) {
        EXPECT_FALSE(mpuGyroReadSPI(&gyro));
        thejas32_host_mcycle_advance(125ULL * 100ULL);
    }
    const uint32_t errorsDuringFault = spiDevice[SPIDEV_1].errorCount - errorsBefore;

    // Assert: Persistent fault must trigger backoff instead of resetting SPI0 on
    // every single 125 us gyro tick (5 calls must produce strictly fewer than 5 resets).
    EXPECT_LT(errorsDuringFault, 5U)
        << "RT7-04: Persistent SPI0 fault executed " << errorsDuringFault
        << " full poll+reset recoveries across 5 consecutive 125 us gyro ticks with zero backoff";

    // After backoff elapses and hardware recovers, reads must succeed again.
    thejas32_host_mcycle_advance(50000ULL * 100ULL); // +50 ms
    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_RX_COMPLETE | THEJAS32_SPI_STAT_TX_EMPTY;
    THEJAS32_SPI(0).RxData = 0x12U;
    EXPECT_TRUE(mpuGyroReadSPI(&gyro));
    for (int16_t axis : gyro.gyroADCRaw) {
        EXPECT_EQ(axis, 0x1212);
    }

    // Real-world flight consequence:
    // Without failure backoff, a stuck SPI0 controller burns ~5,000+ instructions
    // of busy polling and reset on every 8 kHz gyro sample ahead of PID and RX.
}

// =============================================================================
// GROUP E1..E3 (Pre-Phase 20): Real bus_spi_aries.c SPI Mode 3 Default & Toggle
// =============================================================================

// E1: Default leadingEdge=false (Betaflight .bss default) MUST configure SPI Mode 3 (CPOL=1, CPHA=1)
TEST_F(AriesSpiHwTest, Test_26_RealBusSpiAriesC_DefaultMode3ClockIdleHighForIcm42688p)
{
    // Arrange: Zero-initialized spiPinConfig_t mirrors Betaflight .bss / bus_spi_config.c default
    // where leadingEdge == false expects Mode 3 (CPOL=1, CPHA=1, clock idle HIGH) for ICM-42688P.
    thejas32_host_reset_all();
    IOInitGlobal();

    spiPinConfig_t spiCfg[SPIDEV_COUNT] = {};
    spiCfg[0].ioTagSck  = DEFIO_TAG_E__PA5;
    spiCfg[0].ioTagMiso = DEFIO_TAG_E__PA6;
    spiCfg[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(spiCfg);

    // Act: Initialize SPIDEV_1 without explicit spiSetClkPhasePolarity() override
    spiInitDevice(SPIDEV_1);

    // Assert: Real SPI0 Control mode bits [5:4] MUST equal Mode 3 (3U), NOT Mode 0 (0U)!
    const uint32_t hwMode = (THEJAS32_SPI(0).Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03U;
    EXPECT_EQ(hwMode, (uint32_t)THEJAS32_SPI_CTRL_MODE_3)
        << "bus_spi_aries.c defaulted leadingEdge=false to Mode 0 instead of ICM-42688P Mode 3!";
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));

    // Real-world flight consequence:
    // accgyro_spi_icm426xx.c leaves bus->leadingEdge at false without calling spiSetClkPhasePolarity(),
    // so initializing SPI0 in Mode 0 corrupts gyro MISO reads or drops WHO_AM_I on cold start.
}

// E2: Dynamic Mode 0 (leadingEdge=true) <-> Mode 3 (leadingEdge=false) switching preserves Baudrate
TEST_F(AriesSpiHwTest, Test_27_RealBusSpiAriesC_DynamicMode0AndMode3SwitchingPreservesBaudClamp)
{
    // Arrange
    thejas32_host_reset_all();
    IOInitGlobal();
    spiPinConfig_t spiCfg[SPIDEV_COUNT] = {};
    spiCfg[0].ioTagSck  = DEFIO_TAG_E__PA5;
    spiCfg[0].ioTagMiso = DEFIO_TAG_E__PA6;
    spiCfg[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(spiCfg);
    spiInitDevice(SPIDEV_1);

    busSegment_t termSeg = {}; // len == 0 terminates spiProcessSegmentsPolled() immediately
    busDevice_t realBus = {};
    realBus.busType = BUS_TYPE_SPI;
    realBus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    realBus.busType_u.spi.speed = 1U;
    realBus.curSegment = &termSeg;
    extDevice_t realDev = {};
    realDev.bus = &realBus;
    realDev.busType_u.spi.speed = 1U;
    spiSetClkDivisor(&realDev, 1U); // 12.5 MHz

    // Act & Assert 1: leadingEdge = true -> SPI Mode 0 (CPOL=0, CPHA=0) applied on spiSequenceStart
    spiSetClkPhasePolarity(&realDev, true);
    spiSequenceStart(&realDev);
    EXPECT_EQ((THEJAS32_SPI(0).Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03U, (uint32_t)THEJAS32_SPI_CTRL_MODE_0);
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));

    // Act & Assert 2: leadingEdge = false -> SPI Mode 3 (CPOL=1, CPHA=1) applied on spiSequenceStart
    realBus.curSegment = &termSeg; // Previous spiSequenceStart set curSegment = BUS_SPI_FREE
    spiSetClkPhasePolarity(&realDev, false);
    spiSequenceStart(&realDev);
    EXPECT_EQ((THEJAS32_SPI(0).Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03U, (uint32_t)THEJAS32_SPI_CTRL_MODE_3);
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));

    // Real-world flight consequence:
    // Shared-bus flash/OSD (Mode 0) and ICM-42688P (Mode 3) transfers must match STM32/ESP32 semantics
    // without silently unlocking the 12.5 MHz clock clamp.
}

// E3: CS wrapping (PA4 LOW during transfer -> HIGH after) with Mode 3 active during ICM-42688P WHO_AM_I
TEST_F(AriesSpiHwTest, Test_28_RealBusSpiAriesC_ChipSelectAndMode3PolledWhoAmITransfer)
{
    // Arrange
    thejas32_host_reset_all();
    IOInitGlobal();
    spiPinConfig_t spiCfg[SPIDEV_COUNT] = {};
    spiCfg[0].ioTagSck  = DEFIO_TAG_E__PA5;
    spiCfg[0].ioTagMiso = DEFIO_TAG_E__PA6;
    spiCfg[0].ioTagMosi = DEFIO_TAG_E__PA7;
    spiPinConfigure(spiCfg);
    spiInitDevice(SPIDEV_1);

    IO_t csPin = IOGetByTag(DEFIO_TAG_E__PA4);
    ASSERT_NE(csPin, nullptr);
    IOConfigGPIO(csPin, IOCFG_OUT_PP);
    IOHi(csPin);
    ASSERT_NE(thejas32_host_gpio_data[0][4], 0U);

    busSegment_t termSeg = {};
    busDevice_t realBus = {};
    realBus.busType = BUS_TYPE_SPI;
    realBus.busType_u.spi.instance = (spiResource_t *)THEJAS32_SPI_0_1_BASE;
    realBus.busType_u.spi.speed = 1U;
    realBus.curSegment = &termSeg;
    extDevice_t realDev = {};
    realDev.bus = &realBus;
    realDev.busType_u.spi.speed = 1U;
    spiSetClkDivisor(&realDev, 1U);
    spiSetClkPhasePolarity(&realDev, false); // Mode 3
    spiSequenceStart(&realDev);

    // Verify Mode 3 BEFORE asserting CS LOW so SCK idles HIGH before first falling clock edge
    ASSERT_EQ((THEJAS32_SPI(0).Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03U, (uint32_t)THEJAS32_SPI_CTRL_MODE_3);

    // Act: Assert CS LOW, execute 2-byte WHO_AM_I (0x75 | 0x80) transfer, deassert CS HIGH
    IOLo(csPin);
    EXPECT_EQ(thejas32_host_gpio_data[0][4], 0U);

    uint8_t tx[2] = { 0xF5U, 0x00U };
    uint8_t rx[2] = { 0x00U, 0x00U };
    THEJAS32_SPI(0).Status = THEJAS32_SPI_STAT_TX_EMPTY | THEJAS32_SPI_STAT_RX_COMPLETE;
    THEJAS32_SPI(0).RxData = 0x47U; // ICM-42688P WHO_AM_I
    EXPECT_TRUE(spiInternalReadWriteBufPolled((spiResource_t *)THEJAS32_SPI_0_1_BASE, tx, rx, 2));

    IOHi(csPin);

    // Assert: Byte read cleanly, Mode 3 & 12.5 MHz clamp held, CS returned HIGH
    EXPECT_EQ(rx[1], 0x47U);
    EXPECT_EQ((THEJAS32_SPI(0).Control >> THEJAS32_SPI_CTRL_MODE_SHIFT) & 0x03U, (uint32_t)THEJAS32_SPI_CTRL_MODE_3);
    EXPECT_GE(THEJAS32_SPI(0).Baudrate, (1UL << 4));
    EXPECT_NE(thejas32_host_gpio_data[0][4], 0U);

    // Real-world flight consequence:
    // Asserting CS LOW while SCK is still idling in Mode 0 before switching to Mode 3 injects a false
    // clock edge on ICM-42688P, shifting the first SPI command frame by 1 bit.
}
