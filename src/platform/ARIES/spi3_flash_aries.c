/*
 * This file is part of Betaflight.
 *
 * Bounded Polled SPI3 Master Driver for C-DAC ARIES v3.0 Onboard NOR Flash U5
 * (AT25SF161, JEDEC 1f:86:01, Controller Base 0x10200200UL).
 *
 * Strictly isolated from Header J1 SPI0 (SPIDEV_1 ICM-42688P), Timer 1 PWM,
 * and UART0..2 state/error counters.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"
#include "platform/spi3_flash_aries.h"

#if defined(ARIES) && (defined(USE_ARIES_SPI3_LOGGER) || defined(UNIT_TEST))

// Hardware Register Bitmasks (C-DAC VEGA SDK spi.h)
#define THEJAS32_SPI3_CTRL_MODE_SHIFT   4U
#define THEJAS32_SPI3_CTRL_MODE_3       3U
#define THEJAS32_SPI3_CTRL_CSAAT_BIT    (1UL << 8)

#define THEJAS32_SPI3_STAT_BUSY         (1UL << 4)
#define THEJAS32_SPI3_STAT_OVERRUN      (1UL << 5)
#define THEJAS32_SPI3_STAT_RX_COMPLETE  (1UL << 6)
#define THEJAS32_SPI3_STAT_TX_EMPTY     (1UL << 7)

// Divisor 1 -> 12.5 MHz (<= 12.5 MHz target ceiling; 0 = 25 MHz never used)
#define THEJAS32_SPI3_BAUD_DIV_8        1U
#define THEJAS32_SPI3_TIMEOUT_CYCLES    4096U

static uint32_t ariesSpi3Errors = 0U;
static bool ariesSpi3Initialized = false;

static inline thejas32_spi_reg_t *ariesSpi3Hw(void)
{
    return thejas32_spi_from_instance((const void *)THEJAS32_SPI3_BASE);
}

static void ariesSpi3ResetController(thejas32_spi_reg_t *hw)
{
    // Always drop CSAAT chip-select before toggling control word (VEGA SDK spi.c)
    const uint32_t savedCtrl = hw->Control & ~THEJAS32_SPI3_CTRL_CSAAT_BIT;
    volatile uint32_t dummy = hw->RxData;
    (void)dummy;

    hw->Control = 0U;
    THEJAS32_MEMORY_FENCE();
    hw->Control = savedCtrl;
    THEJAS32_MEMORY_FENCE();

    dummy = hw->RxData;
    (void)dummy;
    ariesSpi3Errors++;
}

void ariesSpi3FlashInit(void)
{
    thejas32_spi_reg_t *hw = ariesSpi3Hw();
    hw->Baudrate = (THEJAS32_SPI3_BAUD_DIV_8 << 4);
    hw->Control = (THEJAS32_SPI3_CTRL_MODE_3 << THEJAS32_SPI3_CTRL_MODE_SHIFT);
    THEJAS32_MEMORY_FENCE();

    volatile uint32_t dummy = hw->RxData;
    (void)dummy;
    ariesSpi3Initialized = true;
}

uint32_t ariesSpi3FlashErrorCount(void)
{
    return ariesSpi3Errors;
}

void ariesSpi3FlashResetErrors(void)
{
    ariesSpi3Errors = 0U;
}

static bool ariesSpi3WaitReady(thejas32_spi_reg_t *hw)
{
    uint32_t timeout = THEJAS32_SPI3_TIMEOUT_CYCLES;
    while (((hw->Status & THEJAS32_SPI3_STAT_BUSY) ||
            !(hw->Status & THEJAS32_SPI3_STAT_TX_EMPTY) ||
            (hw->Status & THEJAS32_SPI3_STAT_OVERRUN)) && --timeout) {
    }
    return timeout != 0U;
}

bool ariesSpi3FlashTransfer(void *context, uint32_t controller, const uint8_t *tx, uint8_t *rx, size_t length)
{
    UNUSED(context);

    if (controller != THEJAS32_SPI3_BASE || tx == NULL || length == 0U) {
        return false;
    }

    if (!ariesSpi3Initialized) {
        ariesSpi3FlashInit();
    }

    thejas32_spi_reg_t *hw = ariesSpi3Hw();
    if (!ariesSpi3WaitReady(hw)) {
        ariesSpi3ResetController(hw);
        return false;
    }

    // Flush any stale unread RX byte cleanly before asserting CS
    if (hw->Status & THEJAS32_SPI3_STAT_RX_COMPLETE) {
        volatile uint32_t flush = hw->RxData;
        (void)flush;
    }

    // Assert hardware chip select for the complete command + payload interval (CSAAT = 1)
    hw->Control |= THEJAS32_SPI3_CTRL_CSAAT_BIT;
    THEJAS32_MEMORY_FENCE();

    for (size_t i = 0U; i < length; i++) {
        uint32_t timeout = THEJAS32_SPI3_TIMEOUT_CYCLES;
        while (((hw->Status & THEJAS32_SPI3_STAT_BUSY) ||
                !(hw->Status & THEJAS32_SPI3_STAT_TX_EMPTY)) && --timeout) {
        }
        if (timeout == 0U) {
            hw->Control &= ~THEJAS32_SPI3_CTRL_CSAAT_BIT;
            THEJAS32_MEMORY_FENCE();
            ariesSpi3ResetController(hw);
            return false;
        }

        hw->TxData = tx[i];
        THEJAS32_MEMORY_FENCE();

        timeout = THEJAS32_SPI3_TIMEOUT_CYCLES;
        while (!(hw->Status & THEJAS32_SPI3_STAT_RX_COMPLETE) && --timeout) {
        }
        if (timeout == 0U || (hw->Status & THEJAS32_SPI3_STAT_OVERRUN)) {
            hw->Control &= ~THEJAS32_SPI3_CTRL_CSAAT_BIT;
            THEJAS32_MEMORY_FENCE();
            ariesSpi3ResetController(hw);
            return false;
        }

        const uint8_t inByte = (uint8_t)(hw->RxData & 0xFFU);
        if (rx != NULL) {
            rx[i] = inByte;
        }
    }

    // Deassert CSAAT chip select cleanly after the command completes
    hw->Control &= ~THEJAS32_SPI3_CTRL_CSAAT_BIT;
    THEJAS32_MEMORY_FENCE();
    return true;
}

#endif // ARIES && (USE_ARIES_SPI3_LOGGER || UNIT_TEST)
