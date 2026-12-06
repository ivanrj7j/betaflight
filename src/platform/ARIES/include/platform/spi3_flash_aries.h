/*
 * This file is part of Betaflight.
 *
 * Bounded Polled SPI3 NOR Flash Controller Driver for C-DAC ARIES v3.0
 * (THEJAS32 / VEGA ET1031 @ 100 MHz, Base: 0x10200200, U5 AT25SF161).
 *
 * References:
 *   - lib/vega-sdk/vega-sdk/bsp/include/spi.h & drivers/spi/spi.c
 *   - lib/vega-bsp/libraries/EEPROM_SPI/at25sf161.cpp
 *   - lib/vega-bsp/libraries/SPI/src/SPI.cpp
 *   - knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void ariesSpi3FlashInit(void);
bool ariesSpi3FlashTransfer(void *context, uint32_t controller, const uint8_t *tx, uint8_t *rx, size_t length);
uint32_t ariesSpi3FlashErrorCount(void);
void ariesSpi3FlashResetErrors(void);

#ifdef __cplusplus
}
#endif
