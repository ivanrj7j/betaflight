/*
 * This file is part of Betaflight.
 *
 * Non-blocking _REG8 I2C controller bit masks and FSM interface for C-DAC ARIES v3.0
 * (THEJAS32 / VEGA ET1031 RISC-V @ 100 MHz).
 * Ref: lib/vega-bsp/cores/arduino/Wire8.h & lib/vega-sdk/vega-sdk/bsp/include/i2c.h
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "drivers/bus_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

// CR (0x00) bits
#define THEJAS32_I2C_CR_START           0x01U
#define THEJAS32_I2C_CR_STOP            0x02U
#define THEJAS32_I2C_CR_RDLEN(len)      ((uint8_t)(((uint8_t)(len) & 0x1FU) << 2))

// SR0 (0x01) bits
#define THEJAS32_I2C_SR0_STAS           (1U << 0)
#define THEJAS32_I2C_SR0_STPS           (1U << 1)
#define THEJAS32_I2C_SR0_TxFFF          (1U << 2)
#define THEJAS32_I2C_SR0_TxFFE          (1U << 3)
#define THEJAS32_I2C_SR0_TxC            (1U << 4)
#define THEJAS32_I2C_SR0_RxFFF          (1U << 5)
#define THEJAS32_I2C_SR0_RxFFE          (1U << 6)
#define THEJAS32_I2C_SR0_RxC            (1U << 7)

// SR1 (0x02) bits
#define THEJAS32_I2C_SR1_NACK           (1U << 0)
#define THEJAS32_I2C_SR1_TxINTR         (1U << 1)
#define THEJAS32_I2C_SR1_RxINTR         (1U << 2)

// Hardware FIFO limits and timeout bounds
#define THEJAS32_I2C_FIFO_SIZE          16U
#define THEJAS32_I2C_MAX_CLK_KHZ        400U
#define THEJAS32_I2C_STEP_TIMEOUT_US    2500U

bool ariesI2cPoll(i2cDevice_e device);
uint32_t ariesI2cGetLastSeq(i2cDevice_e device);
bool ariesI2cQuerySeq(i2cDevice_e device, uint32_t seq, bool *error);
void ariesI2cRequestTurn(i2cDevice_e device, uint8_t addr7);

#ifdef __cplusplus
}
#endif
