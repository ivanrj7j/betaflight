/*
 * This file is part of Betaflight.
 *
 * Non-blocking split-tick ADS1015 (U9 @ 0x48 on I2C2) ADC interface for ARIES v3.0.
 * Ref: lib/vega-bsp/cores/arduino/wiring_analog.h & wiring_analog.cpp
 */

#pragma once

#include <stdint.h>

#include "drivers/time.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ADS1015_I2C_ADDR                0x48U
#define ADS1015_REG_POINTER_CONVERT     0x00U
#define ADS1015_REG_POINTER_CONFIG      0x01U

#define ADS1015_REG_CFG_OS_SINGLE       0x8000U
#define ADS1015_REG_CFG_MUX_SINGLE_0    0x4000U
#define ADS1015_REG_CFG_MUX_SINGLE_1    0x5000U
#define ADS1015_REG_CFG_MUX_SINGLE_2    0x6000U
#define ADS1015_REG_CFG_MUX_SINGLE_3    0x7000U
#define ADS1015_REG_CFG_PGA_4_096V      0x0200U
#define ADS1015_REG_CFG_MODE_SINGLE     0x0100U
#define ADS1015_REG_CFG_DR_3300SPS      0x00C0U
#define ADS1015_REG_CFG_CQUE_NONE       0x0003U

#define ADS1015_CONV_WAIT_US            1000U
#define ADS1015_ERROR_BACKOFF_US        50000U
#define ADS1015_3V3_FULLSCALE_RAW12     1650U

void ariesAdcUpdate(timeUs_t currentTimeUs);

#ifdef __cplusplus
}
#endif
