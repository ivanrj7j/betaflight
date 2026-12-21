/*
 * This file is part of Betaflight.
 *
 * Non-blocking split-tick ADS1015 (U9 @ 0x48 on I2C2 0x10001000) ADC driver for ARIES v3.0.
 * Replaces VEGA BSP's blocking delayMicroseconds() + busy-loop analogRead() with a
 * zero-spin state machine yielding normalized 12-bit Betaflight samples (0..4095 for 0..3.3V).
 *
 * References:
 *   - knowledgebase/datasheets/ads1015.pdf (Table 8-4 Config Register, PGA ±4.096V, 3300 SPS)
 *   - lib/vega-bsp/cores/arduino/wiring_analog.h & wiring_analog.cpp
 *   - knowledgebase/optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_ADC

#include "common/time.h"
#include "common/utils.h"
#include "drivers/adc.h"
#include "drivers/bus_i2c.h"
#include "drivers/time.h"
#include "pg/adc.h"
#include "platform/adc_aries.h"
#include "platform/i2c_aries.h"

typedef enum {
    ARIES_ADC_STATE_IDLE = 0,
    ARIES_ADC_STATE_WAIT_CFG_WRITE,
    ARIES_ADC_STATE_WAIT_CONV,
    ARIES_ADC_STATE_WAIT_DATA_READ,
} ariesAdcState_e;

#define ARIES_ADC_STALE_TIMEOUT_US 250000U

static uint16_t adcValues[ADC_EXTERNAL_COUNT];
static bool adcChannelEnabled[ADC_EXTERNAL_COUNT];
static bool adcChannelValid[ADC_EXTERNAL_COUNT];
static timeUs_t adcLastValidUs[ADC_EXTERNAL_COUNT];
static ariesAdcState_e adcState = ARIES_ADC_STATE_IDLE;
static uint8_t adcCurChannel = 0;
static uint32_t adcPendingSeq = 0;
static timeUs_t adcConvStartUs = 0;
static timeUs_t adcBackoffUntilUs = 0;
static bool adcBackoffActive = false;
static timeUs_t adcLastPollUs = 0;
static bool adcLastPollValid = false;
static uint8_t adcRxBuf[2];
static bool adcInitialized = false;

static uint16_t ads1015MuxForChannel(uint8_t ch)
{
    switch (ch) {
    case ADC_BATTERY:   return ADS1015_REG_CFG_MUX_SINGLE_0;
    case ADC_CURRENT:   return ADS1015_REG_CFG_MUX_SINGLE_1;
    case ADC_EXTERNAL1: return ADS1015_REG_CFG_MUX_SINGLE_2;
    case ADC_RSSI:      return ADS1015_REG_CFG_MUX_SINGLE_3;
    default:            return ADS1015_REG_CFG_MUX_SINGLE_0;
    }
}

static void ariesAdcSelectNextChannel(void)
{
    for (uint8_t offset = 1U; offset <= ADC_EXTERNAL_COUNT; offset++) {
        const uint8_t next = (uint8_t)((adcCurChannel + offset) % ADC_EXTERNAL_COUNT);
        if (adcChannelEnabled[next]) {
            adcCurChannel = next;
            return;
        }
    }
}

static uint16_t ads1015RawToBetaflight12Bit(const uint8_t *rawBytes)
{
    // ADS1015 stores signed 12-bit conversion result left-justified in MSBits [15:4]
    const int16_t raw12 = (int16_t)(((uint16_t)rawBytes[0] << 8) | rawBytes[1]) >> 4;
    if (raw12 <= 0) {
        return 0U;
    }
    if ((uint16_t)raw12 >= ADS1015_3V3_FULLSCALE_RAW12) {
        return 4095U;
    }
    // Scale 2 mV/LSB (PGA ±4.096V, 1650 == 3.300V) to Betaflight's canonical 0..4095 @ 3.300V range
    return (uint16_t)(((uint32_t)raw12 * 4095U + (ADS1015_3V3_FULLSCALE_RAW12 / 2U)) / ADS1015_3V3_FULLSCALE_RAW12);
}

static bool ariesAdcStartConfigWrite(timeUs_t nowUs)
{
    const uint16_t cfgWord = ADS1015_REG_CFG_OS_SINGLE
                           | ads1015MuxForChannel(adcCurChannel)
                           | ADS1015_REG_CFG_PGA_4_096V
                           | ADS1015_REG_CFG_MODE_SINGLE
                           | ADS1015_REG_CFG_DR_3300SPS
                           | ADS1015_REG_CFG_CQUE_NONE;

    uint8_t cfgBytes[2] = {
        (uint8_t)(cfgWord >> 8),
        (uint8_t)(cfgWord & 0xFFU),
    };

    if (!i2cWriteBuffer(I2CDEV_2, ADS1015_I2C_ADDR, ADS1015_REG_POINTER_CONFIG, sizeof(cfgBytes), cfgBytes)) {
        return false;
    }

    adcPendingSeq = ariesI2cGetLastSeq(I2CDEV_2);
    adcState = ARIES_ADC_STATE_WAIT_CFG_WRITE;
    adcConvStartUs = nowUs;
    return true;
}

void adcInit(const adcConfig_t *config)
{
    memset(adcValues, 0, sizeof(adcValues));
    memset(adcChannelEnabled, 0, sizeof(adcChannelEnabled));
    memset(adcChannelValid, 0, sizeof(adcChannelValid));
    memset(adcLastValidUs, 0, sizeof(adcLastValidUs));

    if (config) {
        adcChannelEnabled[ADC_BATTERY]   = config->vbat.enabled;
        adcChannelEnabled[ADC_CURRENT]   = config->current.enabled;
        adcChannelEnabled[ADC_EXTERNAL1] = config->external1.enabled;
        adcChannelEnabled[ADC_RSSI]      = config->rssi.enabled;
    } else {
        adcChannelEnabled[ADC_BATTERY] = true;
        adcChannelEnabled[ADC_CURRENT] = true;
    }

    adcCurChannel = ADC_BATTERY;
    if (!adcChannelEnabled[adcCurChannel]) {
        ariesAdcSelectNextChannel();
    }

    adcState = ARIES_ADC_STATE_IDLE;
    adcPendingSeq = 0;
    adcConvStartUs = 0;
    adcBackoffUntilUs = 0;
    adcBackoffActive = false;
    adcLastPollUs = 0;
    adcLastPollValid = false;
    adcInitialized = true;
}

uint16_t adcGetValue(adcSource_e source)
{
    if (source < 0 || (int)source >= ADC_EXTERNAL_COUNT) {
        return 0U;
    }
    return adcValues[source];
}

bool adcIsChannelValid(adcSource_e source)
{
    if (source < 0 || (int)source >= ADC_EXTERNAL_COUNT) {
        return false;
    }
    return adcChannelValid[source];
}

static void ariesAdcRefreshStaleness(timeUs_t currentTimeUs)
{
    for (uint8_t ch = 0U; ch < ADC_EXTERNAL_COUNT; ch++) {
        if (adcChannelValid[ch] &&
            cmpTimeUs(currentTimeUs, adcLastValidUs[ch]) >= (int32_t)ARIES_ADC_STALE_TIMEOUT_US) {
            adcChannelValid[ch] = false;
        }
    }
}

#if !defined(USE_ADC_INTERNAL) && !defined(UNIT_TEST)
uint16_t getVrefMv(void)
{
    return 3300U;
}
#endif

// Non-blocking split-tick ADS1015 FSM; called cleanly from taskMain() and host unit tests
void ariesAdcUpdate(timeUs_t currentTimeUs)
{
    if (!adcInitialized) {
        return;
    }

    ariesAdcRefreshStaleness(currentTimeUs);

    bool i2cErr = false;

    // Service active I2C2 transfers on every taskMain() tick before admission throttling
    if (adcState == ARIES_ADC_STATE_WAIT_CFG_WRITE) {
        // BEHAVIOR_FIX(HD4-04): track own I2C2 sequence and advance channel on error; was controller-wide i2cBusy() and retrying same channel forever; revert this commit to restore
        if (ariesI2cQuerySeq(I2CDEV_2, adcPendingSeq, &i2cErr)) {
            return;
        }
        adcPendingSeq = 0;
        if (i2cErr) {
            ariesAdcSelectNextChannel();
            adcState = ARIES_ADC_STATE_IDLE;
            adcBackoffUntilUs = currentTimeUs + ADS1015_ERROR_BACKOFF_US;
            adcBackoffActive = true;
            return;
        }
        // BEHAVIOR_FIX(HD4-03): restamp adcConvStartUs when config write completes; was anchored to write submission; revert this commit to restore
        adcConvStartUs = currentTimeUs;
        adcState = ARIES_ADC_STATE_WAIT_CONV;
    } else if (adcState == ARIES_ADC_STATE_WAIT_DATA_READ) {
        if (ariesI2cQuerySeq(I2CDEV_2, adcPendingSeq, &i2cErr)) {
            return;
        }
        adcPendingSeq = 0;
        if (i2cErr) {
            ariesAdcSelectNextChannel();
            adcState = ARIES_ADC_STATE_IDLE;
            adcBackoffUntilUs = currentTimeUs + ADS1015_ERROR_BACKOFF_US;
            adcBackoffActive = true;
            return;
        }
        adcValues[adcCurChannel] = ads1015RawToBetaflight12Bit(adcRxBuf);
        adcLastValidUs[adcCurChannel] = currentTimeUs;
        adcChannelValid[adcCurChannel] = true;
        ariesAdcSelectNextChannel();
        adcState = ARIES_ADC_STATE_IDLE;
    }

    if (adcLastPollValid && cmpTimeUs(currentTimeUs, adcLastPollUs) < 1500) {
        return;
    }
    adcLastPollUs = currentTimeUs;
    adcLastPollValid = true;

    if (adcBackoffActive && cmpTimeUs(currentTimeUs, adcBackoffUntilUs) < 0) {
        return;
    }
    adcBackoffActive = false;

    if (adcState == ARIES_ADC_STATE_WAIT_CONV) {
        if (cmpTimeUs(currentTimeUs, adcConvStartUs) < (int32_t)ADS1015_CONV_WAIT_US) {
            return;
        }
        if (i2cReadBuffer(I2CDEV_2, ADS1015_I2C_ADDR, ADS1015_REG_POINTER_CONVERT, sizeof(adcRxBuf), adcRxBuf)) {
            adcPendingSeq = ariesI2cGetLastSeq(I2CDEV_2);
            adcState = ARIES_ADC_STATE_WAIT_DATA_READ;
        }
        return;
    }

    if (adcState == ARIES_ADC_STATE_IDLE) {
        if (!i2cBusy(I2CDEV_2, NULL) && adcChannelEnabled[adcCurChannel]) {
            (void)ariesAdcStartConfigWrite(currentTimeUs);
        }
    }
}

#endif // USE_ADC
