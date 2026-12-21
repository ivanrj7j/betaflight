#include "platform.h"

#include "drivers/bus_i2c.h"
#include "platform/i2c_aries.h"
#include "platform/ina219_aries.h"

#define INA219_READ_PERIOD_US 50000U
#define INA219_STALE_AFTER_US 250000U
#define INA219_CONVERSION_READY (1U << 1)
#define INA219_MAX_MILLIVOLTS 26000U

static ariesIna219Sample_t sample;
static uint8_t rx[2];
static uint32_t pendingSequence;
static uint8_t pendingRegister;
static bool pendingIsWrite;
static bool modeWritePending;
static uint8_t modeConfigBytes[2] = { 0x39U, 0x9FU };
static timeUs_t lastRequest;
static bool requested;
static bool configRequested;

void ariesIna219Init(void)
{
    sample = (ariesIna219Sample_t){ .status = ARIES_INA219_WAITING };
    pendingSequence = 0;
    pendingIsWrite = false;
    // BEHAVIOR_FIX(HD4-06): write continuous-mode config (0x399F) on init before reading 0x02; was leaving power-down INA219 asleep; revert this commit to restore
    modeWritePending = true;
    requested = false;
#if defined(ARIES_PROBE_DEBUG) && ARIES_PROBE_DEBUG > 0
    configRequested = true;
#else
    configRequested = false;
#endif
}

void ariesIna219RequestConfig(void)
{
    configRequested = true;
}

static void finishRead(timeUs_t now, bool error)
{
    if (error) {
        sample.status = ARIES_INA219_I2C_ERROR;
        sample.configValid = false;
        return;
    }

    // TI INA219 SBOS448G, section 8.6.3.2. OVF describes current/power math.
    sample.raw = ((uint16_t)rx[0] << 8) | rx[1];
    if (!(sample.raw & INA219_CONVERSION_READY)) {
        sample.status = ARIES_INA219_NOT_READY;
        return;
    }

    const uint16_t millivolts = (sample.raw >> 3) * 4U;
    if (millivolts > INA219_MAX_MILLIVOLTS) {
        sample.status = ARIES_INA219_INVALID;
        return;
    }

    sample.millivolts = millivolts;
    sample.sampledAt = now;
    sample.reads++;
    sample.status = ARIES_INA219_READY;
}

void ariesIna219Update(timeUs_t now)
{
    if (pendingSequence) {
        bool error;
        if (ariesI2cQuerySeq(I2CDEV_0, pendingSequence, &error)) {
            return;
        }
        pendingSequence = 0;
        if (pendingIsWrite) {
            pendingIsWrite = false;
            if (error) {
                sample.status = ARIES_INA219_I2C_ERROR;
                lastRequest = now;
                requested = true;
            } else {
                modeWritePending = false;
            }
            return;
        }
        if (pendingRegister == ARIES_INA219_CONFIG_REG) {
            sample.configValid = !error;
            if (!error) {
                sample.configWord = ((uint16_t)rx[0] << 8) | rx[1];
            }
        } else {
            finishRead(now, error);
        }
        return;
    }

    const bool voltageDue = !requested || now - lastRequest >= INA219_READ_PERIOD_US;
    if (modeWritePending) {
        if (requested && now - lastRequest < INA219_READ_PERIOD_US) {
            return;
        }
        if (i2cBusy(I2CDEV_0, NULL)) {
            ariesI2cRequestTurn(I2CDEV_0, ARIES_INA219_ADDRESS);
            return;
        }
        if (i2cWriteBuffer(I2CDEV_0, ARIES_INA219_ADDRESS, ARIES_INA219_CONFIG_REG, sizeof(modeConfigBytes), modeConfigBytes)) {
            pendingSequence = ariesI2cGetLastSeq(I2CDEV_0);
            pendingRegister = ARIES_INA219_CONFIG_REG;
            pendingIsWrite = true;
        }
        return;
    }
    if (!voltageDue && !configRequested) {
        return;
    }

    // Poll I2C0 so a completed transfer from another client can release the bus.
    if (i2cBusy(I2CDEV_0, NULL)) {
        ariesI2cRequestTurn(I2CDEV_0, ARIES_INA219_ADDRESS);
        return;
    }

    // Service a due voltage sample first and read the configuration between samples.
    const uint8_t reg = voltageDue ? ARIES_INA219_BUS_VOLTAGE_REG : ARIES_INA219_CONFIG_REG;
    if (i2cReadBuffer(I2CDEV_0, ARIES_INA219_ADDRESS, reg, sizeof(rx), rx)) {
        pendingSequence = ariesI2cGetLastSeq(I2CDEV_0);
        pendingRegister = reg;
        if (voltageDue) {
            lastRequest = now;
            requested = true;
        } else {
            configRequested = false;
        }
    }
}

ariesIna219Sample_t ariesIna219GetSample(timeUs_t now)
{
    ariesIna219Sample_t result = sample;
    if (result.status == ARIES_INA219_READY && now - result.sampledAt >= INA219_STALE_AFTER_US) {
        result.status = ARIES_INA219_STALE;
        result.configValid = false;
    }
    if (result.status != ARIES_INA219_READY) {
        result.millivolts = 0;
    }
    return result;
}
