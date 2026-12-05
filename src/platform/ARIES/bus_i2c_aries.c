/*
 * This file is part of Betaflight.
 *
 * Bounded-timeout non-blocking _REG8 I2C state-machine driver for C-DAC ARIES v3.0
 * (THEJAS32 SoC / VEGA ET1031 RISC-V @ 100 MHz).
 *
 * Supports I2C0 (0x10000800, J10_10/12 external sensors), I2C1 (0x10000900), and
 * I2C2 / IIC_ADC (0x10001000, onboard ADS1015 U9 @ 0x48) uniformly via THEJAS32_I2C(n).
 *
 * References:
 *   - lib/vega-bsp/cores/arduino/Wire8.h & Wire8.cpp
 *   - lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c
 *   - knowledgebase/datasheets/bmp388.pdf & lis3mdl.pdf & ads1015.pdf
 *   - src/platform/ARIES/include/platform/bsp_thejas32.h
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_I2C

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_impl.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "pg/bus_i2c.h"
#include "platform/aries_probe.h"
#include "platform/i2c_aries.h"

const i2cHardware_t i2cHardware[I2CDEV_COUNT] = {
    {
        .device = I2CDEV_0,
        .reg = (i2cResource_t *)THEJAS32_I2C0_BASE,
        .sclPins = { I2CPINDEF(PB6), },
        .sdaPins = { I2CPINDEF(PB7), },
        .ev_irq = THEJAS32_IRQ_I2C0,
        .er_irq = THEJAS32_IRQ_I2C0,
    },
    {
        .device = I2CDEV_1,
        .reg = (i2cResource_t *)THEJAS32_I2C1_BASE,
        .sclPins = { I2CPINDEF(PB8), },
        .sdaPins = { I2CPINDEF(PB9), },
        .ev_irq = THEJAS32_IRQ_I2C1,
        .er_irq = THEJAS32_IRQ_I2C1,
    },
    {
        .device = I2CDEV_2,
        .reg = (i2cResource_t *)THEJAS32_I2C2_BASE,
        .sclPins = { I2CPINDEF(PB10), },
        .sdaPins = { I2CPINDEF(PB11), },
        .ev_irq = 0,
        .er_irq = 0,
    },
};

i2cDevice_t i2cDevice[I2CDEV_COUNT];
static volatile uint16_t i2cErrorCount = 0;

typedef enum {
    ARIES_I2C_IDLE = 0,
    ARIES_I2C_WR_WAIT_READY,
    ARIES_I2C_WR_WAIT_STAS,
    ARIES_I2C_WR_WAIT_TXC,
    ARIES_I2C_WR_WAIT_STPS,
    ARIES_I2C_RD_WAIT_ADDR_TXC,
    ARIES_I2C_RD_WAIT_RXC,
    ARIES_I2C_RD_WAIT_STPS,
} ariesI2cPhase_e;

typedef struct {
    ariesI2cPhase_e phase;
    timeUs_t phaseStartUs;
    uint8_t offset;
    uint8_t chunkLen;
    uint8_t txScratch[THEJAS32_I2C_FIFO_SIZE];
    bool initialized;
} ariesI2cCtx_t;

static ariesI2cCtx_t ariesI2cCtx[I2CDEV_COUNT];

static inline bool ariesI2cIsValidDevice(i2cDevice_e device)
{
    return (device >= I2CDEV_FIRST) && ((int)device < I2CDEV_COUNT);
}

static inline uint8_t ariesI2cBusChannel(i2cDevice_e device)
{
    return (uint8_t)device;
}

static inline void ariesI2cRecordError(uint8_t ch)
{
    i2cErrorCount++;
    if (ch == 2U) {
        ariesProbeRecordBusErr(PROBE_ERR_I2C2);
    } else if (ch == 0U) {
        ariesProbeRecordBusErr(PROBE_ERR_I2C0);
    }
}

static void ariesI2cAbort(uint8_t ch, i2cState_t *state, ariesI2cCtx_t *ctx)
{
    thejas32_i2c_t *hw = &THEJAS32_I2C(ch);
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TXCLR), &hw->TXCLR, 0xFFU);
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CR), &hw->CR, THEJAS32_I2C_CR_STOP);
    state->error = true;
    state->busy = false;
    ctx->phase = ARIES_I2C_IDLE;
    ariesI2cRecordError(ch);
}

static bool ariesI2cStartBurst(uint8_t ch, i2cState_t *state, ariesI2cCtx_t *ctx)
{
    thejas32_i2c_t *hw = &THEJAS32_I2C(ch);
    const timeUs_t nowUs = micros();
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TXCLR), &hw->TXCLR, 0xFFU);
    ctx->phase = ARIES_I2C_WR_WAIT_READY;
    ctx->phaseStartUs = nowUs;
    if (state->reading) {
        const uint8_t remaining = (uint8_t)(state->bytes - ctx->offset);
        ctx->chunkLen = (remaining > THEJAS32_I2C_FIFO_SIZE) ? THEJAS32_I2C_FIFO_SIZE : remaining;
    } else {
        ctx->chunkLen = state->bytes;
    }
    return true;
}

static bool ariesI2cStepWritePhase(uint8_t ch, i2cState_t *state, ariesI2cCtx_t *ctx, timeUs_t nowUs)
{
    thejas32_i2c_t *hw = &THEJAS32_I2C(ch);
    const uint8_t sr0 = hw->SR0;

    switch (ctx->phase) {
    case ARIES_I2C_WR_WAIT_READY:
        if ((sr0 & (THEJAS32_I2C_SR0_TxFFE | THEJAS32_I2C_SR0_TxC)) == (THEJAS32_I2C_SR0_TxFFE | THEJAS32_I2C_SR0_TxC)) {
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CR), &hw->CR, THEJAS32_I2C_CR_START);
            ctx->phase = ARIES_I2C_WR_WAIT_STAS;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    case ARIES_I2C_WR_WAIT_STAS:
        if (sr0 & THEJAS32_I2C_SR0_STAS) {
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TxFF), &hw->TxFF, (uint8_t)(state->addr & 0xFEU));
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TxFF), &hw->TxFF, (uint8_t)(state->reg + ctx->offset));
            if (state->writing) {
                for (uint8_t i = 0; i < ctx->chunkLen; i++) {
                    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TxFF), &hw->TxFF, ctx->txScratch[i]);
                }
            }
            ctx->phase = ARIES_I2C_WR_WAIT_TXC;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    case ARIES_I2C_WR_WAIT_TXC:
        if (sr0 & THEJAS32_I2C_SR0_TxC) {
            if (hw->SR1 & THEJAS32_I2C_SR1_NACK) {
                ariesI2cAbort(ch, state, ctx);
                return false;
            }
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CR), &hw->CR, THEJAS32_I2C_CR_STOP);
            ctx->phase = ARIES_I2C_WR_WAIT_STPS;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    case ARIES_I2C_WR_WAIT_STPS:
        if (sr0 & THEJAS32_I2C_SR0_STPS) {
            if (state->writing) {
                state->busy = false;
                state->error = false;
                ctx->phase = ARIES_I2C_IDLE;
                return false;
            }
            // BMP388, ADS1015, and VEGA IP core cleanly transition from STOP into read START
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CR), &hw->CR,
                                   (uint8_t)(THEJAS32_I2C_CR_RDLEN(ctx->chunkLen) | THEJAS32_I2C_CR_START));
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TxFF), &hw->TxFF, (uint8_t)(state->addr | 0x01U));
            ctx->phase = ARIES_I2C_RD_WAIT_ADDR_TXC;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    default:
        break;
    }

    return false;
}

static bool ariesI2cStepReadPhase(uint8_t ch, i2cState_t *state, ariesI2cCtx_t *ctx, timeUs_t nowUs)
{
    thejas32_i2c_t *hw = &THEJAS32_I2C(ch);
    const uint8_t sr0 = hw->SR0;

    switch (ctx->phase) {
    case ARIES_I2C_RD_WAIT_ADDR_TXC:
        if (sr0 & THEJAS32_I2C_SR0_TxC) {
            if (hw->SR1 & THEJAS32_I2C_SR1_NACK) {
                ariesI2cAbort(ch, state, ctx);
                return false;
            }
            ctx->phase = ARIES_I2C_RD_WAIT_RXC;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    case ARIES_I2C_RD_WAIT_RXC:
        if (hw->SR1 & THEJAS32_I2C_SR1_NACK) {
            ariesI2cAbort(ch, state, ctx);
            return false;
        }
        if (sr0 & THEJAS32_I2C_SR0_RxC) {
            for (uint8_t i = 0; i < ctx->chunkLen; i++) {
                if (hw->SR0 & THEJAS32_I2C_SR0_RxFFE) {
                    ariesI2cAbort(ch, state, ctx);
                    return false;
                }
                state->read_p[ctx->offset + i] = thejas32_i2c_read_rxff(ch);
            }
            thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CR), &hw->CR, THEJAS32_I2C_CR_STOP);
            ctx->phase = ARIES_I2C_RD_WAIT_STPS;
            ctx->phaseStartUs = nowUs;
            return true;
        }
        break;

    case ARIES_I2C_RD_WAIT_STPS:
        if (sr0 & THEJAS32_I2C_SR0_STPS) {
            ctx->offset = (uint8_t)(ctx->offset + ctx->chunkLen);
            if (ctx->offset < state->bytes) {
                return ariesI2cStartBurst(ch, state, ctx);
            }
            state->busy = false;
            state->error = false;
            ctx->phase = ARIES_I2C_IDLE;
            return false;
        }
        break;

    default:
        break;
    }

    return false;
}

// Advance active non-blocking FSM without spinning; stops as soon as hardware is waiting
bool ariesI2cPoll(i2cDevice_e device)
{
    if (!ariesI2cIsValidDevice(device)) {
        return false;
    }

    i2cState_t *state = &i2cDevice[device].state;
    ariesI2cCtx_t *ctx = &ariesI2cCtx[device];
    if (!state->busy) {
        return false;
    }

    const uint8_t ch = ariesI2cBusChannel(device);
    for (int stepGuard = 0; stepGuard < 16 && state->busy; stepGuard++) {
        const timeUs_t nowUs = micros();
        const bool progressed = (ctx->phase <= ARIES_I2C_WR_WAIT_STPS)
            ? ariesI2cStepWritePhase(ch, state, ctx, nowUs)
            : ariesI2cStepReadPhase(ch, state, ctx, nowUs);

        if (!state->busy) {
            break;
        }

        if (!progressed) {
            if (cmpTimeUs(nowUs, ctx->phaseStartUs) >= (int32_t)THEJAS32_I2C_STEP_TIMEOUT_US ||
                cmpTimeUs(nowUs, state->transactionStartUs) >= (int32_t)I2C_TIMEOUT_US) {
                ariesI2cAbort(ch, state, ctx);
            }
            break;
        }
    }

    return state->busy;
}

static bool ariesI2cWait(i2cDevice_e device)
{
    if (!ariesI2cIsValidDevice(device)) {
        return false;
    }
    i2cState_t *state = &i2cDevice[device].state;

    while (ariesI2cPoll(device)) {
        if (cmpTimeUs(micros(), state->transactionStartUs) >= (int32_t)I2C_TIMEOUT_US) {
            ariesI2cAbort(ariesI2cBusChannel(device), state, &ariesI2cCtx[device]);
            return false;
        }
    }

    return !state->error;
}

void i2cPinConfigure(const struct i2cConfig_s *i2cConfig)
{
    if (!i2cConfig) {
        return;
    }

    for (int devIdx = 0; devIdx < I2CDEV_COUNT; devIdx++) {
        const i2cHardware_t *hw = &i2cHardware[devIdx];
        i2cDevice_t *dev = &i2cDevice[devIdx];
        const ioTag_t cfgScl = i2cConfig[devIdx].ioTagScl;
        const ioTag_t cfgSda = i2cConfig[devIdx].ioTagSda;

        if (!cfgScl || !cfgSda) {
            continue;
        }

        bool sclMatch = false;
        bool sdaMatch = false;
        for (int pIdx = 0; pIdx < I2C_PIN_SEL_MAX; pIdx++) {
            if (hw->sclPins[pIdx].ioTag == cfgScl) {
                dev->scl = IOGetByTag(cfgScl);
                sclMatch = true;
            }
            if (hw->sdaPins[pIdx].ioTag == cfgSda) {
                dev->sda = IOGetByTag(cfgSda);
                sdaMatch = true;
            }
        }

        if (sclMatch && sdaMatch) {
            dev->hardware = hw;
            dev->reg = hw->reg;
            dev->pullUp = i2cConfig[devIdx].pullUp;
            dev->clockSpeed = i2cConfig[devIdx].clockSpeed;
        }
    }
}

void i2cInit(i2cDevice_e device)
{
    if (!ariesI2cIsValidDevice(device)) {
        return;
    }

    i2cDevice_t *dev = &i2cDevice[device];
    if (!dev->reg && i2cHardware[device].reg) {
        dev->hardware = &i2cHardware[device];
        dev->reg = i2cHardware[device].reg;
    }

    const uint8_t ch = ariesI2cBusChannel(device);
    thejas32_i2c_t *hw = &THEJAS32_I2C(ch);

    // Clamp clock speed safely to <= 400 kHz so fast-mode sensors (LIS3MDL, ADS1015) aren't overclocked
    uint16_t clkKhz = dev->clockSpeed ? dev->clockSpeed : THEJAS32_I2C_MAX_CLK_KHZ;
    if (clkKhz < 100U) {
        clkKhz = 100U;
    } else if (clkKhz > THEJAS32_I2C_MAX_CLK_KHZ) {
        clkKhz = THEJAS32_I2C_MAX_CLK_KHZ;
    }
    dev->clockSpeed = clkKhz;

    const uint32_t sysClk = SystemCoreClock ? SystemCoreClock : 100000000UL;
    const uint32_t i2cHz = (uint32_t)clkKhz * 1000UL;
    const uint16_t halfPeriod = (uint16_t)(sysClk / (2UL * i2cHz));
    const uint16_t quarterPeriod = (uint16_t)(sysClk / (4UL * i2cHz));

    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, IER),   &hw->IER,   0x00U);
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, TXCLR), &hw->TXCLR, 0xFFU);
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CHL),   &hw->CHL,   (uint8_t)(halfPeriod & 0xFFU));
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CHH),   &hw->CHH,   (uint8_t)((halfPeriod >> 8) & 0xFFU));
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CHHL),  &hw->CHHL,  (uint8_t)(quarterPeriod & 0xFFU));
    thejas32_i2c_write_reg(ch, offsetof(thejas32_i2c_t, CHHH),  &hw->CHHH,  (uint8_t)((quarterPeriod >> 8) & 0xFFU));

    memset(&dev->state, 0, sizeof(dev->state));
    memset(&ariesI2cCtx[device], 0, sizeof(ariesI2cCtx[device]));
    ariesI2cCtx[device].initialized = true;
}

bool i2cWriteBuffer(i2cDevice_e device, uint8_t addr_, uint8_t reg_, uint8_t len_, uint8_t *data)
{
    if (!ariesI2cIsValidDevice(device) || len_ > (THEJAS32_I2C_FIFO_SIZE - 2U) || (len_ > 0U && !data)) {
        return false;
    }

    i2cDevice_t *dev = &i2cDevice[device];
    ariesI2cCtx_t *ctx = &ariesI2cCtx[device];
    if (!dev->reg || !ctx->initialized || dev->state.busy) {
        return false;
    }

    i2cState_t *state = &dev->state;
    state->addr = (uint8_t)(addr_ << 1);
    state->reg = reg_;
    state->writing = 1U;
    state->reading = 0U;
    state->bytes = len_;
    state->error = false;
    state->busy = true;
    state->transactionStartUs = micros();

    if (len_ > 0U) {
        memcpy(ctx->txScratch, data, len_);
    }
    state->write_p = ctx->txScratch;
    state->read_p = NULL;
    ctx->offset = 0U;

    const uint8_t ch = ariesI2cBusChannel(device);
    ariesI2cStartBurst(ch, state, ctx);
    ariesI2cPoll(device);
    return true;
}

bool i2cWrite(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t data)
{
    return i2cWriteBuffer(device, addr_, reg, 1U, &data) && ariesI2cWait(device);
}

bool i2cReadBuffer(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t len, uint8_t *buf)
{
    if (!ariesI2cIsValidDevice(device) || len == 0U || !buf) {
        return false;
    }

    i2cDevice_t *dev = &i2cDevice[device];
    ariesI2cCtx_t *ctx = &ariesI2cCtx[device];
    if (!dev->reg || !ctx->initialized || dev->state.busy) {
        return false;
    }

    i2cState_t *state = &dev->state;
    state->addr = (uint8_t)(addr_ << 1);
    state->reg = reg;
    state->writing = 0U;
    state->reading = 1U;
    state->bytes = len;
    state->error = false;
    state->busy = true;
    state->transactionStartUs = micros();
    state->read_p = buf;
    state->write_p = buf;
    ctx->offset = 0U;

    const uint8_t ch = ariesI2cBusChannel(device);
    ariesI2cStartBurst(ch, state, ctx);
    ariesI2cPoll(device);
    return true;
}

bool i2cRead(i2cDevice_e device, uint8_t addr_, uint8_t reg, uint8_t len, uint8_t *buf)
{
    return i2cReadBuffer(device, addr_, reg, len, buf) && ariesI2cWait(device);
}

bool i2cBusy(i2cDevice_e device, bool *error)
{
    if (!ariesI2cIsValidDevice(device)) {
        if (error) {
            *error = false;
        }
        return false;
    }

    ariesI2cPoll(device);
    i2cState_t *state = &i2cDevice[device].state;
    if (error) {
        *error = state->error;
    }
    return state->busy;
}

uint16_t i2cGetErrorCounter(void)
{
    return i2cErrorCount;
}

#endif // USE_I2C
