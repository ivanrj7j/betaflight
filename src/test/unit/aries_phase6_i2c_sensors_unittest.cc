/*
 * Test Suite: Optimization Phase 6 — Non-Blocking I2C (_REG8), ADS1015 U9 Battery V/I (I2C2),
 *             BMP388 Barometer (Provisional) & LIS3MDL Compass (Provisional) on I2C0.
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz)
 *
 * Citations & Evaluations:
 *   - knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md (Phase 6)
 *   - knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md
 *   - knowledgebase/optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md
 *   - knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md (Gaps 4 & 5: PENDING CONFIRMATION)
 *   - lib/vega-bsp/cores/arduino/Wire8.h & Wire8.cpp & wiring_analog.cpp (ADS1015)
 *   - lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Step 1: Living Documentation.
 *   Written prior to implementing src/platform/ARIES/bus_i2c_aries.c, adc_aries.c, and target.h updates.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    #include "../main/platform.h"
    #include "build/debug.h"
    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/sensor_alignment.h"
    #include "config/config.h"
    #include "config/feature.h"
    #include "drivers/adc.h"
    #include "drivers/barometer/barometer.h"
    #include "drivers/barometer/barometer_bmp388.h"
    #include "drivers/bus.h"
    #include "drivers/bus_i2c.h"
    #include "drivers/bus_i2c_busdev.h"
    #include "drivers/bus_i2c_impl.h"
    #include "drivers/compass/compass.h"
    #include "drivers/compass/compass_lis3mdl.h"
    #include "drivers/io.h"
    #include "drivers/io_impl.h"
    #include "drivers/sensor.h"
    #include "drivers/sound_beeper.h"
    #include "drivers/system.h"
    #include "drivers/time.h"
    #include "fc/runtime_config.h"
    #include "io/beeper.h"
    #include "pg/adc.h"
    #include "pg/bus_i2c.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/pilot.h"
    #include "sensors/adcinternal.h"
    #include "sensors/barometer.h"
    #include "sensors/battery.h"
    #include "sensors/compass.h"
    #include "sensors/current.h"
    #include "sensors/sensors.h"
    #include "sensors/voltage.h"
    #include "platform/ARIES/include/platform/bsp_thejas32.h"
    #include "platform/ARIES/include/platform/adc_aries.h"
    #include "platform/ARIES/include/platform/i2c_aries.h"
    #include "aries_host_mmio.h"

    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);

    uint8_t detectedSensors[SENSOR_INDEX_COUNT];

    // Minimal host mocks for symbols outside Phase 6 unit scope
    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void schedulerIgnoreTaskExecTime(void) {}
    void schedulerIgnoreTaskStateTime(void) {}
    void schedulerIgnoreTaskExecRate(void) {}
    void schedulerSetNextStateTime(timeDelta_t) {}
    void ledSet(int, bool) {}
    bool isEepromWriteInProgress(void) { return false; }
    void changePidProfileFromCellCount(uint8_t) {}
    bool mixerIsOutputSaturated(int, float) { return false; }
    float getMotorMixRange(void) { return 0.0f; }
    bool isMotorProtocolEnabled(void) { return true; }
    void EXTIHandlerInit(extiCallbackRec_t *, extiHandlerCallback *) {}
    void EXTIConfig(IO_t, extiCallbackRec_t *, int, ioConfig_t, extiTrigger_t) {}
    void EXTIEnable(IO_t) {}
    bool spiSetBusInstance(extDevice_t *, uint32_t) { return false; }
    bool spiWriteRegRB(const extDevice_t *, uint8_t, uint8_t) { return false; }
    bool spiReadRegMskBufRB(const extDevice_t *, uint8_t, uint8_t *, uint8_t) { return false; }
    void spiBusDeviceRegister(const extDevice_t *) {}
    void saveConfigAndNotify(void) {}
    int calculateThrottleStatus(void) { return 0; }
    float mixerGetThrottle(void) { return 0.0f; }
    int16_t gyroGetFilteredDownsampled(int) { return 0; }
    void mpuResetGyro(void) {}
}

// =============================================================================
// Virtual THEJAS32 _REG8 I2C Controller + Multi-Device Bus Model (I2C0 + I2C2)
// Matches Wire8.cpp / i2c.c register protocol & 16-byte hardware TX/RX FIFOs.
// =============================================================================
namespace {

struct VirtualI2cSlave {
    uint8_t addr7 = 0;
    uint8_t regs[256] = {};
    bool nackAddr = false;
    bool autoIncrement = true;
};

struct VirtualI2cBusSim {
    bool enabled = false;
    bool hangStas = false;
    bool hangTxc = false;
    bool hangStps = false;
    uint8_t txFifo[16] = {};
    uint8_t txCount = 0;
    uint8_t rxFifo[16] = {};
    uint8_t rxCount = 0;
    uint8_t rxIdx = 0;
    bool stopPending = false;
    uint8_t readLen = 0;
    uint8_t curRegPtr[128] = {};
    bool hasRegPtr[128] = {};
    VirtualI2cSlave slaves[4];
    int slaveCount = 0;
    uint32_t readBurstCount = 0;
    uint32_t writeBurstCount = 0;

    void reset() {
        enabled = false;
        hangStas = false;
        hangTxc = false;
        hangStps = false;
        txCount = 0;
        rxCount = 0;
        rxIdx = 0;
        stopPending = false;
        readLen = 0;
        memset(curRegPtr, 0, sizeof(curRegPtr));
        memset(hasRegPtr, 0, sizeof(hasRegPtr));
        for (int i = 0; i < 4; i++) {
            slaves[i] = VirtualI2cSlave{};
        }
        slaveCount = 0;
        readBurstCount = 0;
        writeBurstCount = 0;
    }

    VirtualI2cSlave *findSlave(uint8_t addr7) {
        for (int i = 0; i < slaveCount; i++) {
            if (slaves[i].addr7 == addr7) {
                return &slaves[i];
            }
        }
        return nullptr;
    }
};

static VirtualI2cBusSim g_i2cSim[3];

static void sim_i2c_mmio_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite)
{
    if (busIdx >= 3U || !g_i2cSim[busIdx].enabled) {
        return;
    }
    VirtualI2cBusSim &sim = g_i2cSim[busIdx];
    thejas32_i2c_t &hw = thejas32_host_i2c[busIdx];

    if (isWrite) {
        if (regOffset == offsetof(thejas32_i2c_t, TXCLR)) {
            sim.txCount = 0;
            hw.SR0 &= ~(0x04U); // clear TxFFF
            hw.SR0 |= (0x08U | 0x10U); // TxFFE | TxC
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & 0x01U) { // START
                hw.SR0 &= ~(0x02U | 0x80U); // clear STPS, RxC
                if (!sim.hangStas) {
                    hw.SR0 |= 0x01U; // STAS
                }
                sim.readLen = (uint8_t)((value >> 2) & 0x1FU);
                sim.txCount = 0;
            } else if (value & 0x02U) { // STOP
                hw.SR0 &= ~0x01U;
                if (!sim.hangStps) {
                    hw.SR0 |= 0x02U; // STPS
                }
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (sim.txCount < 16U) {
                sim.txFifo[sim.txCount++] = value;
            }
            if (sim.txCount >= 16U) {
                hw.SR0 |= 0x04U; // TxFFF
            }
            hw.SR0 &= ~0x08U; // clear TxFFE

            const uint8_t addr7 = (uint8_t)(sim.txFifo[0] >> 1);
            const bool isRead = (sim.txFifo[0] & 0x01U) != 0U;
            VirtualI2cSlave *slave = sim.findSlave(addr7);

            if (isRead) {
                sim.readBurstCount++;
                if (!sim.hangTxc) {
                    hw.SR0 |= 0x10U; // TxC
                }
                if (!slave || slave->nackAddr) {
                    hw.SR1 |= 0x01U; // NACK
                    hw.SR0 |= 0x02U; // STPS on NACK
                    return;
                }
                hw.SR1 &= ~0x01U;
                const uint8_t burst = (sim.readLen > 16U) ? 16U : sim.readLen;
                uint8_t reg = sim.hasRegPtr[addr7] ? sim.curRegPtr[addr7] : 0U;
                sim.rxCount = burst;
                sim.rxIdx = 0;
                for (uint8_t i = 0; i < burst; i++) {
                    const bool inc = slave->autoIncrement || ((reg & 0x80U) != 0U);
                    const uint8_t idx = inc ? (uint8_t)((reg & 0x7FU) + i) : reg;
                    sim.rxFifo[i] = slave->regs[(slave->autoIncrement && ((reg & 0x80U) == 0U)) ? (uint8_t)(reg + i) : idx];
                }
                if (slave->autoIncrement || ((reg & 0x80U) != 0U)) {
                    sim.curRegPtr[addr7] = (uint8_t)(reg + burst);
                }
                hw.SR0 &= ~0x40U; // RxFFE = 0 (data ready)
                hw.SR0 |= 0x80U;  // RxC
                if (burst > 0U) {
                    hw.RxFF = sim.rxFifo[0];
                }
            } else {
                // Write phase: addr byte + reg [+ data]; count 1 burst per START-write header byte
                if (sim.txCount == 1U) {
                    sim.writeBurstCount++;
                }
                if (!sim.hangTxc) {
                    hw.SR0 |= 0x10U; // TxC
                }
                hw.SR0 |= 0x08U; // TxFFE
                if (!slave || slave->nackAddr) {
                    hw.SR1 |= 0x01U; // NACK
                    hw.SR0 |= 0x02U; // STPS on NACK
                    return;
                }
                hw.SR1 &= ~0x01U;
                if (sim.txCount >= 2U) {
                    const uint8_t reg = sim.txFifo[1];
                    sim.curRegPtr[addr7] = reg;
                    sim.hasRegPtr[addr7] = true;
                    for (uint8_t i = 2U; i < sim.txCount; i++) {
                        slave->regs[(uint8_t)(reg + (i - 2U))] = sim.txFifo[i];
                    }
                }
            }
            return;
        }
    } else {
        if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
            if (sim.rxIdx < sim.rxCount) {
                sim.rxIdx++;
                if (sim.rxIdx < sim.rxCount) {
                    hw.RxFF = sim.rxFifo[sim.rxIdx];
                } else {
                    hw.SR0 |= 0x40U; // RxFFE
                    if (!sim.hangStps) {
                        hw.SR0 |= 0x02U; // STPS after full read burst
                    }
                }
            }
        }
    }
}

static bool p6_read_repo_text(const char *relPath, std::string *out)
{
    static const char *const prefixes[] = { "../../", "../", "./", "../../../" };
    for (const char *pfx : prefixes) {
        std::string full = std::string(pfx) + relPath;
        FILE *f = fopen(full.c_str(), "rb");
        if (f) {
            char buf[4096];
            out->clear();
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
                out->append(buf, n);
            }
            fclose(f);
            return true;
        }
    }
    return false;
}

class AriesPhase6I2cSensorsTest : public ::testing::Test {
protected:
    void SetUp() override {
        thejas32_host_reset_all();
        for (int i = 0; i < 3; i++) {
            g_i2cSim[i].reset();
            thejas32_host_i2c[i].SR0 = 0x18U | 0x40U | 0x02U; // TxC | TxFFE | RxFFE | STPS idle
            thejas32_host_i2c[i].SR1 = 0x00U;
        }
        thejas32_host_set_i2c_hook(sim_i2c_mmio_hook);
        pgResetAll();
        IOInitGlobal();
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        memset(detectedSensors, 0, sizeof(detectedSensors));
        thejas32_host_mcycle_set(1000000ULL);
    }

    void TearDown() override {
        thejas32_host_set_i2c_hook(nullptr);
    }
};

// =============================================================================
// TEST 01: Hardware _REG8 Register Map (0x00..0x0A), Exact Offsets & No Timer 0 Collision
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test01_BspThejas32_Reg8StructLayoutAndBusBaseAddresses)
{
    EXPECT_EQ(sizeof(thejas32_i2c_t), 11U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, CR),    0x00U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, SR0),   0x01U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, SR1),   0x02U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, IER),   0x03U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, TxFF),  0x04U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, RxFF),  0x05U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, CHL),   0x06U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, CHH),   0x07U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, CHHL),  0x08U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, CHHH),  0x09U);
    EXPECT_EQ(offsetof(thejas32_i2c_t, TXCLR), 0x0AU);

    EXPECT_EQ(THEJAS32_I2C0_BASE, 0x10000800UL);
    EXPECT_EQ(THEJAS32_I2C1_BASE, 0x10000900UL);
    EXPECT_EQ(THEJAS32_I2C2_BASE, 0x10001000UL);
    EXPECT_EQ(THEJAS32_ADC_BASE,  THEJAS32_I2C2_BASE);
    EXPECT_NE(THEJAS32_I2C2_BASE, THEJAS32_TIMER_BASE); // Never touch Timer 0 @ 0x10000A00

    EXPECT_EQ((int)I2CDEV_0, 0);
    EXPECT_EQ((int)I2CDEV_1, 1);
    EXPECT_EQ((int)I2CDEV_2, 2);
}

// =============================================================================
// TEST 02: Virtual Port B Pin Binding (PB6..PB11), Free GPIO Isolation & Clock Clamp <= 400 kHz
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test02_I2cPinConfigureAndClockDividers_Clamp400kHzAndProtectGpio)
{
    // Deliberately request 800 kHz to prove silicon fast-mode 400 kHz clamp protects LIS3MDL/ADS1015
    i2cConfigMutable(0)->clockSpeed = 800;
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_0);
    i2cInit(I2CDEV_2);

    // Virtual Port B dedicated SoC pads must NOT claim PA16..PA31 GPIO lines
    EXPECT_EQ(IOGetByTag(IO_TAG(PB6)), IO_NONE);
    EXPECT_EQ(IOGetByTag(IO_TAG(PB7)), IO_NONE);
    EXPECT_EQ(IOGetByTag(IO_TAG(PB10)), IO_NONE);
    EXPECT_EQ(IOGetByTag(IO_TAG(PB11)), IO_NONE);
    EXPECT_EQ(ioRecs[16].owner, OWNER_FREE);
    EXPECT_EQ(ioRecs[31].owner, OWNER_FREE);

    // 100 MHz / (2 * 400 kHz) = 125; 100 MHz / (4 * 400 kHz) = 62
    const uint16_t ch0 = (uint16_t)thejas32_host_i2c[0].CHL | ((uint16_t)thejas32_host_i2c[0].CHH << 8);
    const uint16_t chh0 = (uint16_t)thejas32_host_i2c[0].CHHL | ((uint16_t)thejas32_host_i2c[0].CHHH << 8);
    EXPECT_EQ(ch0, 125U);
    EXPECT_EQ(chh0, 62U);
    EXPECT_EQ(thejas32_host_i2c[0].IER, 0U);

    const uint16_t ch2 = (uint16_t)thejas32_host_i2c[2].CHL | ((uint16_t)thejas32_host_i2c[2].CHH << 8);
    EXPECT_EQ(ch2, 125U);
}

// =============================================================================
// TEST 03: Non-Blocking i2cWriteBuffer State Machine (Zero Busy-Wait & Contention Rejection)
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test03_NonBlockingWriteFsm_StepByStepNoSpinAndContentionGuard)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_2);

    // Hold controller manual (simulator disabled) so flags advance purely when we step them
    g_i2cSim[2].enabled = false;
    thejas32_host_i2c[2].SR0 = 0x18U; // TxFFE | TxC ready
    thejas32_host_i2c[2].SR1 = 0x00U;

    uint8_t payload[2] = { 0xC2U, 0xE3U };
    EXPECT_TRUE(i2cWriteBuffer(I2CDEV_2, 0x48U, 0x01U, 2U, payload));

    bool err = true;
    EXPECT_TRUE(i2cBusy(I2CDEV_2, &err));
    EXPECT_FALSE(err);

    // Concurrent write or read on busy bus must reject cleanly without corrupting state
    uint8_t dummy[2] = {0};
    EXPECT_FALSE(i2cWriteBuffer(I2CDEV_2, 0x48U, 0x01U, 1U, dummy));
    EXPECT_FALSE(i2cReadBuffer(I2CDEV_2, 0x48U, 0x00U, 2U, dummy));

    // Poll 1: STAS not yet set -> stays busy, CR should have START=0x01
    EXPECT_EQ(thejas32_host_i2c[2].CR, 0x01U);
    EXPECT_TRUE(i2cBusy(I2CDEV_2, &err));

    // Hardware asserts STAS -> loads TxFF with addr|W, reg, payload[0..1]
    thejas32_host_i2c[2].SR0 = 0x01U; // STAS only, TxC not yet complete
    EXPECT_TRUE(i2cBusy(I2CDEV_2, &err));

    // Hardware finishes TxC -> issues STOP (0x02) and stays busy until STPS
    thejas32_host_i2c[2].SR0 = 0x10U; // TxC
    EXPECT_TRUE(i2cBusy(I2CDEV_2, &err));
    EXPECT_EQ(thejas32_host_i2c[2].CR, 0x02U);

    // Hardware asserts STPS -> completes cleanly with zero error
    thejas32_host_i2c[2].SR0 = 0x18U | 0x02U;
    EXPECT_FALSE(i2cBusy(I2CDEV_2, &err));
    EXPECT_FALSE(err);
}

// =============================================================================
// TEST 04: Async i2cReadBuffer + >16-Byte Hardware RX FIFO Chunking (BMP388 21-Byte NVM)
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test04_MultiBurstReadChunking_21BytePayloadOver16ByteRxFifo)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_0);

    g_i2cSim[0].enabled = true;
    g_i2cSim[0].slaveCount = 1;
    g_i2cSim[0].slaves[0].addr7 = 0x76U;
    uint8_t expected[21];
    for (uint8_t i = 0; i < 21U; i++) {
        expected[i] = (uint8_t)(0xA0U + i);
        g_i2cSim[0].slaves[0].regs[0x31U + i] = expected[i];
    }

    uint8_t rx[21] = {};
    ASSERT_TRUE(i2cRead(I2CDEV_0, 0x76U, 0x31U, sizeof(rx), rx));
    EXPECT_EQ(memcmp(rx, expected, sizeof(expected)), 0);
    // Must execute >= 2 bursts because hardware RX FIFO is capped at 16 bytes
    EXPECT_GE(g_i2cSim[0].readBurstCount, 2U);
}

// =============================================================================
// TEST 05: Bare Bench Failure Safety — Address NACK & Floating Bus Bounded Timeout
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test05_NackAndFloatingBusTimeout_BoundedRecoveryZeroHang)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_0);

    const uint16_t initialErrs = i2cGetErrorCounter();

    // Case A: Unpopulated address 0x76 -> slave NACK -> immediate false + error count++
    g_i2cSim[0].enabled = true;
    g_i2cSim[0].slaveCount = 0;
    uint8_t byteVal = 0xFFU;
    EXPECT_FALSE(i2cRead(I2CDEV_0, 0x76U, 0x00U, 1U, &byteVal));
    EXPECT_EQ(i2cGetErrorCounter(), initialErrs + 1U);

    bool err = false;
    EXPECT_FALSE(i2cBusy(I2CDEV_0, &err));
    EXPECT_TRUE(err);

    // Case B: Floating SDA/SCL bus never asserts STAS -> step timeout aborts cleanly
    g_i2cSim[0].enabled = false;
    thejas32_host_i2c[0].SR0 = 0x18U; // ready to start
    thejas32_host_i2c[0].SR1 = 0x00U;
    uint8_t buf[2] = {};
    ASSERT_TRUE(i2cReadBuffer(I2CDEV_0, 0x1EU, 0x0FU, 1U, buf));
    EXPECT_TRUE(i2cBusy(I2CDEV_0, &err));
    // First step issues CR=0x01; hold STAS=0 and advance clock past 2,500 us step timeout
    thejas32_host_i2c[0].SR0 = 0x00U;
    thejas32_host_mcycle_advance(100ULL * 3000ULL); // +3,000 us @ 100 MHz
    EXPECT_FALSE(i2cBusy(I2CDEV_0, &err));
    EXPECT_TRUE(err);
    EXPECT_EQ(thejas32_host_i2c[0].CR, 0x02U); // STOP issued cleanly on timeout
    EXPECT_GE(i2cGetErrorCounter(), initialErrs + 2U);
}

// =============================================================================
// TEST 06: Split-Tick ADS1015 (U9 @ 0x48 on I2C2), Scaling, Clamping & NACK Backoff
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test06_Ads1015SplitTickAdc_ScalingNegativeClampAndBatteryFlow)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_2);

    g_i2cSim[2].enabled = true;
    g_i2cSim[2].slaveCount = 1;
    VirtualI2cSlave &u9 = g_i2cSim[2].slaves[0];
    u9.addr7 = 0x48U;

    adcInit(adcConfig());

    // Step 1: Start AIN0 (ADC_BATTERY) -> seed 3S ~12.60V on 11:1 divider: 1.145V -> 573 raw counts (0x23D0)
    u9.regs[0x00U] = 0x23U;
    u9.regs[0x01U] = 0xD0U;
    timeUs_t t = 100000U;
    ariesAdcUpdate(t); // Kicks config write AIN0 (0xC2E3 or 0xC2C3)
    const uint16_t cfgWritten = ((uint16_t)u9.regs[0x01U] << 8) | u9.regs[0x02U];
    // Note: in our sim, write reg 0x01 stores data[0] in regs[1], data[1] in regs[2]
    EXPECT_EQ(cfgWritten, 0xC3C3U); // OS_SINGLE | MUX_0 | PGA_4.096 | MODE_SINGLE | DR_3300 | CQUE_NONE

    // Restore conversion register after sim wrote config to reg 1/2
    u9.regs[0x00U] = 0x23U; // 0x23D0 >> 4 = 0x023D = 573 (573*2mV = 1.146V -> ~1422 scaled 12b)
    u9.regs[0x01U] = 0xD0U;

    t += 2000U;
    thejas32_host_mcycle_advance(100ULL * 2000ULL);
    ariesAdcUpdate(t); // Starts I2C2 Read reg 0x00

    t += 2000U;
    thejas32_host_mcycle_advance(100ULL * 2000ULL);
    ariesAdcUpdate(t); // Latches AIN0 sample & kicks AIN1

    const uint16_t vbatRaw = adcGetValue(ADC_BATTERY);
    EXPECT_NEAR((double)vbatRaw, 1422.0, 3.0);

    // Negative signed noise (0xFFF0 -> -1) must clamp to 0 cleanly; 3.3V+ (1650..2000) must clamp to 4095
    u9.regs[0x00U] = 0xFFU;
    u9.regs[0x01U] = 0xF0U;
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Read AIN1
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Latch AIN1
    EXPECT_EQ(adcGetValue(ADC_CURRENT), 0U);

    // Feed 3.300V full-scale (raw12 = 1650 -> 0x6720) to AIN0 next cycle
    u9.regs[0x00U] = 0x67U;
    u9.regs[0x01U] = 0x20U;
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Read AIN0
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Latch AIN0
    EXPECT_EQ(adcGetValue(ADC_BATTERY), 4095U);

    // Faulty U9 NACK enters backoff instead of thrashing I2C2 every tick
    u9.nackAddr = true;
    const uint32_t writesBefore = g_i2cSim[2].writeBurstCount;
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Kicks Write -> NACK
    t += 2000U; thejas32_host_mcycle_advance(100ULL * 2000ULL); ariesAdcUpdate(t); // Sees NACK -> enters backoff
    const uint32_t writesAfterNack = g_i2cSim[2].writeBurstCount;
    EXPECT_EQ(writesAfterNack, writesBefore + 1U);
    t += 10000U; thejas32_host_mcycle_advance(100ULL * 10000ULL); ariesAdcUpdate(t); // Inside 50 ms backoff -> no bus traffic
    EXPECT_EQ(g_i2cSim[2].writeBurstCount, writesAfterNack);
}

// =============================================================================
// TEST 07: Real Upstream BMP388 Driver Over ARIES I2C0 (Provisional Selection)
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test07_Bmp388ProvisionalBaro_ProbeCalibStaggeredReadAndAbsentSafety)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_0);

    // Bare bench case: no BMP388 wired -> baroInit() aborts cleanly without hanging boot
    g_i2cSim[0].enabled = true;
    g_i2cSim[0].slaveCount = 0;
    baroInit();
    EXPECT_FALSE(isBaroReady());
    EXPECT_FALSE(sensors(SENSOR_BARO));

    // Attach simulated BMP388 (CHIP_ID = 0x50 @ 0x76) with valid Bosch reference NVM coeff & raw pressure/temp
    g_i2cSim[0].slaveCount = 1;
    VirtualI2cSlave &bmp = g_i2cSim[0].slaves[0];
    bmp.addr7 = 0x76U;
    bmp.regs[0x00U] = 0x50U; // CHIP_ID = BMP388

    // Neutral valid BMP3xx NVM trimming block (registers 0x31..0x45 = 21 bytes)
    static const uint8_t sampleCalib[21] = {
        0xF4, 0x6B, 0xE6, 0x4B, 0xF9,       // T1, T2, T3
        0xB6, 0x1A, 0xFA, 0x15, 0x08, 0x01, // P1, P2, P3, P4
        0xE4, 0x20, 0xB8, 0x5E, 0xF0, 0x05, // P5, P6, P7, P8
        0xB9, 0x05, 0x08, 0xF6              // P9, P10, P11
    };
    memcpy(&bmp.regs[0x31U], sampleCalib, sizeof(sampleCalib));
    // Raw frame DATA_0..DATA_5 (0x04..0x09): 24-bit pressure & temp
    bmp.regs[0x04U] = 0x00; bmp.regs[0x05U] = 0x80; bmp.regs[0x06U] = 0x65;
    bmp.regs[0x07U] = 0x00; bmp.regs[0x08U] = 0x40; bmp.regs[0x09U] = 0x80;

    baroInit();
    EXPECT_TRUE(isBaroReady());
    EXPECT_TRUE(sensors(SENSOR_BARO));
    EXPECT_EQ(detectedSensors[SENSOR_INDEX_BARO], BARO_BMP388);
    // OSR reg (0x1C) configured by bmp388Detect
    EXPECT_NE(bmp.regs[0x1CU], 0x00U);

    // Step non-blocking baroUpdate() state machine across staggered calls
    timeUs_t t = 500000U;
    baroUpdate(t); // PRESSURE_START -> kicks PWR_CTRL forced write
    t += 20000U;
    baroUpdate(t); // PRESSURE_READ -> kicks 6-byte async read
    t += 1000U;
    baroUpdate(t); // PRESSURE_SAMPLE -> computes pressure & temperature cleanly
    EXPECT_GT(baro.pressure, 0);
}

// =============================================================================
// TEST 08: Real Upstream LIS3MDL Compass Over ARIES I2C0 (Provisional Selection + PG Fix)
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test08_Lis3mdlProvisionalCompass_PgConfigFixProbeAndAsyncRead)
{
    i2cPinConfigure(i2cConfig(0));
    i2cInit(I2CDEV_0);

    // Upstream Bug Fix Verification: pgResetFn_compassConfig MUST map USE_MAG_LIS3MDL -> BUS_TYPE_I2C on I2CDEV_0
    EXPECT_EQ(compassConfig()->mag_busType, BUS_TYPE_I2C);
    EXPECT_EQ(compassConfig()->mag_i2c_device, I2C_DEV_TO_CFG(I2CDEV_0));

    // Bare bench case: no LIS3MDL wired -> compassInit() returns false cleanly
    g_i2cSim[0].enabled = true;
    g_i2cSim[0].slaveCount = 0;
    EXPECT_FALSE(compassInit());
    EXPECT_FALSE(sensors(SENSOR_MAG));

    // Attach simulated LIS3MDL (WHO_AM_I = 0x3D @ 0x1E); MSb=1 (0x80) required for multi-byte auto-increment!
    g_i2cSim[0].slaveCount = 1;
    VirtualI2cSlave &magSlv = g_i2cSim[0].slaves[0];
    magSlv.addr7 = 0x1EU;
    magSlv.autoIncrement = false; // Force failure if 0x80 MSb bit is missing from OUT_X_L read
    magSlv.regs[0x0FU] = 0x3DU; // WHO_AM_I
    // OUT_X_L..OUT_Z_H (0x28..0x2D): X=+400, Y=-800, Z=+1200 -> /4 gives +100, -200, +300
    magSlv.regs[0x28U] = 0x90U; magSlv.regs[0x29U] = 0x01U; // +400
    magSlv.regs[0x2AU] = 0xE0U; magSlv.regs[0x2BU] = 0xFCU; // -800
    magSlv.regs[0x2CU] = 0xB0U; magSlv.regs[0x2DU] = 0x04U; // +1200

    EXPECT_TRUE(compassInit());
    EXPECT_TRUE(sensors(SENSOR_MAG));
    EXPECT_EQ(detectedSensors[SENSOR_INDEX_MAG], MAG_LIS3MDL);
    EXPECT_EQ(magSlv.regs[0x22U], 0x00U); // Continuous conversion enabled

    // Step 2-tick non-blocking compassUpdate(): tick 1 starts I2C read, tick 2 latches vector
    compassUpdate(100000U);
    compassUpdate(101000U);
    EXPECT_TRUE(mag.isNewMagADCFlag);
    EXPECT_EQ((int)mag.magADC.x, 100);
    EXPECT_EQ((int)mag.magADC.y, -200);
    EXPECT_EQ((int)mag.magADC.z, 300);
}

// =============================================================================
// TEST 09: Target Build Configuration, Provisional Guardrails & Deferred Phase 8 Pruning
// =============================================================================
TEST_F(AriesPhase6I2cSensorsTest, Test09_TargetConfigPhase6FlagsAndSiliconBounds)
{
    std::string targetH, targetMk, ariesMk;
    ASSERT_TRUE(p6_read_repo_text("src/platform/ARIES/target/ARIESV3/target.h", &targetH));
    ASSERT_TRUE(p6_read_repo_text("src/platform/ARIES/target/ARIESV3/target.mk", &targetMk));
    ASSERT_TRUE(p6_read_repo_text("src/platform/ARIES/mk/ARIES.mk", &ariesMk));

    EXPECT_NE(targetH.find("#define USE_I2C"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_I2C_DEVICE_0"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_I2C_DEVICE_2"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_ADC"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_BARO"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_BARO_BMP388"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_MAG"), std::string::npos);
    EXPECT_NE(targetH.find("#define USE_MAG_LIS3MDL"), std::string::npos);

    // Ground truths preserved
    EXPECT_EQ(DEFAULT_PID_PROCESS_DENOM, 8);
    EXPECT_GE(EEPROM_SIZE, 4096);
    EXPECT_LE(I2C0_CLOCKSPEED, 400);
    EXPECT_LE(I2C2_CLOCKSPEED, 400);

    // Sources un-excluded & platform drivers registered
    EXPECT_EQ(targetMk.find("drivers/bus_i2c_busdev.c"), std::string::npos);
    EXPECT_EQ(targetMk.find("sensors/barometer.c"), std::string::npos);
    EXPECT_EQ(targetMk.find("sensors/compass.c"), std::string::npos);
    EXPECT_NE(targetMk.find("flight/position.c"), std::string::npos); // Phase 8 deferred
    EXPECT_NE(ariesMk.find("ARIES/bus_i2c_aries.c"), std::string::npos);
    EXPECT_NE(ariesMk.find("ARIES/adc_aries.c"), std::string::npos);
    EXPECT_EQ(ariesMk.find("drivers/barometer/barometer_bmp388.c"), std::string::npos);
    EXPECT_EQ(ariesMk.find("drivers/compass/compass_lis3mdl.c"), std::string::npos);
}

} // namespace
