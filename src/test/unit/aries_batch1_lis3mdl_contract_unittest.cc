/*
 * Batch 1 TDD Step 1 — LIS3MDL + REAL bus_i2c_busdev.c + REAL bus_i2c_aries.c contract tests.
 *
 * Audit IDs covered:
 *   - GNSS-MAG-04 (characterization): retained MAG_IST8310 in a LIS3MDL-only build cannot fall back
 *   - GNSS-MAG-07 (defect contract — EXPECTED RED on unmodified code): lis3mdlInit() ignores all
 *     five busWriteRegister() return values and unconditionally returns true, leaving SENSOR_MAG set.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "common/axis.h"
#include "common/maths.h"
#include "common/sensor_alignment.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/compass/compass.h"
#include "drivers/compass/compass_lis3mdl.h"
#include "drivers/io.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "io/beeper.h"
#include "pg/bus_i2c.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "platform/i2c_aries.h"
#include "sensors/compass.h"
#include "sensors/sensors.h"
#include "aries_host_mmio.h"

uint8_t detectedSensors[SENSOR_INDEX_COUNT];
void ledSet(int, bool) {}
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void schedulerIgnoreTaskExecTime(void) {}
void schedulerIgnoreTaskStateTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
void schedulerSetNextStateTime(timeDelta_t) {}
void saveConfigAndNotify(void) {}
bool spiSetBusInstance(extDevice_t *, uint32_t) { return false; }
bool spiWriteRegRB(const extDevice_t *, uint8_t, uint8_t) { return false; }
bool spiReadRegMskBufRB(const extDevice_t *, uint8_t, uint8_t *, uint8_t) { return false; }
void spiBusDeviceRegister(const extDevice_t *) {}
}

namespace {

struct LisSlave {
    uint8_t addr7 = 0x1E;
    uint8_t regs[256] = {};
    uint8_t txFifo[16] = {};
    uint8_t txCount = 0;
    uint8_t rxFifo[16] = {};
    uint8_t rxCount = 0;
    uint8_t rxIdx = 0;
    uint8_t curReg = 0;
    bool hasReg = false;
    uint8_t readLen = 0;
    bool nackAddr = false;
    int failOnWriteNum = 0; // 1-based write burst to NACK
    int writeBurstCount = 0;

    void reset()
    {
        *this = LisSlave{};
        regs[0x0F] = 0x3D; // WHO_AM_I valid
        // Raw sample: X=400, Y=-800, Z=1200 (little-endian) -> /4 => (100, -200, 300)
        regs[0x28] = 0x90; regs[0x29] = 0x01;
        regs[0x2A] = 0xE0; regs[0x2B] = 0xFC;
        regs[0x2C] = 0xB0; regs[0x2D] = 0x04;
    }
};

static LisSlave g_lis;

static void lis_i2c0_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite)
{
    if (busIdx != 0U) {
        return;
    }
    thejas32_i2c_t &hw = thejas32_host_i2c[0];
    if (isWrite) {
        if (regOffset == offsetof(thejas32_i2c_t, TXCLR)) {
            g_lis.txCount = 0;
            hw.SR0 &= ~0x04U;
            hw.SR0 |= (0x08U | 0x10U);
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & 0x01U) {
                hw.SR0 &= ~(0x02U | 0x80U);
                hw.SR0 |= 0x01U;
                g_lis.readLen = static_cast<uint8_t>((value >> 2) & 0x1FU);
                g_lis.txCount = 0;
            } else if (value & 0x02U) {
                hw.SR0 &= ~0x01U;
                hw.SR0 |= 0x02U;
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (g_lis.txCount < 16U) {
                g_lis.txFifo[g_lis.txCount++] = value;
            }
            hw.SR0 &= ~0x08U;
            const uint8_t addr7 = static_cast<uint8_t>(g_lis.txFifo[0] >> 1);
            const bool isRead = (g_lis.txFifo[0] & 0x01U) != 0U;
            const bool addrMatch = (addr7 == g_lis.addr7) && !g_lis.nackAddr;

            if (isRead) {
                hw.SR0 |= 0x10U;
                if (!addrMatch) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                const uint8_t burst = (g_lis.readLen > 16U) ? 16U : g_lis.readLen;
                const uint8_t reg = g_lis.hasReg ? g_lis.curReg : 0U;
                g_lis.rxCount = burst;
                g_lis.rxIdx = 0;
                for (uint8_t i = 0; i < burst; ++i) {
                    const uint8_t idx = (reg & 0x80U) ? static_cast<uint8_t>((reg & 0x7FU) + i) : reg;
                    g_lis.rxFifo[i] = g_lis.regs[idx];
                }
                hw.SR0 &= ~0x40U;
                hw.SR0 |= 0x80U;
                if (burst > 0U) {
                    hw.RxFF = g_lis.rxFifo[0];
                }
            } else {
                hw.SR0 |= (0x10U | 0x08U);
                if (g_lis.txCount == 1U) {
                    g_lis.writeBurstCount++;
                }
                const bool injectWriteNack =
                    (g_lis.failOnWriteNum > 0) && (g_lis.writeBurstCount == g_lis.failOnWriteNum);
                if (!addrMatch || injectWriteNack) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                if (g_lis.txCount >= 2U) {
                    g_lis.curReg = g_lis.txFifo[1];
                    g_lis.hasReg = true;
                    for (uint8_t i = 2U; i < g_lis.txCount; ++i) {
                        g_lis.regs[static_cast<uint8_t>(g_lis.curReg + (i - 2U))] = g_lis.txFifo[i];
                    }
                }
            }
        }
    } else if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
        if (g_lis.rxIdx < g_lis.rxCount) {
            g_lis.rxIdx++;
            if (g_lis.rxIdx < g_lis.rxCount) {
                hw.RxFF = g_lis.rxFifo[g_lis.rxIdx];
            } else {
                hw.SR0 |= (0x40U | 0x02U);
            }
        }
    }
}

class Batch1Lis3mdlRealBusTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        g_lis.reset();
        thejas32_host_set_i2c_hook(lis_i2c0_hook);
        pgResetAll();
        memset(detectedSensors, 0, sizeof(detectedSensors));
        sensorsClear(SENSOR_MAG);
        i2cInit(I2CDEV_0);
        compassConfigMutable()->mag_hardware = MAG_DEFAULT;
        compassConfigMutable()->mag_busType = BUS_TYPE_I2C;
        compassConfigMutable()->mag_i2c_device = I2C_DEV_TO_CFG(I2CDEV_0);
        compassConfigMutable()->mag_i2c_address = 0;
    }

    void TearDown() override
    {
        thejas32_host_set_i2c_hook(nullptr);
    }
};

} // namespace

TEST_F(Batch1Lis3mdlRealBusTest, HealthyDetectInitAndRead_ScalesDiv4AndSetsOdr80)
{
    ASSERT_TRUE(compassInit());
    EXPECT_TRUE(sensors(SENSOR_MAG));
    EXPECT_EQ(detectedSensors[SENSOR_INDEX_MAG], MAG_LIS3MDL);
    EXPECT_EQ(magDev.magOdrHz, 80);

    int16_t xyz[3] = {};
    bool got = false;
    for (int i = 0; i < 10 && !got; ++i) {
        thejas32_host_mcycle_advance(100000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        got = magDev.read(&magDev, xyz);
    }
    ASSERT_TRUE(got);
    EXPECT_EQ(xyz[X], 100);
    EXPECT_EQ(xyz[Y], -200);
    EXPECT_EQ(xyz[Z], 300);
}

TEST_F(Batch1Lis3mdlRealBusTest, WrongWhoAmI_AndNack_FailDetection)
{
    g_lis.regs[0x0F] = 0x00;
    EXPECT_FALSE(compassInit());
    EXPECT_FALSE(sensors(SENSOR_MAG));

    SetUp();
    g_lis.nackAddr = true;
    EXPECT_FALSE(compassInit());
    EXPECT_FALSE(sensors(SENSOR_MAG));
}

TEST_F(Batch1Lis3mdlRealBusTest, CompassDetect_RetainedIst8310InLis3mdlOnlyBuild_DoesNotFallBack)
{
    // Characterizes GNSS-MAG-04: linear switch falls forward only; MAG_IST8310 cannot reach MAG_LIS3MDL.
    compassConfigMutable()->mag_hardware = MAG_IST8310;
    EXPECT_FALSE(compassInit());
    EXPECT_FALSE(sensors(SENSOR_MAG));
}

TEST_F(Batch1Lis3mdlRealBusTest, Defect_GnssMag07_EachOf5ConfigWriteFailures_MustClearSensorMag)
{
    // EXPECTED RED on unmodified code (GNSS-MAG-07):
    // WHO_AM_I succeeds (write burst #1 is reg pointer); config writes are bursts #2..#6.
    // lis3mdlInit() ignores all 5 return values and returns true unconditionally.
    for (int badWrite = 2; badWrite <= 6; ++badWrite) {
        SetUp();
        g_lis.failOnWriteNum = badWrite;
        const bool ok = compassInit();
        EXPECT_FALSE(ok)
            << "GNSS-MAG-07: lis3mdlInit() returned true despite NACK on config write #" << (badWrite - 1);
        EXPECT_FALSE(sensors(SENSOR_MAG))
            << "GNSS-MAG-07: SENSOR_MAG left enabled despite NACK on config write #" << (badWrite - 1);
    }
}

TEST_F(Batch1Lis3mdlRealBusTest, SingleReadNack_ResetsPendingFlagAndRecoversNextHealthyCycle)
{
    ASSERT_TRUE(compassInit());
    int16_t xyz[3] = {};

    // First verify a healthy read succeeds.
    ASSERT_FALSE(magDev.read(&magDev, xyz));
    bool got = false;
    for (int i = 0; i < 12 && !got; ++i) {
        thejas32_host_mcycle_advance(100000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        got = magDev.read(&magDev, xyz);
    }
    ASSERT_TRUE(got);

    // Inject a read-phase NACK: the cycle must return false and reset lis3mdlPendingRead.
    g_lis.nackAddr = true;
    ASSERT_FALSE(magDev.read(&magDev, xyz));
    bool nackedGot = false;
    for (int i = 0; i < 6; ++i) {
        thejas32_host_mcycle_advance(100000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        if (magDev.read(&magDev, xyz)) {
            nackedGot = true;
        }
    }
    EXPECT_FALSE(nackedGot);

    // Restore ACK: unlike IST8310, LIS3MDL must recover cleanly on the next healthy cycle.
    g_lis.nackAddr = false;
    got = false;
    for (int i = 0; i < 12 && !got; ++i) {
        thejas32_host_mcycle_advance(100000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        got = magDev.read(&magDev, xyz);
    }
    EXPECT_TRUE(got);
    EXPECT_EQ(xyz[X], 100);
    EXPECT_EQ(xyz[Y], -200);
    EXPECT_EQ(xyz[Z], 300);
}

TEST_F(Batch1Lis3mdlRealBusTest, RetainedNonzeroBias_SatisfiesCalibrationFlagOnSwappedChip)
{
    // Characterizes GNSS-MAG-04: stale nonzero magZero looks calibrated even after swapping chips.
    ASSERT_TRUE(compassInit());
    compassConfigMutable()->magZero.raw[X] = 5;
    EXPECT_TRUE(compassIsCalibrationComplete());
}
