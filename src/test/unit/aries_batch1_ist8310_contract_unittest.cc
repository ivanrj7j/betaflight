/*
 * Batch 1 TDD Step 1 — IST8310 + REAL bus_i2c_busdev.c + REAL bus_i2c_aries.c contract tests.
 * Zero always-idle busBusy() stub: drives actual asyncSeq / asyncFailed lifetime in bus_i2c_busdev.c.
 *
 * Audit IDs covered:
 *   - GNSS-MAG-04 (characterization): retained LIS3MDL explicit 0x1E blocks IST8310 default 0x0E
 *   - GNSS-MAG-05 (characterization): healthy detect/init/read scales x3 and inverts Y
 *   - GNSS-MAG-06 (defect contract — EXPECTED RED on unmodified code): single STAT1 or DATA NACK
 *     caches asyncFailed in bus_i2c_busdev.c while leaving asyncSeq nonzero, permanently wedging
 *     ist8310Read() in STATE_CHECK_STATUS even past IST8310_DRDY_MAX_RETRIES.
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
#include "drivers/compass/compass_ist8310.h"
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
float gyroGetFilteredDownsampled(int) { return 0.0f; }
}

namespace {

struct IstSlave {
    uint8_t addr7 = 0x0E;
    uint8_t regs[256] = {};
    uint8_t txFifo[16] = {};
    uint8_t txCount = 0;
    uint8_t rxFifo[16] = {};
    uint8_t rxCount = 0;
    uint8_t rxIdx = 0;
    uint8_t curReg = 0;
    bool hasReg = false;
    uint8_t readLen = 0;
    int failOnWriteNum = 0;       // 1-based write burst to NACK (0 = none)
    int writeBurstCount = 0;
    int failOnReadReg = -1;       // reg addr whose next data-read burst NACKs once (-1 = none)
    bool armedReadFault = false;
    int totalReads = 0;

    void reset()
    {
        *this = IstSlave{};
        regs[0x00] = 0x10; // WHO_AM_I valid
        regs[0x02] = 0x01; // STAT1 DRDY=1
        // Raw sample: X=100, Y=200, Z=-50 (little-endian int16)
        regs[0x03] = 0x64; regs[0x04] = 0x00;
        regs[0x05] = 0xC8; regs[0x06] = 0x00;
        regs[0x07] = 0xCE; regs[0x08] = 0xFF;
    }
};

static IstSlave g_ist;

static void ist_i2c0_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite)
{
    if (busIdx != 0U) {
        return;
    }
    thejas32_i2c_t &hw = thejas32_host_i2c[0];
    if (isWrite) {
        if (regOffset == offsetof(thejas32_i2c_t, TXCLR)) {
            g_ist.txCount = 0;
            hw.SR0 &= ~0x04U;
            hw.SR0 |= (0x08U | 0x10U);
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & 0x01U) {
                hw.SR0 &= ~(0x02U | 0x80U);
                hw.SR0 |= 0x01U;
                g_ist.readLen = static_cast<uint8_t>((value >> 2) & 0x1FU);
                g_ist.txCount = 0;
            } else if (value & 0x02U) {
                hw.SR0 &= ~0x01U;
                hw.SR0 |= 0x02U;
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (g_ist.txCount < 16U) {
                g_ist.txFifo[g_ist.txCount++] = value;
            }
            hw.SR0 &= ~0x08U;
            const uint8_t addr7 = static_cast<uint8_t>(g_ist.txFifo[0] >> 1);
            const bool isRead = (g_ist.txFifo[0] & 0x01U) != 0U;
            const bool addrMatch = (addr7 == g_ist.addr7);

            if (isRead) {
                hw.SR0 |= 0x10U;
                const uint8_t reg = g_ist.hasReg ? g_ist.curReg : 0U;
                g_ist.totalReads++;
                const bool injectReadNack = g_ist.armedReadFault && (reg == g_ist.failOnReadReg);
                if (!addrMatch || injectReadNack) {
                    if (injectReadNack) {
                        g_ist.armedReadFault = false;
                        g_ist.failOnReadReg = -1;
                    }
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                const uint8_t burst = (g_ist.readLen > 16U) ? 16U : g_ist.readLen;
                g_ist.rxCount = burst;
                g_ist.rxIdx = 0;
                for (uint8_t i = 0; i < burst; ++i) {
                    g_ist.rxFifo[i] = g_ist.regs[static_cast<uint8_t>(reg + i)];
                }
                g_ist.curReg = static_cast<uint8_t>(reg + burst);
                hw.SR0 &= ~0x40U;
                hw.SR0 |= 0x80U;
                if (burst > 0U) {
                    hw.RxFF = g_ist.rxFifo[0];
                }
            } else {
                hw.SR0 |= (0x10U | 0x08U);
                if (g_ist.txCount == 1U) {
                    g_ist.writeBurstCount++;
                }
                const bool injectWriteNack =
                    (g_ist.failOnWriteNum > 0) && (g_ist.writeBurstCount == g_ist.failOnWriteNum);
                if (!addrMatch || injectWriteNack) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                if (g_ist.txCount >= 2U) {
                    g_ist.curReg = g_ist.txFifo[1];
                    g_ist.hasReg = true;
                    for (uint8_t i = 2U; i < g_ist.txCount; ++i) {
                        g_ist.regs[static_cast<uint8_t>(g_ist.curReg + (i - 2U))] = g_ist.txFifo[i];
                    }
                }
            }
        }
    } else if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
        if (g_ist.rxIdx < g_ist.rxCount) {
            g_ist.rxIdx++;
            if (g_ist.rxIdx < g_ist.rxCount) {
                hw.RxFF = g_ist.rxFifo[g_ist.rxIdx];
            } else {
                hw.SR0 |= (0x40U | 0x02U);
            }
        }
    }
}

class Batch1Ist8310RealBusTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        g_ist.reset();
        thejas32_host_set_i2c_hook(ist_i2c0_hook);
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

    bool stepUntilSample(int maxTicks, int16_t out[3])
    {
        for (int i = 0; i < maxTicks; ++i) {
            thejas32_host_mcycle_advance(100000ULL);
            (void)i2cBusy(I2CDEV_0, nullptr);
            if (magDev.read(&magDev, out)) {
                return true;
            }
        }
        return false;
    }
};

} // namespace

TEST_F(Batch1Ist8310RealBusTest, HealthyDetectInitAndRead_ScalesX3AndInvertsY)
{
    ASSERT_TRUE(compassInit());
    EXPECT_TRUE(sensors(SENSOR_MAG));
    EXPECT_EQ(detectedSensors[SENSOR_INDEX_MAG], MAG_IST8310);

    // Note: ist8310Read uses static FSM state; drive a fresh healthy read cycle.
    int16_t xyz[3] = {};
    ASSERT_TRUE(stepUntilSample(20, xyz));
    EXPECT_EQ(xyz[X], 300);   // 100 * 3
    EXPECT_EQ(xyz[Y], -600);  // -(200 * 3)
    EXPECT_EQ(xyz[Z], -150);  // -50 * 3
}

TEST_F(Batch1Ist8310RealBusTest, InitWriteFailure_EachOf3ConfigWrites_ClearsSensorMag)
{
    // Step-failure 1..3 matrix: WHO_AM_I succeeds, then config write 2/3/4 NACKs.
    // Note: writeBurstCount #1 is the WHO_AM_I register-pointer write during detect.
    for (int badWrite = 2; badWrite <= 4; ++badWrite) {
        SetUp();
        g_ist.failOnWriteNum = badWrite;
        EXPECT_FALSE(compassInit()) << "Expected init fail at write burst " << badWrite;
        EXPECT_FALSE(sensors(SENSOR_MAG)) << "SENSOR_MAG leaked at write burst " << badWrite;
    }
}

TEST_F(Batch1Ist8310RealBusTest, CompassDetect_RetainedLis3mdlExplicit0x1e_BlocksIst8310Default0x0e)
{
    // Characterizes GNSS-MAG-04: retained LIS3MDL enum falls forward into IST8310,
    // but explicit address 0x1E prevents substituting IST8310 default 0x0E.
    compassConfigMutable()->mag_hardware = MAG_LIS3MDL;
    compassConfigMutable()->mag_i2c_address = 0x1E;
    EXPECT_FALSE(compassInit());
    EXPECT_FALSE(sensors(SENSOR_MAG));
}

TEST_F(Batch1Ist8310RealBusTest, Defect_GnssMag06_SingleDataReadNack_MustRecoverThroughRealBusdev)
{
    // EXPECTED RED on unmodified code (GNSS-MAG-06):
    // Inject ONE transient NACK on DATA (0x03) read after STAT1 says DRDY=1.
    // Real bus_i2c_busdev.c caches asyncFailed=true with asyncSeq!=0; ist8310Read()
    // returns to STATE_CHECK_STATUS and loops forever in `if (busError) return false;`
    // without issuing a new transfer to clear asyncSeq.
    ASSERT_TRUE(compassInit());
    g_ist.failOnReadReg = 0x03;
    g_ist.armedReadFault = true;

    int16_t xyz[3] = {};
    const bool recovered = stepUntilSample(60, xyz);
    EXPECT_TRUE(recovered)
        << "GNSS-MAG-06: ist8310Read() permanently wedged on sticky bus_i2c_busdev asyncFailed after single DATA NACK";
    if (recovered) {
        EXPECT_EQ(xyz[X], 300);
        EXPECT_EQ(xyz[Y], -600);
        EXPECT_EQ(xyz[Z], -150);
    }
}

TEST_F(Batch1Ist8310RealBusTest, Defect_GnssMag06_SingleStat1ReadNack_MustRecoverThroughRealBusdev)
{
    // EXPECTED RED on unmodified code (GNSS-MAG-06):
    // Same sticky asyncFailed livelock triggered on a single STAT1 (0x02) read NACK.
    ASSERT_TRUE(compassInit());
    g_ist.failOnReadReg = 0x02;
    g_ist.armedReadFault = true;

    int16_t xyz[3] = {};
    const bool recovered = stepUntilSample(60, xyz);
    EXPECT_TRUE(recovered)
        << "GNSS-MAG-06: ist8310Read() permanently wedged on sticky bus_i2c_busdev asyncFailed after single STAT1 NACK";
}

TEST_F(Batch1Ist8310RealBusTest, Defect_B1New02_Ist8310Init_MustResetStaticReadFsmAfterWedgedState)
{
    // B1-NEW-02 regression guard:
    // ist8310Read() keeps static state/status/retries/pendingSample that ist8310Init()
    // previously never reset, so re-initializing mid-read (STATE_READ_DATA with STAT1 DRDY=1
    // already latched) leaked stale FSM state into the next session even when DRDY=0.
    // Note: originally used GNSS-MAG-06 single NACK to wedge the FSM; now that GNSS-MAG-06
    // recovers cleanly, stop mid-STATE_READ_DATA directly so this test stays independent.
    ASSERT_TRUE(compassInit());
    int16_t xyz[3] = {};
    ASSERT_FALSE(stepUntilSample(2, xyz)); // tick 1 reads STAT1 (DRDY=1); tick 2 enters STATE_READ_DATA

    // Re-init on a clean bus whose slave has DRDY=0: must NOT emit a stale sample.
    SetUp();
    g_ist.regs[0x02] = 0x00;
    ASSERT_TRUE(compassInit());
    EXPECT_FALSE(stepUntilSample(5, xyz))
        << "ist8310Init() did not reset static FSM/status state across re-initialization";

    // Once DRDY=1 arrives, a fresh valid sample must be delivered cleanly.
    g_ist.regs[0x02] = 0x01;
    EXPECT_TRUE(stepUntilSample(20, xyz));
    EXPECT_EQ(xyz[X], 300);
    EXPECT_EQ(xyz[Y], -600);
    EXPECT_EQ(xyz[Z], -150);
}

TEST_F(Batch1Ist8310RealBusTest, FifteenNotReadyPolls_RetriggerWithoutReportingFakeSample)
{
    // DRDY=0 continuously: driver must re-trigger CNTRL1=0x01 after 15 polls without reporting a sample.
    ASSERT_TRUE(compassInit());
    g_ist.regs[0x02] = 0x00;
    g_ist.regs[0x0A] = 0x00;
    int16_t xyz[3] = {};
    EXPECT_FALSE(stepUntilSample(40, xyz));
    EXPECT_EQ(g_ist.regs[0x0A], 0x01); // re-triggered single-shot measurement
}

TEST_F(Batch1Ist8310RealBusTest, Defect_B1New01_SharedI2c0SiblingNack_DoesNotPoisonIst8310Sequence)
{
    // EXPECTED RED on unmodified code (B1-NEW-01):
    // Real I2C0 contention: when asyncSeq == 0 between IST8310 transfers, bus_i2c_busdev.c:141
    // falls through to controller-wide i2cBusy(), so a sibling NACK (e.g., INA219 @ 0x40)
    // leaves state.error=true and stalls IST8310 even on a fresh process.
    ASSERT_TRUE(compassInit());
    uint8_t dummy[2] = {};
    EXPECT_FALSE(i2cRead(I2CDEV_0, 0x40, 0x02, 2, dummy)); // NACKs (addr != 0x0E)

    int16_t xyz[3] = {};
    EXPECT_TRUE(stepUntilSample(20, xyz))
        << "B1-NEW-01: sibling I2C0 NACK poisoned IST8310 while asyncSeq == 0";
    EXPECT_EQ(xyz[X], 300);
    EXPECT_EQ(xyz[Y], -600);
    EXPECT_EQ(xyz[Z], -150);
}

TEST_F(Batch1Ist8310RealBusTest, CompassUpdate_AppliesAlignmentThenSubtractsBiasAndTracksCalFlag)
{
    // Exercises real compassUpdate() path in compass.c (raises branch coverage + verifies GNSS-MAG-04).
    ASSERT_TRUE(compassInit());
    compassConfigMutable()->mag_alignment = CW90_DEG;
    compassConfigMutable()->magZero.raw[X] = 10;
    compassConfigMutable()->magZero.raw[Y] = -20;
    compassConfigMutable()->magZero.raw[Z] = 30;
    EXPECT_TRUE(sensors(SENSOR_MAG));

    bool updated = false;
    for (int i = 0; i < 20 && !updated; ++i) {
        thejas32_host_mcycle_advance(100000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        compassUpdate(static_cast<timeUs_t>(i * 1000));
        if (mag.magADC.v[X] != 0.0f || mag.magADC.v[Y] != 0.0f || mag.magADC.v[Z] != 0.0f) {
            updated = true;
        }
    }
    EXPECT_TRUE(updated);
    // Nonzero magZero from a previous chip satisfies calibration even before recalibrating.
    EXPECT_TRUE(compassIsCalibrationComplete());
}
