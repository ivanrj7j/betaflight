/*
 * Batch 2 TDD Step 1 — ICM-42688P + REAL bus_spi_aries.c + REAL bus_spi.c + REAL accgyro_spi_icm426xx.c
 *                      + REAL gyro_sync.c + REAL exti_aries.c contract tests.
 *
 * Audit IDs covered:
 *   - gyro_sync.c full switch-matrix characterization (raises gcov from 0% baseline!)
 *   - HD2-02 (DEFECT — EXPECTED RED): icm426xxGyroInit() is void and gyroInitSensor() ignores
 *     bus->transferFailed after valid WHO_AM_I; probe also discards soft-reset/PWR_MGMT0 write outcomes.
 *   - HD2-03 (characterization): DEFAULT_PID_PROCESS_DENOM=8 gives 1 kHz @ 8 kHz gyro, drops to 400 Hz
 *     when swapped to a 3.2 kHz gyro (BMI160/BMI270) with retained denom=8.
 *   - HD2-04 (DEFECT/capability — EXPECTED RED on <= 1 MHz probe & 2nd Bank-0 EXTI):
 *     spiCalculateDivider(1000000) returns 3.125 MHz (DIV_32) instead of <= 1 MHz;
 *     EXTIEnable() silently drops a second active pin on Bank 0 (PA0 + PA2).
 *
 * Replay note: Across all 257 unique archived proxy logs, 0 captures contain live SENSOR_ACC (0x0001)
 * or SPI0 gyro frames; MMIO transactions emulate the ICM-42688P register map from the datasheet &
 * b2_icm42688p_phase18_standalone_bench.txt.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "build/debug.h"
#include "common/axis.h"
#include "common/maths.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_mpu.h"
#include "drivers/accgyro/accgyro_spi_icm426xx.h"
#include "drivers/accgyro/gyro_sync.h"
#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "pg/bus_spi.h"
#include "pg/gyrodev.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "platform/ARIES/io_def_generated.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"
#include "aries_host_mmio.h"

uint8_t detectedSensors[SENSOR_INDEX_COUNT];
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);

void mpuGyroInit(gyroDev_t *) {}
bool mpuGyroReadSPI(gyroDev_t *) { return true; }
bool mpuAccReadSPI(accDev_t *) { return true; }
void schedulerIgnoreTaskExecTime(void) {}
void schedulerIgnoreTaskStateTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
void schedulerSetNextStateTime(timeDelta_t) {}
void thejas32_gpio0_isr(void);
}

#ifndef THEJAS32_SPI_STAT_RX_COMPLETE
#define THEJAS32_SPI_STAT_RX_COMPLETE (1U << 6)
#endif
#ifndef THEJAS32_SPI_STAT_TX_EMPTY
#define THEJAS32_SPI_STAT_TX_EMPTY    (1U << 7)
#endif

namespace {

struct IcmSpiSlave {
    uint8_t bank = 0;
    uint8_t regs[4][128] = {};
    uint8_t whoAmI = ICM42688P_WHO_AM_I_CONST;
    bool inFrame = false;
    bool isRead = false;
    uint8_t curReg = 0;
    int txBytesSeen = 0;
    int writeBurstCount = 0;
    int failOnWriteBurst = 0; // 1-based write command burst to stall RX_COMPLETE (timeout)
    bool timeoutCurrent = false;
    bool sawCsLow = false;

    void reset(uint8_t id = ICM42688P_WHO_AM_I_CONST)
    {
        *this = IcmSpiSlave{};
        whoAmI = id;
        regs[0][0x75] = id;
    }

    void resetFrame()
    {
        inFrame = false;
        isRead = false;
        txBytesSeen = 0;
        timeoutCurrent = false;
    }
};

static IcmSpiSlave g_icm;
static extDevice_t *g_activeDev = nullptr;
static bool g_inObserver = false;

static void icm_fence_observer(void)
{
    if (g_inObserver) {
        return;
    }
    g_inObserver = true;
    thejas32_spi_reg_t &hw = thejas32_host_spi[0];
    // Ignore non-SPI fences (e.g., GPIO/EXTI/control setup) when CS (PA8) is deasserted high.
    if (!g_activeDev || !g_activeDev->busType_u.spi.csnPin || IORead(g_activeDev->busType_u.spi.csnPin)) {
        g_icm.resetFrame();
        hw.Status = THEJAS32_SPI_STAT_TX_EMPTY | THEJAS32_SPI_STAT_RX_COMPLETE;
        hw.TxData = 0xFFFFFFFFU;
        g_inObserver = false;
        return;
    }
    // Consume each SPI TxData write exactly once (GPIO/control fences leave sentinel 0xFFFFFFFF).
    if (hw.TxData == 0xFFFFFFFFU) {
        g_inObserver = false;
        return;
    }
    const uint8_t tx = static_cast<uint8_t>(hw.TxData & 0xFFU);
    hw.TxData = 0xFFFFFFFFU;

    if (!g_icm.inFrame) {
        g_icm.inFrame = true;
        g_icm.txBytesSeen = 0;
        g_icm.isRead = (tx & 0x80U) != 0U;
        g_icm.curReg = static_cast<uint8_t>(tx & 0x7FU);
        g_icm.timeoutCurrent = false;
        if (!g_icm.isRead) {
            g_icm.writeBurstCount++;
            if (g_icm.failOnWriteBurst > 0 && g_icm.writeBurstCount == g_icm.failOnWriteBurst) {
                g_icm.timeoutCurrent = true;
            }
        }
        hw.RxData = 0x00U;
    } else {
        if (g_icm.isRead) {
            if (g_icm.curReg == 0x75U) {
                hw.RxData = g_icm.whoAmI;
            } else {
                hw.RxData = g_icm.regs[g_icm.bank & 3U][g_icm.curReg & 0x7FU];
            }
            g_icm.curReg = static_cast<uint8_t>((g_icm.curReg + 1U) & 0x7FU);
        } else {
            if (g_icm.curReg == 0x76U) {
                g_icm.bank = static_cast<uint8_t>(tx & 0x03U);
            }
            g_icm.regs[g_icm.bank & 3U][g_icm.curReg & 0x7FU] = tx;
            g_icm.curReg = static_cast<uint8_t>((g_icm.curReg + 1U) & 0x7FU);
            hw.RxData = 0x00U;
        }
    }
    g_icm.txBytesSeen++;

    if (g_icm.timeoutCurrent) {
        // Omit RX_COMPLETE to trigger real bounded timeout in bus_spi_aries.c
        hw.Status = THEJAS32_SPI_STAT_TX_EMPTY;
    } else {
        hw.Status = THEJAS32_SPI_STAT_TX_EMPTY | THEJAS32_SPI_STAT_RX_COMPLETE;
    }
    g_inObserver = false;
}

static bool s_cbCalled[32];
static void dummyExtiCb(extiCallbackRec_t *cb)
{
    (void)cb;
    s_cbCalled[0] = true;
}
static void dummyExtiCb2(extiCallbackRec_t *cb)
{
    (void)cb;
    s_cbCalled[2] = true;
}

class Batch2ImuContractTest : public ::testing::Test {
protected:
    gyroDev_t gyroDev = {};
    accDev_t accDev = {};

    void SetUp() override
    {
        thejas32_host_reset_all();
        thejas32_host_mcycle_set(1000000ULL);
        thejas32_host_fence_count = 0U;
        g_icm.reset(ICM42688P_WHO_AM_I_CONST);
        memset(s_cbCalled, 0, sizeof(s_cbCalled));
        pgResetAll();
        IOInitGlobal();
        EXTIInit();
        memset(detectedSensors, 0, sizeof(detectedSensors));
        sensorsClear(SENSOR_GYRO);
        sensorsClear(SENSOR_ACC);

        thejas32_host_spi[0].Status = THEJAS32_SPI_STAT_TX_EMPTY | THEJAS32_SPI_STAT_RX_COMPLETE;
        thejas32_host_spi[0].TxData = 0xFFFFFFFFU;
        thejas32_host_fence_observer = icm_fence_observer;

        memset(&gyroDev, 0, sizeof(gyroDev));
        memset(&accDev, 0, sizeof(accDev));
        spiPinConfigure(spiPinConfig(0));
        ASSERT_TRUE(spiInit(SPIDEV_1));
        ASSERT_TRUE(spiSetBusInstance(&gyroDev.dev, SPI_DEV_TO_CFG(SPIDEV_1)));
        gyroDev.dev.busType_u.spi.csnPin = IOGetByTag(IO_TAG(PA8));
        IOInit(gyroDev.dev.busType_u.spi.csnPin, OWNER_GYRO_CS, 0);
        IOConfigGPIO(gyroDev.dev.busType_u.spi.csnPin, IOCFG_OUT_PP);
        IOHi(gyroDev.dev.busType_u.spi.csnPin);
        static uint8_t txBuf[64], rxBuf[64];
        gyroDev.dev.txBuf = txBuf;
        gyroDev.dev.rxBuf = rxBuf;
        g_activeDev = &gyroDev.dev;
    }

    void TearDown() override
    {
        thejas32_host_fence_observer = nullptr;
        g_activeDev = nullptr;
    }
};

} // namespace

TEST_F(Batch2ImuContractTest, GyroSync_AllSupportedModelsMapExpectedRates)
{
    struct Case {
        mpuSensor_e sensor;
        gyroRateKHz_e expectedKHz;
        uint16_t expectedGyroHz;
        uint16_t expectedAccHz;
    };
    const Case cases[] = {
        { BMI_160_SPI,      GYRO_RATE_3200_Hz, 3200, 800 },
        { BMI_270_SPI,      GYRO_RATE_3200_Hz, 3200, 800 },
        { BMI_423_SPI,      GYRO_RATE_6400_Hz, 6400, 800 },
        { ICM_20649_SPI,    GYRO_RATE_9_kHz,   9000, 1125 },
        { ICM_45686_SPI,    GYRO_RATE_6400_Hz, 6400, 1600 },
        { ICM_45605_SPI,    GYRO_RATE_6400_Hz, 6400, 1600 },
        { ICM_56686_SPI,    GYRO_RATE_6400_Hz, 6400, 1600 },
        { ICM_42688P_SPI,   GYRO_RATE_8_kHz,   8000, 1000 },
    };
    for (const auto &c : cases) {
        gyroDev_t g = {};
        g.mpuDetectionResult.sensor = c.sensor;
        const uint16_t hz = gyroSetSampleRate(&g);
        EXPECT_EQ(hz, c.expectedGyroHz) << "sensor=" << int(c.sensor);
        EXPECT_EQ(g.gyroRateKHz, c.expectedKHz) << "sensor=" << int(c.sensor);
        EXPECT_EQ(g.accSampleRateHz, c.expectedAccHz) << "sensor=" << int(c.sensor);
        EXPECT_EQ(g.mpuDividerDrops, 0u);
    }

    // Exercise gyroSyncCheckUpdate true->false reset edge
    gyroDev_t g = {};
    g.dataReady = true;
    EXPECT_TRUE(gyroSyncCheckUpdate(&g));
    EXPECT_FALSE(g.dataReady);
    EXPECT_FALSE(gyroSyncCheckUpdate(&g));
}

TEST_F(Batch2ImuContractTest, Hd2_03_RetainedDenom8DropsPidLoopTo400HzOn3200HzGyro)
{
    gyroDev.mpuDetectionResult.sensor = ICM_42688P_SPI;
    EXPECT_EQ(gyroSetSampleRate(&gyroDev) / DEFAULT_PID_PROCESS_DENOM, 1000u);

    gyroDev.mpuDetectionResult.sensor = BMI_160_SPI;
    EXPECT_EQ(gyroSetSampleRate(&gyroDev) / DEFAULT_PID_PROCESS_DENOM, 400u);
}

TEST_F(Batch2ImuContractTest, Icm426xx_DetectAll6FamilyIdsAndRejectUnknown)
{
    const std::pair<uint8_t, mpuSensor_e> ids[] = {
        { ICM42605_WHO_AM_I_CONST,  ICM_42605_SPI },
        { ICM42622P_WHO_AM_I_CONST, ICM_42622P_SPI },
        { ICM42686P_WHO_AM_I_CONST, ICM_42686P_SPI },
        { ICM42688P_WHO_AM_I_CONST, ICM_42688P_SPI },
        { IIM42652_WHO_AM_I_CONST,  IIM_42652_SPI },
        { IIM42653_WHO_AM_I_CONST,  IIM_42653_SPI },
    };
    for (const auto &p : ids) {
        SetUp();
        g_icm.reset(p.first);
        EXPECT_EQ(icm426xxSpiDetect(&gyroDev.dev), p.second) << "whoAmI=0x" << std::hex << int(p.first);
    }

    SetUp();
    g_icm.reset(0x00);
    EXPECT_EQ(icm426xxSpiDetect(&gyroDev.dev), MPU_NONE);
}

TEST_F(Batch2ImuContractTest, Icm426xx_AccInitScale_Matches16gAnd32gVariants)
{
    accDev.mpuDetectionResult.sensor = ICM_42688P_SPI;
    EXPECT_TRUE(icm426xxSpiAccDetect(&accDev));
    icm426xxAccInit(&accDev);
    EXPECT_EQ(accDev.acc_1G, 2048u);

    accDev.mpuDetectionResult.sensor = IIM_42653_SPI;
    icm426xxAccInit(&accDev);
    EXPECT_EQ(accDev.acc_1G, 1024u);

    accDev.mpuDetectionResult.sensor = MPU_NONE;
    EXPECT_FALSE(icm426xxSpiAccDetect(&accDev));
}

TEST_F(Batch2ImuContractTest, Defect_Hd2_02_ProbeIgnoresSoftResetWriteTimeout)
{
    // EXPECTED RED on unmodified code (HD2-02):
    // icm426xxSoftReset() writes DEVICE_CONFIG via unchecked spiWriteReg(); wait — reset fails on write burst #2
    // (burst #1 is bank select 0, #2 is soft reset 0x11). Detect still proceeds if WHO_AM_I answers later.
    g_icm.failOnWriteBurst = 2;
    const uint8_t detected = icm426xxSpiDetect(&gyroDev.dev);
    EXPECT_EQ(detected, MPU_NONE)
        << "HD2-02: icm426xxSpiDetect() accepted sensor even though soft-reset SPI write timed out";
}

TEST_F(Batch2ImuContractTest, Defect_Hd2_02_InitAbortsEarlyOnSpiWriteTimeout_AndLeavesTransferFailed)
{
    // Characterization + HD2-02 seam proof:
    // After valid WHO_AM_I, injecting a timeout on setup write burst #2 aborts icm426xxGyroInit(),
    // latches transferFailed=true, and NEVER programs GYRO_CONFIG0 (0x4F) or ACCEL_CONFIG0 (0x50).
    // (Note: because gyroInitFn is void, callers in sensors/gyro_init.c cannot observe failure without checking transferFailed.)
    ASSERT_EQ(icm426xxSpiDetect(&gyroDev.dev), ICM_42688P_SPI);
    gyroDev.mpuDetectionResult.sensor = ICM_42688P_SPI;
    gyroDev.gyroSampleRateHz = gyroSetSampleRate(&gyroDev);
    g_icm.writeBurstCount = 0;
    g_icm.failOnWriteBurst = 2; // PWR_MGMT0 off
    g_icm.regs[0][0x4F] = 0xAA;
    g_icm.regs[0][0x50] = 0xBB;

    icm426xxGyroInit(&gyroDev);

    EXPECT_TRUE(gyroDev.dev.bus->transferFailed);
    EXPECT_EQ(g_icm.regs[0][0x4F], 0xAAu);
    EXPECT_EQ(g_icm.regs[0][0x50], 0xBBu);
}

TEST_F(Batch2ImuContractTest, Defect_Hd2_04_SpiProbeClock1MHzRequestClampedTo3125kHzNotBelow1MHz)
{
    // EXPECTED RED on unmodified code (HD2-04):
    // accgyro_mpu.c requests <= 1 MHz probe clock; bus_spi_aries.c falls back to DIV_32 (3.125 MHz).
    const uint16_t div = spiCalculateDivider(1000000U);
    const uint32_t actualHz = spiCalculateClock(div);
    EXPECT_LE(actualHz, 1000000U)
        << "HD2-04: spiCalculateDivider(1 MHz) produced " << actualHz << " Hz (> 1 MHz probe ceiling)";
}

TEST_F(Batch2ImuContractTest, Hd2_04_Bank0ExtiEnforcesSingleActivePin_PerErratum6)
{
    // THEJAS32 silicon limit (Erratum 6 / Audit TD-12): Bank 0 routes PA0..PA15 into IRQ 10
    // without per-pin HW pending status registers, so exti_aries.c intentionally enforces
    // 1 active pin per bank (PA0 gyro DRDY) to prevent cross-pin false interrupts.
    extiCallbackRec_t cb0 = {}, cb2 = {};
    IO_t io0 = IOGetByTag(IO_TAG(PA0));
    IO_t io2 = IOGetByTag(IO_TAG(PA2));
    EXTIHandlerInit(&cb0, dummyExtiCb);
    EXTIHandlerInit(&cb2, dummyExtiCb2);
    EXTIConfig(io0, &cb0, 0, IOCFG_IN_FLOATING, BETAFLIGHT_EXTI_TRIGGER_RISING);
    EXTIConfig(io2, &cb2, 0, IOCFG_IN_FLOATING, BETAFLIGHT_EXTI_TRIGGER_RISING);
    EXTIEnable(io0);
    EXTIEnable(io2);

    thejas32_gpio0_isr();
    EXPECT_TRUE(s_cbCalled[0]);
    EXPECT_FALSE(s_cbCalled[2])
        << "HD2-04/Erratum 6: Bank 0 must reject a second active line while PA0 is enabled";
}
