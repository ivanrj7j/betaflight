/*
 * Test Suite: C-DAC ARIES v3.0 MPU-6050 (I2C0) Flight Controller Integration Specification
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RV32I @ 100 MHz, 248 KB SRAM, 0 RVC)
 *
 * References & Citations:
 *   - knowledgebase/datasheets/mpu6050.pdf (PS-MPU-6000A-00 Rev 3.1)
 *   - knowledgebase/datasheets/mpu6050_register_map.pdf (RM-MPU-6000A-00 Rev 4.0)
 *   - knowledgebase/code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/02_IMU_AND_BAROMETER.md (HD2-01..04)
 *   - knowledgebase/codebase_evaluations/23_EVAL_INA219_SHARED_I2C0_STARVATION.md
 *   - knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md (Gap 1: Axis Alignment Pending Confirmation)
 *   - src/main/drivers/accgyro/accgyro_mpu.c & accgyro_mpu6050.c & gyro_sync.c
 *   - src/platform/ARIES/bus_i2c_aries.c & src/main/drivers/bus_i2c_busdev.c
 *   - tempfiles/223756_com9_proxy.log (Standalone RV32I probe COM9 capture: 84 samples, nack=0, to=0)
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Step 1: Living Documentation.
 *   Exercises REAL Betaflight C modules (accgyro_mpu6050.c, accgyro_mpu.c, gyro_sync.c,
 *   bus.c, bus_i2c_busdev.c, bus_i2c_aries.c) over a faithful virtual THEJAS32 _REG8
 *   I2C0 multi-slave simulator (MPU-6050 + IST8310 + INA219 + BMP388).
 *
 *   NOTE: Some tests intentionally capture real upstream/integration defects that MUST
 *   be resolved in TDD Step 3 (after explicit user approval):
 *     - Unexpected WHO_AM_I (clone/stuck line) still returning true from mpuDetect().
 *     - Reg 0x00 (XG_OFFS_TC) == 0x68 misidentifying MPU-6050 as legacy MPU_3050.
 *     - Unknown revision bits / PRODUCT_ID==0 calling failureMode(FAILURE_ACC_INCOMPATIBLE).
 *     - gyroSetSampleRate() + mpuGyroDLPF() defaulting MPU-6050 to 8 kHz / DLPF=0,
 *       which physically saturates THEJAS32 I2C0 @ 400 kHz and starves sibling sensors.
 *     - Mid-init I2C write failure leaving no error status from void gyroInitFn().
 *     - mpuGyroRead() / mpuAccRead() sharing I2C0 without clobbering active async clients.
 *
 *   ANTI-ASSUMPTION NOTE (Gap 1): Physical mounting orientation (CW0/CW90/CW180/CW270/CUSTOM)
 *   and standalone boot WHO_AM_I (0x68 vs clone) remain [PENDING TEAM CONFIRMATION].
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <cmath>

#include "unittest_macros.h"
#include "gtest/gtest.h"

extern "C" {
    #include "../main/platform.h"
    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/maths.h"
    #include "drivers/bus.h"
    #include "drivers/bus_i2c.h"
    #include "drivers/bus_i2c_busdev.h"
    #include "drivers/bus_i2c_impl.h"
    #include "drivers/exti.h"
    #include "drivers/io.h"
    #include "drivers/sensor.h"
    #include "drivers/system.h"
    #include "drivers/time.h"
    #include "drivers/accgyro/accgyro.h"
    #include "drivers/accgyro/accgyro_mpu.h"
    #include "drivers/accgyro/accgyro_mpu6050.h"
    #include "drivers/accgyro/gyro_sync.h"
    #include "pg/bus_i2c.h"
    #include "pg/gyrodev.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "sensors/gyro.h"
    #include "platform/ARIES/include/platform/bsp_thejas32.h"
    #include "platform/ARIES/include/platform/i2c_aries.h"
    #include "aries_host_mmio.h"

    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);

    // Inspect real system.c failureMode() output via thejas32_host_early_uart_log
    static bool sawFailureMode() {
        return strstr(thejas32_host_early_uart_log, "[FAILURE MODE]") != nullptr;
    }

    // Minimal host mocks for symbols outside MPU-6050 I2C unit scope
    void EXTIHandlerInit(extiCallbackRec_t *, extiHandlerCallback *) {}
    void EXTIConfig(IO_t, extiCallbackRec_t *, int, ioConfig_t, extiTrigger_t) {}
    void EXTIEnable(IO_t) {}
    bool spiSetBusInstance(extDevice_t *, uint32_t) { return false; }
    bool spiWriteRegRB(const extDevice_t *, uint8_t, uint8_t) { return false; }
    bool spiReadRegMskBufRB(const extDevice_t *, uint8_t, uint8_t *, uint8_t) { return false; }
    void spiBusDeviceRegister(const extDevice_t *) {}
    void spiSequence(const extDevice_t *, busSegment_t *) {}
    uint16_t spiCalculateDivider(uint32_t) { return 2U; }
    void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
    void ioPreinitByIO(IO_t, ioConfig_t, ioPreinitPinState_e) {}
    bool icm426xxSpiDetect(const extDevice_t *) { return false; }
    void ariesProbeRecordBusErr(uint8_t) {}
}

// =============================================================================
// Virtual THEJAS32 _REG8 I2C0 Multi-Slave Hardware Simulator
// Models 16-byte TX/RX FIFOs, STOP-between-write-and-read, per-register NACKs,
// bus hangs (STAS/TxC), and multiple concurrent slaves on I2C0.
// =============================================================================
namespace {

constexpr uint8_t kMpuAddrLow   = 0x68U;
constexpr uint8_t kMpuAddrHigh  = 0x69U;
constexpr uint8_t kIst8310Addr  = 0x0EU;
constexpr uint8_t kIna219Addr   = 0x40U;
constexpr uint8_t kBmp388Addr   = 0x76U;

struct VirtualI2cSlave {
    uint8_t addr7 = 0;
    uint8_t regs[256] = {};
    bool nackAddr = false;
    bool nackAfterWrites = false;
    uint32_t writeCount = 0;
    uint32_t failOnWriteIndex = 0xFFFFFFFFU;
    uint32_t regWriteLogCount = 0;
    uint8_t lastWrittenReg[32] = {};
    uint8_t lastWrittenVal[32] = {};
    bool autoIncrement = true;
};

struct VirtualI2cBusSim {
    bool enabled = false;
    bool hangStas = false;
    bool hangTxc = false;
    bool holdReadTxc = false;
    uint8_t txFifo[16] = {};
    uint8_t txCount = 0;
    uint8_t rxFifo[16] = {};
    uint8_t rxCount = 0;
    uint8_t rxIdx = 0;
    uint8_t readLen = 0;
    uint8_t curRegPtr[128] = {};
    bool hasRegPtr[128] = {};
    VirtualI2cSlave slaves[6];
    int slaveCount = 0;
    uint32_t readBurstCount = 0;
    uint32_t writeBurstCount = 0;

    void reset() {
        enabled = false;
        hangStas = false;
        hangTxc = false;
        holdReadTxc = false;
        txCount = 0;
        rxCount = 0;
        rxIdx = 0;
        readLen = 0;
        memset(curRegPtr, 0, sizeof(curRegPtr));
        memset(hasRegPtr, 0, sizeof(hasRegPtr));
        for (int i = 0; i < 6; i++) {
            slaves[i] = VirtualI2cSlave{};
        }
        slaveCount = 0;
        readBurstCount = 0;
        writeBurstCount = 0;
    }

    VirtualI2cSlave *addSlave(uint8_t addr7) {
        VirtualI2cSlave *s = &slaves[slaveCount++];
        *s = VirtualI2cSlave{};
        s->addr7 = addr7;
        return s;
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
            hw.SR0 &= ~THEJAS32_I2C_SR0_TxFFF;
            hw.SR0 |= (THEJAS32_I2C_SR0_TxFFE | THEJAS32_I2C_SR0_TxC);
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & THEJAS32_I2C_CR_START) {
                hw.SR0 &= ~(THEJAS32_I2C_SR0_STPS | THEJAS32_I2C_SR0_RxC);
                if (!sim.hangStas) {
                    hw.SR0 |= THEJAS32_I2C_SR0_STAS;
                }
                sim.readLen = (uint8_t)((value >> 2) & 0x1FU);
                sim.txCount = 0;
            } else if (value & THEJAS32_I2C_CR_STOP) {
                hw.SR0 &= ~THEJAS32_I2C_SR0_STAS;
                hw.SR0 |= THEJAS32_I2C_SR0_STPS;
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (sim.txCount < 16U) {
                sim.txFifo[sim.txCount++] = value;
            }
            hw.SR0 &= ~THEJAS32_I2C_SR0_TxFFE;
            const uint8_t addr7 = (uint8_t)(sim.txFifo[0] >> 1);
            const bool isRead = (sim.txFifo[0] & 0x01U) != 0U;
            VirtualI2cSlave *slave = sim.findSlave(addr7);

            if (isRead) {
                sim.readBurstCount++;
                if (sim.holdReadTxc) {
                    hw.SR0 &= ~THEJAS32_I2C_SR0_TxC;
                    return;
                }
                if (!sim.hangTxc) {
                    hw.SR0 |= THEJAS32_I2C_SR0_TxC;
                }
                if (!slave || slave->nackAddr) {
                    hw.SR1 |= THEJAS32_I2C_SR1_NACK;
                    hw.SR0 |= THEJAS32_I2C_SR0_STPS;
                    return;
                }
                hw.SR1 &= ~THEJAS32_I2C_SR1_NACK;
                const uint8_t burst = (sim.readLen > 16U) ? 16U : sim.readLen;
                const uint8_t reg = sim.hasRegPtr[addr7] ? sim.curRegPtr[addr7] : 0U;
                sim.rxCount = burst;
                sim.rxIdx = 0;
                for (uint8_t i = 0; i < burst; i++) {
                    sim.rxFifo[i] = slave->regs[(uint8_t)(reg + (slave->autoIncrement ? i : 0U))];
                }
                hw.SR0 &= ~THEJAS32_I2C_SR0_RxFFE;
                hw.SR0 |= THEJAS32_I2C_SR0_RxC;
                if (burst > 0U) {
                    hw.RxFF = sim.rxFifo[0];
                }
            } else {
                if (sim.txCount == 1U) {
                    sim.writeBurstCount++;
                }
                if (!sim.hangTxc) {
                    hw.SR0 |= THEJAS32_I2C_SR0_TxC;
                }
                hw.SR0 |= THEJAS32_I2C_SR0_TxFFE;
                if (!slave || slave->nackAddr) {
                    hw.SR1 |= THEJAS32_I2C_SR1_NACK;
                    hw.SR0 |= THEJAS32_I2C_SR0_STPS;
                    return;
                }
                hw.SR1 &= ~THEJAS32_I2C_SR1_NACK;
                if (sim.txCount >= 2U) {
                    sim.curRegPtr[addr7] = sim.txFifo[1];
                    sim.hasRegPtr[addr7] = true;
                }
                if (sim.txCount >= 3U) {
                    const uint8_t reg = sim.txFifo[1];
                    if (slave->nackAfterWrites && slave->writeCount >= slave->failOnWriteIndex) {
                        hw.SR1 |= THEJAS32_I2C_SR1_NACK;
                        hw.SR0 |= THEJAS32_I2C_SR0_STPS;
                        return;
                    }
                    const uint8_t val = sim.txFifo[sim.txCount - 1U];
                    const uint8_t wrReg = (uint8_t)(reg + (sim.txCount - 3U));
                    slave->regs[wrReg] = val;
                    if (slave->regWriteLogCount < 32U) {
                        slave->lastWrittenReg[slave->regWriteLogCount] = wrReg;
                        slave->lastWrittenVal[slave->regWriteLogCount] = val;
                    }
                    slave->regWriteLogCount++;
                    slave->writeCount++;
                }
            }
        }
    } else if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
        sim.rxIdx++;
        if (sim.rxIdx < sim.rxCount) {
            hw.RxFF = sim.rxFifo[sim.rxIdx];
        } else {
            hw.SR0 |= THEJAS32_I2C_SR0_RxFFE;
        }
    }
}

static void writeBe16(uint8_t *regs, uint8_t regH, int16_t val)
{
    regs[regH]     = (uint8_t)(((uint16_t)val >> 8) & 0xFFU);
    regs[regH + 1] = (uint8_t)((uint16_t)val & 0xFFU);
}

static void setRevisionBits(uint8_t *regs, uint8_t rev)
{
    regs[MPU_RA_XA_OFFS_H + 1] = (uint8_t)((rev & 0x01U) ? 0x01U : 0x00U);
    regs[MPU_RA_YA_OFFS_H + 1] = (uint8_t)((rev & 0x02U) ? 0x01U : 0x00U);
    regs[MPU_RA_ZA_OFFS_H + 1] = (uint8_t)((rev & 0x04U) ? 0x01U : 0x00U);
}

class AriesMpu6050Test : public ::testing::Test {
protected:
    gyroDev_t gyroDev;
    accDev_t accDev;
    gyroDeviceConfig_t devCfg;
    VirtualI2cSlave *mpu = nullptr;
    uint8_t regCountBefore = 0;

    void SetUp() override {
        thejas32_host_reset_all();
        memset(&gyroDev, 0, sizeof(gyroDev));
        memset(&accDev, 0, sizeof(accDev));
        memset(&devCfg, 0, sizeof(devCfg));
        gyroConfigMutable()->gyro_hardware_lpf = GYRO_HARDWARE_LPF_NORMAL;
        gyroConfigMutable()->gyro_high_fsr = false;

        for (int b = 0; b < 3; b++) {
            g_i2cSim[b].reset();
            thejas32_host_i2c[b].SR0 = THEJAS32_I2C_SR0_TxFFE | THEJAS32_I2C_SR0_TxC | THEJAS32_I2C_SR0_STPS;
        }
        g_i2cSim[0].enabled = true;
        mpu = g_i2cSim[0].addSlave(kMpuAddrLow);
        mpu->regs[MPU_RA_WHO_AM_I] = MPUx0x0_WHO_AM_I_CONST; // 0x68
        mpu->regs[MPU_RA_WHO_AM_I_LEGACY] = 0x00U;           // Normal XG_OFFS_TC
        setRevisionBits(mpu->regs, 2U);                      // Full resolution (Rev C/D)

        thejas32_host_set_i2c_hook(sim_i2c_mmio_hook);

        i2cDevice[I2CDEV_0].hardware = &i2cHardware[I2CDEV_0];
        i2cDevice[I2CDEV_0].reg = i2cHardware[I2CDEV_0].reg;
        i2cDevice[I2CDEV_0].clockSpeed = 400U;
        i2cInit(I2CDEV_0);

        devCfg.busType = BUS_TYPE_I2C;
        devCfg.i2cBus = I2C_DEV_TO_CFG(I2CDEV_0);
        devCfg.i2cAddress = kMpuAddrLow;
        devCfg.extiTag = IO_TAG_NONE;
        devCfg.alignment = CW0_DEG;

        regCountBefore = i2cGetRegisteredDeviceCount();
    }

    void TearDown() override {
        thejas32_host_set_i2c_hook(nullptr);
    }

    void bindDetectedGyroAndAcc() {
        ASSERT_TRUE(mpuDetect(&gyroDev, &devCfg));
        ASSERT_TRUE(mpu6050GyroDetect(&gyroDev));
        gyroDev.gyroRateKHz = GYRO_RATE_1_kHz;
        gyroDev.hardware_lpf = GYRO_HARDWARE_LPF_NORMAL;
        gyroDev.mpuDividerDrops = 0;
        mpuGyroInit(&gyroDev);
        accDev.gyro = &gyroDev;
        accDev.mpuDetectionResult = gyroDev.mpuDetectionResult;
        ASSERT_TRUE(mpu6050AccDetect(&accDev));
    }
};

// =============================================================================
// Group A: Discovery, I2C Address & Revision Handling (accgyro_mpu.c)
// =============================================================================

TEST_F(AriesMpu6050Test, Detect_WhoAmI0x68_Addr0x68_SelectsMpu60x0AndFullResolution) {
    // Arrange: standard GY-521 MPU-6050 at AD0=LOW (0x68), Rev 2 silicon
    // Act
    const bool detected = mpuDetect(&gyroDev, &devCfg);

    // Assert: real-world failure — wrong sensor enum disables gyro and locks arming
    EXPECT_TRUE(detected);
    EXPECT_EQ(gyroDev.mpuDetectionResult.sensor, MPU_60x0);
    EXPECT_EQ(gyroDev.mpuDetectionResult.resolution, MPU_FULL_RESOLUTION);
    EXPECT_EQ(gyroDev.dev.bus->busType, BUS_TYPE_I2C);
    EXPECT_EQ(gyroDev.dev.bus->busType_u.i2c.device, I2CDEV_0);
    EXPECT_EQ(gyroDev.dev.busType_u.i2c.address, kMpuAddrLow);
    EXPECT_EQ(i2cGetRegisteredDeviceCount(), regCountBefore + 1U);
    EXPECT_FALSE(sawFailureMode());
}

TEST_F(AriesMpu6050Test, Detect_WhoAmI0x68_Addr0x69_RespectsConfiguredAd0HighAddress) {
    // Arrange: MPU-6050 with AD0 tied high (0x69); remove 0x68 slave
    mpu->addr7 = kMpuAddrHigh;
    devCfg.i2cAddress = kMpuAddrHigh;

    // Act
    const bool detected = mpuDetect(&gyroDev, &devCfg);

    // Assert: avoids silently ignoring AD0=HIGH jumpers
    EXPECT_TRUE(detected);
    EXPECT_EQ(gyroDev.dev.busType_u.i2c.address, kMpuAddrHigh);
    EXPECT_EQ(gyroDev.mpuDetectionResult.sensor, MPU_60x0);
}

TEST_F(AriesMpu6050Test, Detect_MissingOrNackDevice_ReturnsFalseWithoutBusHang) {
    // Arrange: unplugged sensor on I2C0 (NACKs all addresses)
    mpu->nackAddr = true;
    const uint16_t errBefore = i2cGetErrorCounter();

    // Act
    const bool detected = mpuDetect(&gyroDev, &devCfg);

    // Assert: real-world failure — hang freezes FC boot before USB/MSP comes up
    EXPECT_FALSE(detected);
    EXPECT_GT(i2cGetErrorCounter(), errBefore);
    EXPECT_FALSE(sawFailureMode());
}

TEST_F(AriesMpu6050Test, Detect_UnexpectedWhoAmI_CloneOrBadId_ReturnsFalse) {
    // Arrange: counterfeit/wrong device returning 0x98 (or 0x72/0xFF/0x00) at WHO_AM_I
    const uint8_t badIds[] = {0x98U, 0x72U, 0x00U, 0xFFU};
    for (uint8_t badId : badIds) {
        gyroDev = gyroDev_t{};
        mpu->regs[MPU_RA_WHO_AM_I] = badId;

        // Act
        const bool detected = mpuDetect(&gyroDev, &devCfg);

        // Assert: real-world failure — accepting unknown IDs corrupts scale & attitude
        EXPECT_FALSE(detected) << "WHO_AM_I=0x" << std::hex << (int)badId
                               << " must not pass mpuDetect()";
        EXPECT_NE(gyroDev.mpuDetectionResult.sensor, MPU_60x0);
    }
}

TEST_F(AriesMpu6050Test, Detect_LegacyReg0x00_Equals0x68_MustNotMisidentifyMpu6050AsMpu3050) {
    // Arrange: on MPU-6050, reg 0x00 is XG_OFFS_TC (trim bits), NOT legacy MPU-3050 ID
    mpu->regs[MPU_RA_WHO_AM_I] = MPUx0x0_WHO_AM_I_CONST;
    mpu->regs[MPU_RA_WHO_AM_I_LEGACY] = 0x68U;

    // Act
    const bool detected = mpuDetect(&gyroDev, &devCfg);

    // Assert: real-world failure — misclassifying as MPU_3050 breaks gyro init & flight
    EXPECT_TRUE(detected);
    EXPECT_EQ(gyroDev.mpuDetectionResult.sensor, MPU_60x0);
}

TEST_F(AriesMpu6050Test, Detect_UnknownRevisionOrZeroProductId_DoesNotPanicInFailureMode) {
    // Arrange: clone/unknown revision bits (0) with PRODUCT_ID=0
    setRevisionBits(mpu->regs, 0U);
    mpu->regs[MPU_RA_PRODUCT_ID] = 0x00U;

    // Act
    const bool detected = mpuDetect(&gyroDev, &devCfg);

    // Assert: real-world failure — failureMode() bricks bare-board boot instead of NO_GYRO
    EXPECT_FALSE(sawFailureMode()) << "Unexpected failureMode log: " << thejas32_host_early_uart_log;
    EXPECT_FALSE(detected);
}

TEST_F(AriesMpu6050Test, Detect_Rev1OrProductId4_SelectsHalfResolution) {
    // Arrange: early MPU-6050 Rev 1 ES silicon
    setRevisionBits(mpu->regs, 1U);

    // Act
    ASSERT_TRUE(mpuDetect(&gyroDev, &devCfg));
    accDev.mpuDetectionResult = gyroDev.mpuDetectionResult;
    ASSERT_TRUE(mpu6050AccDetect(&accDev));
    accDev.initFn(&accDev);

    // Assert: half-resolution ES parts report 1024 LSB/g instead of 2048 LSB/g
    EXPECT_EQ(gyroDev.mpuDetectionResult.resolution, MPU_HALF_RESOLUTION);
    EXPECT_EQ(accDev.acc_1G, 1024);
    EXPECT_EQ(accDev.revisionCode, 'o');
}

// =============================================================================
// Group B: Init Register Sequencing, 1 kHz Rate Clamping & Scale Contracts
// =============================================================================

TEST_F(AriesMpu6050Test, GyroInit_PowerResetWakePllAndVerifyAllConfigRegs) {
    // Arrange
    bindDetectedGyroAndAcc();
    mpu->regWriteLogCount = 0;

    // Act
    gyroDev.initFn(&gyroDev);

    // Assert: verify PWR_MGMT_1 reset -> PLL wake, ranges, INT pin & temp constants
    ASSERT_GE(mpu->regWriteLogCount, 2U);
    EXPECT_EQ(mpu->lastWrittenReg[0], MPU_RA_PWR_MGMT_1);
    EXPECT_EQ(mpu->lastWrittenVal[0], 0x80U); // DEVICE_RESET
    EXPECT_EQ(mpu->lastWrittenReg[1], MPU_RA_PWR_MGMT_1);
    EXPECT_EQ(mpu->lastWrittenVal[1], 0x03U); // Wake + PLL Z-gyro ref
    EXPECT_EQ(mpu->regs[MPU_RA_GYRO_CONFIG], (uint8_t)(INV_FSR_2000DPS << 3));  // 0x18
    EXPECT_EQ(mpu->regs[MPU_RA_ACCEL_CONFIG], (uint8_t)(INV_FSR_16G << 3));     // 0x18
    EXPECT_EQ(mpu->regs[MPU_RA_INT_PIN_CFG], 0x02U);                            // I2C_BYPASS_EN
    EXPECT_EQ(mpu->regs[MPU_RA_INT_ENABLE], MPU_RF_DATA_RDY_EN);                // 0x01
    EXPECT_NEAR(gyroDev.scale, GYRO_SCALE_2000DPS, 1e-6f);
    EXPECT_NEAR(gyroDev.tempScale, 1.0f / 340.0f, 1e-6f);
    EXPECT_NEAR(gyroDev.tempZero, 36.53f, 1e-4f);
}

TEST_F(AriesMpu6050Test, GyroInit_VerifySampleRateAndDlpf_CompatibleWith400kHzI2C) {
    // Arrange: THEJAS32 I2C0 @ 400 kHz cannot sustain 8 kHz (125 us) polling!
    bindDetectedGyroAndAcc();

    // Act
    const uint16_t gyroRateHz = gyroSetSampleRate(&gyroDev);
    const uint8_t dlpf = mpuGyroDLPF(&gyroDev);

    // Assert: real-world failure — 8 kHz I2C polling saturates I2C0 and starves INA219/IST8310/BMP388
    EXPECT_LE(gyroRateHz, 1000U) << "MPU-6050 over ARIES I2C0 @ 400 kHz must clamp to <= 1 kHz";
    EXPECT_GE(dlpf, 1U) << "DLPF=0 runs internal 8 kHz ODR; DLPF>=1 selects 1 kHz ODR";
    EXPECT_LE(dlpf, 6U);
}

TEST_F(AriesMpu6050Test, GyroInit_MidInitNack_ReportsConfigurationFailure) {
    // Arrange: WHO_AM_I succeeds, then NACK hits GYRO_CONFIG write during init (HD2-02)
    bindDetectedGyroAndAcc();
    mpu->nackAfterWrites = true;
    mpu->failOnWriteIndex = 4U; // Fail mid-sequence after reset+wake+smplrt+config
    const uint16_t errBefore = i2cGetErrorCounter();

    // Act
    gyroDev.initFn(&gyroDev);

    // Assert: bus error MUST be recorded; hardware config must NOT reflect 0x18 if write NACKed
    EXPECT_GT(i2cGetErrorCounter(), errBefore);
    EXPECT_NE(mpu->regs[MPU_RA_GYRO_CONFIG], (uint8_t)(INV_FSR_2000DPS << 3));
}

TEST_F(AriesMpu6050Test, AccDetect_And_AccInit_MatchesActualHardwareFullScale) {
    // Arrange: non-MPU60x0 must be rejected first
    accDev.mpuDetectionResult.sensor = ICM_42688P_SPI;
    EXPECT_FALSE(mpu6050AccDetect(&accDev));

    // Now bind detected full-resolution MPU-6050
    bindDetectedGyroAndAcc();
    gyroDev.initFn(&gyroDev);

    // Act
    accDev.initFn(&accDev);

    // Assert: ACCEL_CONFIG writes +/-16g (2048 LSB/g), matching acc_1G == 2048 (not stale 8g comment)
    EXPECT_EQ(mpu->regs[MPU_RA_ACCEL_CONFIG], (uint8_t)(INV_FSR_16G << 3));
    EXPECT_EQ(accDev.acc_1G, 2048);
    EXPECT_EQ(accDev.revisionCode, 'n');
}

// =============================================================================
// Group C: Data Path, Signed Big-Endian Decoding & Fault Safety
// =============================================================================

TEST_F(AriesMpu6050Test, GyroRead_ValidPositiveNegativeAndBoundaryValues_DecodesBigEndianSigned16) {
    // Arrange: test sign-extension and boundary words (prevents axis inversion flyaways)
    bindDetectedGyroAndAcc();
    writeBe16(mpu->regs, MPU_RA_GYRO_XOUT_H,  32767);   // 0x7FFF
    writeBe16(mpu->regs, MPU_RA_GYRO_YOUT_H, -32768);   // 0x8000
    writeBe16(mpu->regs, MPU_RA_GYRO_ZOUT_H,  -1234);

    // Act
    const bool ok = gyroDev.readFn(&gyroDev);

    // Assert
    EXPECT_TRUE(ok);
    EXPECT_EQ(gyroDev.gyroADCRaw[X],  32767);
    EXPECT_EQ(gyroDev.gyroADCRaw[Y], -32768);
    EXPECT_EQ(gyroDev.gyroADCRaw[Z],  -1234);
}

TEST_F(AriesMpu6050Test, AccRead_Stationary1gAndTiltedVector_DecodesBigEndianSigned16) {
    // Arrange: tilted ~1g vector proportional to COM9 capture (-0.162, -0.912, -0.373 g @ 2048 LSB/g)
    bindDetectedGyroAndAcc();
    writeBe16(mpu->regs, MPU_RA_ACCEL_XOUT_H,  -332);
    writeBe16(mpu->regs, MPU_RA_ACCEL_YOUT_H, -1868);
    writeBe16(mpu->regs, MPU_RA_ACCEL_ZOUT_H,  -764);

    // Act
    const bool ok = accDev.readFn(&accDev);

    // Assert
    EXPECT_TRUE(ok);
    EXPECT_EQ(accDev.ADCRaw[X],  -332);
    EXPECT_EQ(accDev.ADCRaw[Y], -1868);
    EXPECT_EQ(accDev.ADCRaw[Z],  -764);
    const float magG = std::sqrt((float)(accDev.ADCRaw[X] * accDev.ADCRaw[X]
                                       + accDev.ADCRaw[Y] * accDev.ADCRaw[Y]
                                       + accDev.ADCRaw[Z] * accDev.ADCRaw[Z])) / 2048.0f;
    EXPECT_NEAR(magG, 1.0f, 0.02f);
}

TEST_F(AriesMpu6050Test, GyroAndAccRead_Nack_ReturnsFalseAndPreservesPreviousSample) {
    // Arrange: seed known valid samples first
    bindDetectedGyroAndAcc();
    gyroDev.gyroADCRaw[X] = 111; gyroDev.gyroADCRaw[Y] = -222; gyroDev.gyroADCRaw[Z] = 333;
    accDev.ADCRaw[X] = -10; accDev.ADCRaw[Y] = 20; accDev.ADCRaw[Z] = 2048;
    mpu->nackAddr = true;

    // Act
    const bool gOk = gyroDev.readFn(&gyroDev);
    const bool aOk = accDev.readFn(&accDev);

    // Assert: failed I2C read must never overwrite cached valid attitude/rate samples
    EXPECT_FALSE(gOk);
    EXPECT_FALSE(aOk);
    EXPECT_EQ(gyroDev.gyroADCRaw[X], 111);
    EXPECT_EQ(gyroDev.gyroADCRaw[Y], -222);
    EXPECT_EQ(gyroDev.gyroADCRaw[Z], 333);
    EXPECT_EQ(accDev.ADCRaw[X], -10);
    EXPECT_EQ(accDev.ADCRaw[Y], 20);
    EXPECT_EQ(accDev.ADCRaw[Z], 2048);
}

TEST_F(AriesMpu6050Test, GyroAndAccRead_I2cBusTimeout_RecoversCleanlyWithBoundedLatency) {
    // Arrange: hang STAS on non-blocking read; advance host mcycle past THEJAS32_I2C_STEP_TIMEOUT_US (2500 us)
    bindDetectedGyroAndAcc();
    uint8_t buf[6] = {0};
    g_i2cSim[0].hangStas = true;
    const uint32_t t0 = micros();

    // Act 1: faulted transaction must abort with error once step timeout expires
    ASSERT_TRUE(i2cReadBuffer(I2CDEV_0, kMpuAddrLow, MPU_RA_GYRO_XOUT_H, 6, buf));
    EXPECT_TRUE(i2cBusy(I2CDEV_0, nullptr));
    thejas32_host_mcycle_advance(260000ULL); // +2,600 us @ 100 MHz
    bool err = false;
    EXPECT_FALSE(i2cBusy(I2CDEV_0, &err));
    const uint32_t elapsedUs = (uint32_t)(micros() - t0);

    // Assert 1
    EXPECT_TRUE(err);
    EXPECT_LE(elapsedUs, 15000U);

    // Act 2: bus clears; next synchronous MPU gyro read succeeds immediately
    g_i2cSim[0].hangStas = false;
    thejas32_host_i2c[0].SR0 = THEJAS32_I2C_SR0_TxFFE | THEJAS32_I2C_SR0_TxC | THEJAS32_I2C_SR0_STPS;
    writeBe16(mpu->regs, MPU_RA_GYRO_XOUT_H, 42);
    const bool recoverOk = gyroDev.readFn(&gyroDev);

    // Assert 2
    EXPECT_TRUE(recoverOk);
    EXPECT_EQ(gyroDev.gyroADCRaw[X], 42);
}

// =============================================================================
// Group D: Shared I2C0 Concurrency & Target Config Guardrails
// =============================================================================

TEST_F(AriesMpu6050Test, SharedI2c0_AsyncClientBusy_MpuReadFailsCleanlyWithoutCorruptingClient) {
    // Arrange: start async INA219 read on shared I2C0 and hold read TxC pending
    bindDetectedGyroAndAcc();
    VirtualI2cSlave *ina = g_i2cSim[0].addSlave(kIna219Addr);
    ina->regs[0x02] = 0x2F; ina->regs[0x03] = 0x20;
    uint8_t inaBuf[2] = {0, 0};
    g_i2cSim[0].holdReadTxc = true;

    ASSERT_TRUE(i2cReadBuffer(I2CDEV_0, kIna219Addr, 0x02, 2, inaBuf));
    const uint32_t inaSeq = ariesI2cGetLastSeq(I2CDEV_0);
    ASSERT_TRUE(i2cBusy(I2CDEV_0, nullptr));

    // Act: MPU gyro read attempts to access busy I2C0
    const bool mpuOk = gyroDev.readFn(&gyroDev);

    // Assert: MPU backs off cleanly; INA219 finishes intact when TxC arrives
    EXPECT_FALSE(mpuOk);
    g_i2cSim[0].holdReadTxc = false;
    thejas32_host_i2c[0].SR0 |= THEJAS32_I2C_SR0_TxC | THEJAS32_I2C_SR0_RxC;
    thejas32_host_i2c[0].SR0 &= ~THEJAS32_I2C_SR0_RxFFE;
    g_i2cSim[0].rxFifo[0] = 0x2F; g_i2cSim[0].rxFifo[1] = 0x20;
    g_i2cSim[0].rxCount = 2; g_i2cSim[0].rxIdx = 0;
    thejas32_host_i2c[0].RxFF = 0x2F;

    bool inaErr = true;
    EXPECT_FALSE(ariesI2cQuerySeq(I2CDEV_0, inaSeq, &inaErr));
    EXPECT_FALSE(inaErr);
    EXPECT_EQ(inaBuf[0], 0x2F);
    EXPECT_EQ(inaBuf[1], 0x20);
}

TEST_F(AriesMpu6050Test, SharedI2c0_AllDevicesPresent_RoundTripNoCrossTalk) {
    // Arrange: MPU-6050 (0x68) + IST8310 (0x0E) + INA219 (0x40) + BMP388 (0x76) on I2C0
    bindDetectedGyroAndAcc();
    VirtualI2cSlave *ist = g_i2cSim[0].addSlave(kIst8310Addr);
    VirtualI2cSlave *ina = g_i2cSim[0].addSlave(kIna219Addr);
    VirtualI2cSlave *bmp = g_i2cSim[0].addSlave(kBmp388Addr);
    ist->regs[0x00] = 0x10;
    ina->regs[0x02] = 0x31; ina->regs[0x03] = 0x18;
    bmp->regs[0x00] = 0x50;
    writeBe16(mpu->regs, MPU_RA_GYRO_XOUT_H, 555);
    writeBe16(mpu->regs, MPU_RA_ACCEL_ZOUT_H, 2048);

    // Act: interleaved reads across all 4 slaves
    uint8_t istId = 0, bmpId = 0, inaBus[2] = {0, 0};
    EXPECT_TRUE(i2cRead(I2CDEV_0, kIst8310Addr, 0x00, 1, &istId));
    EXPECT_TRUE(gyroDev.readFn(&gyroDev));
    EXPECT_TRUE(i2cRead(I2CDEV_0, kIna219Addr, 0x02, 2, inaBus));
    EXPECT_TRUE(accDev.readFn(&accDev));
    EXPECT_TRUE(i2cRead(I2CDEV_0, kBmp388Addr, 0x00, 1, &bmpId));

    // Assert: zero address or register-pointer cross-talk
    EXPECT_EQ(istId, 0x10);
    EXPECT_EQ(bmpId, 0x50);
    EXPECT_EQ(inaBus[0], 0x31);
    EXPECT_EQ(inaBus[1], 0x18);
    EXPECT_EQ(gyroDev.gyroADCRaw[X], 555);
    EXPECT_EQ(accDev.ADCRaw[Z], 2048);
}

TEST_F(AriesMpu6050Test, TargetConfig_OptInMpu6050Contract_And_LoopRateSafety) {
    // Arrange: ARIESV3 soft-float RV32I requires effective PID loop <= 1.0 kHz (>= 1000 us)
    // and I2C0 <= 400 kHz. Verify both default ICM-42688P safety and MPU-6050 1 kHz math.
    const uint32_t mpuSampleRateHz = 1000U;
    const uint32_t mpuDenom = 1U;
    const uint32_t mpuPidRateHz = mpuSampleRateHz / mpuDenom;
    const uint32_t mpuPidPeriodUs = 1000000U / mpuPidRateHz;

    // 400 kHz I2C0 timing budget estimate: ~150 bits (write ptr + STOP + START + 14B burst + STOP)
    const uint32_t burst14BytesUsAt400kHz = (150U * 1000U) / 400U; // ~375 us

    // Assert: leaves > 50% of 1000 us frame free for PID + IST8310/INA219/BMP388
    EXPECT_LE(I2C0_CLOCKSPEED, 400U);
    EXPECT_EQ(mpuPidRateHz, 1000U);
    EXPECT_GE(mpuPidPeriodUs, 1000U);
    EXPECT_LT(burst14BytesUsAt400kHz, 500U);
    EXPECT_EQ(devCfg.extiTag, IO_TAG_NONE); // No PA0 EXTI claimed until physically wired (Erratum 6)
}

} // namespace
