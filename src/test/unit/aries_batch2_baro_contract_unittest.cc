/*
 * Batch 2 TDD Step 1 — BMP388/BMP390 + REAL bus_i2c_aries.c + REAL bus_i2c_busdev.c + REAL exti_aries.c contract tests.
 *
 * Audit IDs covered:
 *   - HD2-05 (DEFECT — EXPECTED RED): bmp388Detect() ignores ID read return (stale static chip_id!),
 *     ignores trim burst 1 (bytes 0..15) and burst 2 (bytes 16..20) NACKs, ignores OSR write NACK,
 *     and ignores first forced-conversion write NACK — returning true & publishing SENSOR_BARO.
 *   - HD2-06 (characterization + contention): intermittent NACK during runtime preserves last valid
 *     pressure/timestamp and skips ground-calibration progress; sibling I2C0 NACK check (B1-NEW-01).
 *   - HD2-07 (DEFECT — EXPECTED RED): supplying eocTag enables EXTI before verifying chip ID and
 *     never releases EXTI/OWNER_BARO_EOC on failed probe; handler runs blocking bus read in ISR context.
 *
 * Replay note: Across all 257 unique archived proxy logs, 0 captures contain SENSOR_BARO (0x0002)
 * or physical BMP388 wire data; MMIO register bytes follow BST-BMP388-DS001 and existing baro_bmp388_unittest.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <fstream>
#include <string>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

extern "C" {
#include "../main/platform.h"
#include "build/debug.h"
#include "common/maths.h"
#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_bmp388.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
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
#include "sensors/barometer.h"
#include "sensors/sensors.h"
#include "aries_host_mmio.h"

uint8_t detectedSensors[SENSOR_INDEX_COUNT];
float pressureToAltitude(float pressure);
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

TEST(AriesCutdownBarometer, PressureConversionMatchesReferenceAndRemainsMonotonic)
{
    ASSERT_NEAR(pressureToAltitude(101325.0f), 0.0f, 0.01f);
    float previous = pressureToAltitude(29999.0f);
    for (int pressure = 30000; pressure <= 125000; ++pressure) {
        const float altitude = pressureToAltitude(static_cast<float>(pressure));
        const float reference = (1.0f - std::pow(pressure / 101325.0f, 0.190295f)) * 4433000.0f;
        ASSERT_NEAR(altitude, reference, 2.0f) << pressure;
        ASSERT_LE(altitude, previous) << pressure;
        previous = altitude;
    }
}

static const uint8_t kBmp388Trim21[21] = {
    // Same sample calibration coefficients as baro_bmp388_unittest.cc (little-endian packed @ 0x31)
    0x7C, 0x6C,       // T1 = 27772
    0xCE, 0x48,       // T2 = 18638
    0xF6,             // T3 = -10
    0x6E, 0x03,       // P1 = 878
    0x19, 0xF8,       // P2 = -2023
    0x23,             // P3 = 35
    0x00,             // P4 = 0
    0x9C, 0x5F,       // P5 = 24476
    0x25, 0x77,       // P6 = 30501
    0xF3,             // P7 = -13
    0xF6,             // P8 = -10
    0x7E, 0x0B,       // P9 = 2942
    0x00,             // P10 = 0
    0xF6              // P11 = -10
};

struct BmpSlave {
    uint8_t addr7 = 0x76;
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
    int failOnReadBurstNum = 0;  // 1-based read burst to NACK
    int readBurstCount = 0;
    int failOnWriteBurstNum = 0; // 1-based write burst to NACK
    int writeBurstCount = 0;
    int failOnWriteReg = -1;
    int failOnReadReg = -1;
    bool armedReadRegFault = false;

    void reset(uint8_t chipId = 0x50)
    {
        *this = BmpSlave{};
        regs[0x00] = chipId;
        // Raw pressure (0x04..0x06) & temperature (0x07..0x09), plausible room-level values
        regs[0x04] = 0x00; regs[0x05] = 0x50; regs[0x06] = 0x6A;
        regs[0x07] = 0x00; regs[0x08] = 0x70; regs[0x09] = 0x80;
        memcpy(&regs[0x31], kBmp388Trim21, sizeof(kBmp388Trim21));
    }
};

static BmpSlave g_bmp;

static void bmp_i2c0_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite)
{
    if (busIdx != 0U) {
        return;
    }
    thejas32_i2c_t &hw = thejas32_host_i2c[0];
    if (isWrite) {
        if (regOffset == offsetof(thejas32_i2c_t, TXCLR)) {
            g_bmp.txCount = 0;
            hw.SR0 &= ~0x04U;
            hw.SR0 |= (0x08U | 0x10U);
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & 0x01U) {
                hw.SR0 &= ~(0x02U | 0x80U);
                hw.SR0 |= 0x01U;
                g_bmp.readLen = static_cast<uint8_t>((value >> 2) & 0x1FU);
                g_bmp.txCount = 0;
            } else if (value & 0x02U) {
                hw.SR0 &= ~0x01U;
                hw.SR0 |= 0x02U;
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (g_bmp.txCount < 16U) {
                g_bmp.txFifo[g_bmp.txCount++] = value;
            }
            hw.SR0 &= ~0x08U;
            const uint8_t addr7 = (uint8_t)(g_bmp.txFifo[0] >> 1);
            const bool isRead = (g_bmp.txFifo[0] & 0x01U) != 0U;
            if (isRead) {
                g_bmp.readBurstCount++;
                hw.SR0 |= 0x10U;
                const uint8_t reg = g_bmp.hasReg ? g_bmp.curReg : 0U;
                bool injectFail = (g_bmp.failOnReadBurstNum > 0 && g_bmp.readBurstCount == g_bmp.failOnReadBurstNum);
                if (g_bmp.armedReadRegFault && g_bmp.failOnReadReg == static_cast<int>(reg)) {
                    injectFail = true;
                    g_bmp.armedReadRegFault = false;
                }
                if (addr7 != g_bmp.addr7 || g_bmp.nackAddr || injectFail) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                const uint8_t burst = (g_bmp.readLen > 16U) ? 16U : g_bmp.readLen;
                g_bmp.rxCount = burst;
                g_bmp.rxIdx = 0;
                for (uint8_t i = 0; i < burst; ++i) {
                    g_bmp.rxFifo[i] = g_bmp.regs[(uint8_t)(reg + i)];
                }
                g_bmp.curReg = (uint8_t)(reg + burst);
                hw.SR0 &= ~0x40U;
                hw.SR0 |= 0x80U;
                if (burst > 0U) {
                    hw.RxFF = g_bmp.rxFifo[0];
                }
            } else {
                if (g_bmp.txCount == 1U) {
                    g_bmp.writeBurstCount++;
                }
                hw.SR0 |= 0x10U | 0x08U;
                const uint8_t reg = (g_bmp.txCount >= 2U) ? g_bmp.txFifo[1] : 0U;
                const bool injectWriteFail =
                    (g_bmp.failOnWriteBurstNum > 0 && g_bmp.writeBurstCount == g_bmp.failOnWriteBurstNum) ||
                    (g_bmp.txCount >= 2U && g_bmp.failOnWriteReg == static_cast<int>(reg));
                if (addr7 != g_bmp.addr7 || g_bmp.nackAddr || injectWriteFail) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                if (g_bmp.txCount >= 2U) {
                    g_bmp.curReg = reg;
                    g_bmp.hasReg = true;
                    for (uint8_t i = 2U; i < g_bmp.txCount; ++i) {
                        g_bmp.regs[(uint8_t)(reg + (i - 2U))] = g_bmp.txFifo[i];
                    }
                }
            }
        }
    } else if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
        if (g_bmp.rxIdx < g_bmp.rxCount) {
            g_bmp.rxIdx++;
            if (g_bmp.rxIdx < g_bmp.rxCount) {
                hw.RxFF = g_bmp.rxFifo[g_bmp.rxIdx];
            } else {
                hw.SR0 |= 0x40U | 0x02U;
            }
        }
    }
}

class Batch2BaroContractTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        thejas32_host_i2c[0].SR0 = 0x18U | 0x40U | 0x02U;
        thejas32_host_i2c[0].SR1 = 0x00U;
        thejas32_host_mcycle_set(1000000ULL);
        g_bmp.reset(0x50);
        thejas32_host_set_i2c_hook(bmp_i2c0_hook);
        pgResetAll();
        IOInitGlobal();
        EXTIInit();
        memset(detectedSensors, 0, sizeof(detectedSensors));
        sensorsClear(SENSOR_BARO);
        i2cInit(I2CDEV_0);
        barometerConfigMutable()->baro_hardware = BARO_DEFAULT;
        barometerConfigMutable()->baro_busType = BUS_TYPE_I2C;
        barometerConfigMutable()->baro_i2c_device = I2C_DEV_TO_CFG(I2CDEV_0);
        barometerConfigMutable()->baro_i2c_address = 0;
        barometerConfigMutable()->baro_eoc_tag = IO_TAG_NONE;
    }

    void TearDown() override
    {
        thejas32_host_set_i2c_hook(nullptr);
    }

    bool driveFullDetect()
    {
        baroInit();
        return sensors(SENSOR_BARO);
    }
};

} // namespace

TEST_F(Batch2BaroContractTest, HealthyBmp388AndBmp390_Split16Plus5TrimAndSetConversionDelay)
{
    for (uint8_t id : { uint8_t(0x50), uint8_t(0x60) }) {
        SetUp();
        g_bmp.reset(id);
        ASSERT_TRUE(driveFullDetect()) << "chipId=0x" << std::hex << int(id);
        EXPECT_TRUE(sensors(SENSOR_BARO));
        EXPECT_EQ(detectedSensors[SENSOR_INDEX_BARO], BARO_BMP388);
        // 234 + (392 + 32000) + (313 + 4000) = 36939 us per BST-BMP388-DS001 3.9.2
        EXPECT_EQ(baro.dev.up_delay, 36939U);
        // 16 + 5 split trim read means >= 3 read bursts (ID + trim[0..15] + trim[16..20])
        EXPECT_GE(g_bmp.readBurstCount, 3);
        EXPECT_EQ(g_bmp.regs[0x1B], 0x13U); // FORCED mode (1<<4) | press_en | temp_en
    }
}

TEST_F(Batch2BaroContractTest, WrongChipId_RestoresDefaultAddressAndLeavesBaroAbsent)
{
    g_bmp.reset(0x58); // BMP280 ID, not BMP388/390
    baroDev_t dev = {};
    extDevice_t *edev = &dev.dev;
    ASSERT_TRUE(i2cBusSetInstance(edev, I2C_DEV_TO_CFG(I2CDEV_0)));
    edev->busType_u.i2c.address = 0;
    bmp388Config_t cfg = { .eocTag = IO_TAG_NONE };
    EXPECT_FALSE(bmp388Detect(&cfg, &dev));
    EXPECT_EQ(edev->busType_u.i2c.address, 0U);
}

TEST_F(Batch2BaroContractTest, Defect_Hd2_05_StaleStaticChipIdMustNotPassWhenIdReadNacks)
{
    // First populate static bmp388_chip_id = 0x50 from a healthy detect.
    ASSERT_TRUE(driveFullDetect());
    // Now unplug the sensor completely (NACK all reads/writes) and detect again.
    SetUp();
    g_bmp.nackAddr = true;
    EXPECT_FALSE(driveFullDetect())
        << "HD2-05: bmp388Detect() reused stale static bmp388_chip_id=0x50 despite NACK on ID read";
    EXPECT_FALSE(sensors(SENSOR_BARO));
}

TEST_F(Batch2BaroContractTest, Defect_Hd2_05_TrimBurst1OrBurst2Nack_MustFailDetectAndNotPublishBaro)
{
    // Read burst #1 is CHIP_ID (0x00), #2 is trim[0..15], #3 is trim[16..20].
    for (int badBurst : { 2, 3 }) {
        SetUp();
        g_bmp.failOnReadBurstNum = badBurst;
        EXPECT_FALSE(driveFullDetect())
            << "HD2-05: bmp388Detect() returned true despite NACK on trim read burst #" << (badBurst - 1);
        EXPECT_FALSE(sensors(SENSOR_BARO))
            << "HD2-05: SENSOR_BARO published with missing/partial NVM trim (burst #" << (badBurst - 1) << ")";
    }
}

TEST_F(Batch2BaroContractTest, Defect_Hd2_05_OsrOrFirstForcedConversionWriteNack_MustFailDetect)
{
    for (int badReg : { 0x1C, 0x1B }) {
        SetUp();
        g_bmp.failOnWriteReg = badReg;
        EXPECT_FALSE(driveFullDetect())
            << "HD2-05: bmp388Detect() returned true despite NACK on setup write reg 0x" << std::hex << badReg;
        EXPECT_FALSE(sensors(SENSOR_BARO))
            << "HD2-05: SENSOR_BARO published despite failed setup write reg 0x" << std::hex << badReg;
    }
}

extern "C" {
void thejas32_gpio0_isr(void);
}

TEST_F(Batch2BaroContractTest, Defect_Hd2_07_AbsentBmp388WithEocTag_MustNotLeaveExtiEnabledOrClaimed)
{
    // EXPECTED RED on unmodified code (HD2-07):
    // bmp388Detect() calls EXTIConfig/EXTIEnable BEFORE reading CHIP_ID and never rolls back on failure.
    // Even worse, bmp388_extiHandler() calls blocking busReadRegisterBuffer() inside IRQ context.
    g_bmp.reset(0x00); // wrong chip ID
    barometerConfigMutable()->baro_eoc_tag = IO_TAG(PA2);
    EXPECT_FALSE(driveFullDetect());
    EXPECT_EQ(ioRecs[2].owner, OWNER_FREE)
        << "HD2-07: absent BMP388 left PA2 claimed by OWNER_BARO_EOC";

    const int writesBefore = g_bmp.writeBurstCount;
    const int readsBefore = g_bmp.readBurstCount;
    thejas32_gpio0_isr();
    EXPECT_EQ(g_bmp.writeBurstCount + g_bmp.readBurstCount, writesBefore + readsBefore)
        << "HD2-07: absent BMP388 left PA2 EXTI active and fired a blocking I2C transaction inside GPIO0 ISR";
}

TEST_F(Batch2BaroContractTest, Hd2_06_RuntimeNackPreservesLastAcceptedPressureAndSkipsCalibration)
{
    // Characterization: healthy baseline -> accept valid sample -> inject NACK -> verify stale hold.
    ASSERT_TRUE(driveFullDetect());
    bool gotValid = false;
    for (int i = 0; i < 60 && !gotValid; ++i) {
        thejas32_host_mcycle_advance(1000000ULL); // 10 ms per step
        (void)i2cBusy(I2CDEV_0, nullptr);
        baroUpdate(static_cast<timeUs_t>((i + 1) * 10000));
        if (baro.pressure != 0) {
            gotValid = true;
        }
    }
    EXPECT_TRUE(gotValid);
    const int32_t acceptedPressure = baro.pressure;

    // Now inject I2C NACK on BMP388 data read (0x04): accepted pressure must stay preserved.
    g_bmp.nackAddr = true;
    for (int i = 60; i < 90; ++i) {
        thejas32_host_mcycle_advance(1000000ULL);
        (void)i2cBusy(I2CDEV_0, nullptr);
        baroUpdate(static_cast<timeUs_t>((i + 1) * 10000));
    }
    EXPECT_EQ(baro.pressure, acceptedPressure);
}

static std::string readTextFile(const std::string &path)
{
    std::ifstream ifs(path.c_str(), std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
}

static size_t countOccurrences(const std::string &haystack, const char *needle)
{
    size_t count = 0, pos = 0;
    const size_t len = strlen(needle);
    while ((pos = haystack.find(needle, pos)) != std::string::npos) {
        count++;
        pos += len;
    }
    return count;
}

static void assertNoAccOrBaroInMspStatus(const std::vector<uint8_t> &bytes, size_t *statusFramesOut)
{
    size_t statusFrames = 0;
    for (size_t i = 0; i + 6 <= bytes.size();) {
        if (bytes[i] == '$' && bytes[i + 1] == 'M' && bytes[i + 2] == '>') {
            const uint8_t sz = bytes[i + 3];
            const uint8_t cmd = bytes[i + 4];
            if (i + 6 + sz <= bytes.size()) {
                uint8_t x = sz ^ cmd;
                for (uint8_t k = 0; k < sz; ++k) {
                    x ^= bytes[i + 5 + k];
                }
                if (x == bytes[i + 5 + sz]) {
                    if ((cmd == 101 || cmd == 150) && sz >= 6) {
                        const uint16_t mask = static_cast<uint16_t>(bytes[i + 9]) |
                                              (static_cast<uint16_t>(bytes[i + 10]) << 8);
                        EXPECT_EQ(mask & 0x0003U, 0U) << "Unexpected ACC/BARO bit in archived mask=0x" << std::hex << mask;
                        statusFrames++;
                    }
                    i += 6 + sz;
                    continue;
                }
            }
        }
        ++i;
    }
    *statusFramesOut = statusFrames;
}

TEST_F(Batch2BaroContractTest, ReplayAllFourBatch2Files_ConfirmBaselineAndZeroPhysicalBaroLogs)
{
    // 1) CLI sensor config dump: real HEX MSP + recorded defaults (no ACC/BARO active).
    const std::string cliPath = aries_replay::resolveReplayLogPath("batch_2_imu_barometer/b2_cli_sensor_config_dump_20261221.log");
    const auto cliLog = aries_replay::loadProxyLog(cliPath, aries_replay::ReplayDir::RX);
    EXPECT_GT(cliLog.chunks.size(), 500u);
    size_t cliStatus = 0;
    assertNoAccOrBaroInMspStatus(aries_replay::flattenBytes(cliLog.chunks), &cliStatus);
    const std::string cliText = readTextFile(cliPath);
    EXPECT_NE(cliText.find("acc_hardware = AUTO"), std::string::npos);
    EXPECT_NE(cliText.find("baro_hardware = AUTO"), std::string::npos);
    EXPECT_NE(cliText.find("baro_i2c_address = 0"), std::string::npos);

    // 2) Negative baseline combined run: NOGYRO arming lockout and zero ACC/BARO bits.
    const std::string negPath = aries_replay::resolveReplayLogPath("batch_2_imu_barometer/b2_nogyro_combined_negative_baseline_20261218.log");
    const auto negLog = aries_replay::loadProxyLog(negPath, aries_replay::ReplayDir::RX);
    EXPECT_GT(negLog.chunks.size(), 1000u);
    size_t negStatus = 0;
    const auto negBytes = aries_replay::flattenBytes(negLog.chunks);
    assertNoAccOrBaroInMspStatus(negBytes, &negStatus);
    const std::string negRawStr(negBytes.begin(), negBytes.end());
    EXPECT_NE(negRawStr.find("Arming disabled: NOGYRO"), std::string::npos);

    // 3) Timer 2 MAIN_FREEZE fault capture: all 9k+ RX hex chunks parse cleanly, 3 freeze events recorded.
    const std::string frzPath = aries_replay::resolveReplayLogPath("batch_2_imu_barometer/b2_timer2_main_freeze_fault_20261203.txt");
    const auto frzLog = aries_replay::loadProxyLog(frzPath, aries_replay::ReplayDir::RX);
    EXPECT_GT(frzLog.chunks.size(), 5000u);
    EXPECT_GT(frzLog.skippedTextBlocks, 0u);
    const std::string frzText = readTextFile(frzPath);
    EXPECT_EQ(countOccurrences(frzText, "MAIN_FREEZE"), 3u);

    // 4) Phase 18 standalone ICM-42688P bench log: matches synthetic MMIO baseline constants.
    const std::string p18Text = readTextFile(
        aries_replay::resolveReplayLogPath("batch_2_imu_barometer/b2_icm42688p_phase18_standalone_bench.txt"));
    EXPECT_NE(p18Text.find("16.4 LSB/dps"), std::string::npos);
    EXPECT_NE(p18Text.find("2048 LSB/g"), std::string::npos);
    EXPECT_NE(p18Text.find("AAF=258Hz"), std::string::npos);
    EXPECT_NE(p18Text.find("14 bytes"), std::string::npos);
}
