/*
 * Batch 4 TDD Step 1 — ADS1015 (I2C2), INA219 (I2C0), Voltage/Current/Battery contract tests.
 *
 * Audit IDs covered (real bus_i2c_aries.c + adc_aries.c + ina219_aries.c + voltage.c + current.c + battery.c):
 *   - HD4-03 (DEFECT — EXPECTED RED): ADS1015 conversion wait anchored to queued write submission,
 *     not write completion — a 1600 us delayed config write triggers an immediate stale read.
 *   - HD4-04 (DEFECT — EXPECTED RED):
 *       (a) Persistent NACK on channel 0 stalls adcCurChannel forever (starves ADC_CURRENT).
 *       (b) Sibling I2C2 completion overwrites controller-wide state.error before adc_aries consumes it.
 *   - HD4-05 (DEFECT — EXPECTED RED): Transient INA219 error while ARMED calls batteryDisconnect(),
 *     clearing batteryCellCount to 0 and leaving it 0 after healthy voltage returns.
 *   - HD4-06 (DEFECT — EXPECTED RED): ariesIna219Init() never writes continuous mode (0x399F) to
 *     CONFIG_REG (0x00), so a module retained in power-down (0x3998) never wakes.
 *   - HD4-07 (DEFECT — EXPECTED RED):
 *       (a) 10 A * 3 s overflows signed 32-bit `amperageLatest * lastUpdateAt` (negative mAh!).
 *       (b) Returning early while batteryCellCount==0 skips updating ibatLastServiced, charging the
 *           entire missing gap on pack reacquisition.
 */

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

extern "C" {
#include "../main/platform.h"
#include "build/debug.h"
#include "common/filter.h"
#include "common/maths.h"
#include "config/config.h"
#include "config/feature.h"
#include "drivers/adc.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/io.h"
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
#include "platform/ARIES/include/platform/adc_aries.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "platform/i2c_aries.h"
#include "platform/ina219_aries.h"
#include "sensors/battery.h"
#include "sensors/current.h"
#include "sensors/sensors.h"
#include "sensors/voltage.h"
#include "aries_host_mmio.h"

PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);

uint8_t detectedSensors[SENSOR_INDEX_COUNT];
void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void schedulerIgnoreTaskExecTime(void) {}
void schedulerIgnoreTaskStateTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
void schedulerSetNextStateTime(timeDelta_t) {}
void ledSet(int, bool) {}
bool isEepromWriteInProgress(void) { return false; }
uint16_t getVrefMv(void) { return 3300U; }
void changePidProfileFromCellCount(uint8_t) {}
bool mixerIsOutputSaturated(int, float) { return false; }
float getMotorMixRange(void) { return 0.0f; }
bool isMotorProtocolEnabled(void) { return true; }
bool spiSetBusInstance(extDevice_t *, uint32_t) { return false; }
bool spiWriteRegRB(const extDevice_t *, uint8_t, uint8_t) { return false; }
bool spiReadRegMskBufRB(const extDevice_t *, uint8_t, uint8_t *, uint8_t) { return false; }
void spiBusDeviceRegister(const extDevice_t *) {}
}

namespace {

struct SimBus {
    uint8_t addr7 = 0;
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
    bool holdTxc = false;
    uint16_t lastWrittenCfg = 0;
    std::vector<uint16_t> cfgWrites;
    int readCount = 0;
    int writeCount = 0;
    uint8_t failOnCfgMux = 0xFF; // upper nibble of cfg[0] to NACK (e.g., 0xC0 for AIN0)

    void reset(uint8_t addr)
    {
        *this = SimBus{};
        addr7 = addr;
    }
};

static SimBus g_bus[3]; // 0=INA219 @ 0x40, 2=ADS1015 @ 0x48

static void b4_i2c_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite)
{
    if (busIdx >= 3U) {
        return;
    }
    SimBus &s = g_bus[busIdx];
    thejas32_i2c_t &hw = thejas32_host_i2c[busIdx];
    if (isWrite) {
        if (regOffset == offsetof(thejas32_i2c_t, TXCLR)) {
            s.txCount = 0;
            hw.SR0 &= ~0x04U;
            hw.SR0 |= (0x08U | 0x10U);
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, CR)) {
            if (value & 0x01U) {
                hw.SR0 &= ~(0x02U | 0x80U);
                hw.SR0 |= 0x01U;
                s.readLen = static_cast<uint8_t>((value >> 2) & 0x1FU);
                s.txCount = 0;
            } else if (value & 0x02U) {
                hw.SR0 &= ~0x01U;
                hw.SR0 |= 0x02U;
            }
            return;
        }
        if (regOffset == offsetof(thejas32_i2c_t, TxFF)) {
            if (s.txCount < 16U) {
                s.txFifo[s.txCount++] = value;
            }
            hw.SR0 &= ~0x08U;
            const uint8_t addr7 = static_cast<uint8_t>(s.txFifo[0] >> 1);
            const bool isRead = (s.txFifo[0] & 0x01U) != 0U;
            if (isRead) {
                s.readCount++;
                hw.SR0 |= 0x10U;
                if (addr7 != s.addr7 || s.nackAddr) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                const uint8_t reg = s.hasReg ? s.curReg : 0U;
                const uint8_t burst = (s.readLen > 16U) ? 16U : s.readLen;
                s.rxCount = burst;
                s.rxIdx = 0;
                for (uint8_t i = 0; i < burst; ++i) {
                    s.rxFifo[i] = s.regs[static_cast<uint8_t>(reg + i)];
                }
                hw.SR0 &= ~0x40U;
                hw.SR0 |= 0x80U;
                if (burst > 0U) {
                    hw.RxFF = s.rxFifo[0];
                }
            } else {
                if (s.txCount == 1U) {
                    s.writeCount++;
                }
                if (s.holdTxc) {
                    hw.SR0 &= ~0x10U; // hold TxC low until released
                } else {
                    hw.SR0 |= 0x10U | 0x08U;
                }
                if (addr7 != s.addr7 || s.nackAddr) {
                    hw.SR1 |= 0x01U;
                    hw.SR0 |= 0x02U;
                    return;
                }
                hw.SR1 &= ~0x01U;
                if (s.txCount >= 2U) {
                    const uint8_t reg = s.txFifo[1];
                    s.curReg = reg;
                    s.hasReg = true;
                    for (uint8_t i = 2U; i < s.txCount; ++i) {
                        s.regs[static_cast<uint8_t>(reg + (i - 2U))] = s.txFifo[i];
                    }
                    if (busIdx == 2U && reg == ADS1015_REG_POINTER_CONFIG && s.txCount >= 4U) {
                        const uint16_t cfg = (static_cast<uint16_t>(s.txFifo[2]) << 8) | s.txFifo[3];
                        s.lastWrittenCfg = cfg;
                        s.cfgWrites.push_back(cfg);
                        if (s.failOnCfgMux != 0xFF && (s.txFifo[2] & 0xF0U) == s.failOnCfgMux) {
                            hw.SR1 |= 0x01U;
                            hw.SR0 |= 0x02U;
                            return;
                        }
                    }
                }
            }
        }
    } else if (regOffset == offsetof(thejas32_i2c_t, RxFF)) {
        if (s.rxIdx < s.rxCount) {
            s.rxIdx++;
            if (s.rxIdx < s.rxCount) {
                hw.RxFF = s.rxFifo[s.rxIdx];
            } else {
                hw.SR0 |= 0x40U | 0x02U;
            }
        }
    }
}

class Batch4BatteryContractTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        thejas32_host_mcycle_set(10000000ULL);
        for (int i = 0; i < 3; ++i) {
            thejas32_host_i2c[i].SR0 = 0x18U | 0x40U | 0x02U;
            thejas32_host_i2c[i].SR1 = 0x00U;
        }
        g_bus[0].reset(ARIES_INA219_ADDRESS);
        g_bus[2].reset(ADS1015_I2C_ADDR);
        // Valid 4S INA219 reading: 15.908 V -> (raw >> 3) * 4 = 15908 -> raw = (3977 << 3) | 0x02 = 0x7C4A
        g_bus[0].regs[0x00] = 0x39; g_bus[0].regs[0x01] = 0x9F;
        g_bus[0].regs[0x02] = 0x7C; g_bus[0].regs[0x03] = 0x4A;
        // Valid ADS1015 conversion @ 1.0 V (500 LSB << 4 = 0x1F40)
        g_bus[2].regs[0x00] = 0x1F; g_bus[2].regs[0x01] = 0x40;

        thejas32_host_set_i2c_hook(b4_i2c_hook);
        pgResetAll();
        IOInitGlobal();
        armingFlags = 0;
        i2cInit(I2CDEV_0);
        i2cInit(I2CDEV_2);
        adcConfigMutable()->vbat.enabled = true;
        adcConfigMutable()->current.enabled = true;
        batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_ADC;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_ADC;
        adcInit(adcConfig());
        ariesIna219Init();
        batteryInit();
    }

    void TearDown() override
    {
        thejas32_host_set_i2c_hook(nullptr);
    }
};

} // namespace

TEST_F(Batch4BatteryContractTest, Defect_Hd4_03_Ads1015MustWaitFullConvIntervalAfterWriteCompletes)
{
    // EXPECTED RED on unmodified code (HD4-03):
    // Delay config write completion to t=11600 us (> 1000 us ADS1015_CONV_WAIT_US after t=10000).
    // At t=11600 us, adc_aries.c must NOT immediately issue the conversion read before waiting
    // ADS1015_CONV_WAIT_US from actual write completion (t >= 12600 us).
    g_bus[2].holdTxc = true;
    thejas32_host_mcycle_set(10000ULL * 100ULL);
    ariesAdcUpdate(10000U); // queues config write @ 10000 us
    ASSERT_EQ(g_bus[2].writeCount, 1);

    // Hold bus busy until 11600 us, then let write complete cleanly.
    thejas32_host_mcycle_set(11500ULL * 100ULL);
    ariesAdcUpdate(11500U);
    g_bus[2].holdTxc = false;
    thejas32_host_i2c[2].SR0 |= 0x10U | 0x08U;
    const int readsBeforeCompletion = g_bus[2].readCount;
    thejas32_host_mcycle_set(11600ULL * 100ULL);
    ariesAdcUpdate(11600U); // write completes now
    thejas32_host_mcycle_set(11700ULL * 100ULL);
    ariesAdcUpdate(11700U); // only 100 us after write completion!
    EXPECT_EQ(g_bus[2].readCount, readsBeforeCompletion)
        << "HD4-03: ADS1015 started CONVERT read immediately after delayed config write completed";
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_04_PersistentChannel0NackMustAdvanceToChannel1)
{
    // EXPECTED RED on unmodified code (HD4-04):
    // NACK every AIN0 (MUX=0x40 -> byte0=0xC4) config write while AIN1 (0xD4) stays healthy.
    // Unmodified adc_aries.c never advances adcCurChannel on error, starving ADC_CURRENT forever.
    g_bus[2].failOnCfgMux = 0xC0U;
    timeUs_t t = 10000U;
    for (int i = 0; i < 40; ++i) {
        ariesAdcUpdate(t);
        t += 20000U;
    }
    EXPECT_TRUE(adcIsChannelValid(ADC_CURRENT))
        << "HD4-04: persistent NACK on ADC_BATTERY (AIN0) permanently starved ADC_CURRENT (AIN1)";
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_06_Ina219InitMustWriteContinuousModeConfig)
{
    // EXPECTED RED on unmodified code (HD4-06):
    // Module retained in power-down mode (0x3998, MODE=0) must be reconfigured on init.
    g_bus[0].regs[0x00] = 0x39; g_bus[0].regs[0x01] = 0x98;
    g_bus[0].writeCount = 0;
    ariesIna219Init();
    for (int i = 0; i < 10; ++i) {
        ariesIna219Update(static_cast<timeUs_t>(10000U + i * 10000U));
    }
    EXPECT_NE(g_bus[0].regs[0x01] & 0x07U, 0U)
        << "HD4-06: INA219 remained in power-down mode (0x00) because init never writes continuous mode";
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_05_ArmedTransientIna219ErrorMustNotDropCellCount)
{
    // EXPECTED RED on unmodified code (HD4-05):
    // Establish healthy 4S pack while disarmed, arm, inject ONE transient I2C0 error, then recover.
    timeUs_t t = 100000U;
    for (int i = 0; i < 30; ++i) {
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        voltageMeterADCRefresh();
        batteryUpdateVoltage(t);
        batteryUpdatePresence();
        t += 60000U;
    }
    ASSERT_GT(getBatteryCellCount(), 0U);
    ENABLE_ARMING_FLAG(ARMED);

    // One transient NACK while armed
    g_bus[0].nackAddr = true;
    for (int i = 0; i < 4; ++i) {
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        voltageMeterADCRefresh();
        batteryUpdateVoltage(t);
        t += 60000U;
    }
    // Recover healthy reads
    g_bus[0].nackAddr = false;
    for (int i = 0; i < 15; ++i) {
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        voltageMeterADCRefresh();
        batteryUpdateVoltage(t);
        t += 60000U;
    }
    EXPECT_GT(getBatteryVoltage(), 1400U);
    EXPECT_GT(getBatteryCellCount(), 0U)
        << "HD4-05: transient INA219 error while ARMED wiped batteryCellCount to 0 until disarm";
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_07_CurrentIntegration10AOver3sMustNotOverflowInt32)
{
    // EXPECTED RED on unmodified code (HD4-07):
    // Drive ADC_CURRENT valid at ~10+ A (scale=400, raw=4095 -> ~82.5 A or raw=1200 -> ~24 A).
    // 1000 cA * 3,000,000 us = 3,000,000,000 > INT32_MAX (2,147,483,647) -> negative mAh!
    g_bus[2].regs[0x00] = 0x3F; g_bus[2].regs[0x01] = 0xF0; // high current raw
    timeUs_t t = 10000U;
    for (int i = 0; i < 30; ++i) {
        ariesAdcUpdate(t);
        t += 5000U;
    }
    ASSERT_TRUE(adcIsChannelValid(ADC_CURRENT));
    currentMeterADCInit();
    currentMeterADCRefresh(3000000); // 3.0 s elapsed interval
    currentMeter_t m = {};
    currentMeterADCRead(&m);
    ASSERT_GT(m.amperageLatest, 1000); // > 10 A in centiamps
    EXPECT_GT(m.mAhDrawn, 0)
        << "HD4-07: signed 32-bit overflow in (amperageLatest * lastUpdateAt) yielded mAh=" << m.mAhDrawn;
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_04_SiblingI2c2CompletionMustNotOverwriteAdcError)
{
    // EXPECTED RED on unmodified code (HD4-04 part b):
    // Start an ADS1015 config write that NACKs, then before ariesAdcUpdate() polls i2cBusy(),
    // a sibling I2C2 client completes a healthy transfer clearing controller-wide state.error.
    // Because adc_aries.c does not use ariesI2cQuerySeq(), it mistakes the sibling's OK for its own!
    g_bus[2].nackAddr = true;
    ariesAdcUpdate(10000U); // queues AIN0 config write -> NACK sets state.error=true, busy=false
    ASSERT_TRUE(i2cBusy(I2CDEV_2, nullptr) == false);

    // Simulate healthy sibling transfer on I2C2 @ 0x49 clearing controller-wide state.error.
    g_bus[2].nackAddr = false;
    g_bus[2].addr7 = 0x49;
    uint8_t dummy[2] = {};
    ASSERT_TRUE(i2cRead(I2CDEV_2, 0x49, 0x00, 2, dummy));
    g_bus[2].addr7 = ADS1015_I2C_ADDR;

    // Now let adc_aries poll: must detect ITS OWN write failed instead of advancing to WAIT_CONV
    // and immediately firing a CONVERT read against the failed write!
    const int readsBefore = g_bus[2].readCount;
    ariesAdcUpdate(12000U);
    ariesAdcUpdate(14000U);
    EXPECT_FALSE(adcIsChannelValid(ADC_BATTERY));
    EXPECT_EQ(g_bus[2].readCount, readsBefore)
        << "HD4-04b: sibling I2C2 OK cleared controller-wide state.error and masked ADS1015 write NACK";
}

TEST_F(Batch4BatteryContractTest, Defect_Hd4_07_CellCountZeroGapMustNotChargeMissingInterval)
{
    // EXPECTED RED on unmodified code (HD4-07 part b):
    // While batteryCellCount == 0, batteryUpdateCurrentMeter() returns without updating ibatLastServiced.
    // Reacquiring a 4S pack 1.5 s later charges the entire 1.5 s missing gap in one tick!
    // Stay well above any prior test's static ibatLastServiced so the gap is unambiguous.
    g_bus[2].regs[0x00] = 0x3F; g_bus[2].regs[0x01] = 0xF0; // high current (~82 A)
    timeUs_t t = 50000000U;
    for (int i = 0; i < 30; ++i) {
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesAdcUpdate(t);
        t += 5000U;
    }
    ASSERT_TRUE(adcIsChannelValid(ADC_CURRENT));
    currentMeterADCInit();
    // Stay disconnected (cellCount == 0) for 1.5 seconds while calling batteryUpdateCurrentMeter().
    for (int i = 0; i < 15; ++i) {
        batteryUpdateCurrentMeter(t);
        t += 100000U;
    }
    // Establish 4S pack and tick once at +60 ms after previous call.
    for (int i = 0; i < 30; ++i) {
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        voltageMeterADCRefresh();
        batteryUpdateVoltage(t);
        batteryUpdatePresence();
        t += 60000U;
    }
    ASSERT_GT(getBatteryCellCount(), 0U);
    batteryUpdateCurrentMeter(t);
    const int32_t mAhAfterFirst = getMAhDrawn();
    // Single 60 ms tick should add < 5 mAh even at ~82 A; charging the missing multi-second gap explodes it.
    EXPECT_LT(mAhAfterFirst, 5)
        << "HD4-07b: cellCount==0 gap charged missing interval on first tick (mAh=" << mAhAfterFirst << ")";
}

namespace {

static size_t replayIna219BusWords(const char *relPath, size_t minSamples)
{
    const std::string fullPath = aries_replay::resolveReplayLogPath(relPath);
    std::ifstream ifs(fullPath.c_str());
    if (!ifs.good()) {
        return 0;
    }
    std::string line;
    size_t count = 0;
    timeUs_t t = 200000U;
    ariesIna219Init();
    while (std::getline(ifs, line)) {
        const size_t pos = line.find("bus[0x02]=");
        if (pos == std::string::npos) {
            continue;
        }
        unsigned hi = 0, lo = 0;
        unsigned intPart = 0, fracPart = 0;
        char unit = '\0';
        if (sscanf(line.c_str() + pos, "bus[0x02]=0x%x 0x%x | %u.%2u %c", &hi, &lo, &intPart, &fracPart, &unit) != 5 ||
            unit != 'V') {
            continue;
        }
        const float loggedV = static_cast<float>(intPart) + static_cast<float>(fracPart) * 0.01f;
        g_bus[0].regs[0x02] = static_cast<uint8_t>(hi);
        g_bus[0].regs[0x03] = static_cast<uint8_t>(lo);
        g_bus[0].nackAddr = false;
        t += 100000U;
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        t += 10000U;
        thejas32_host_mcycle_set(static_cast<uint64_t>(t) * 100ULL);
        ariesIna219Update(t);
        const ariesIna219Sample_t s = ariesIna219GetSample(t);
        if (s.status == ARIES_INA219_READY) {
            const float gotV = static_cast<float>(s.millivolts) * 0.001f;
            EXPECT_NEAR(gotV, loggedV, 0.02f) << relPath << " sample=" << count;
            count++;
        }
    }
    EXPECT_GE(count, minSamples) << relPath;
    return count;
}

static size_t countMspBatteryReplies(const char *relPath, size_t *bat130Out, size_t *analog110Out)
{
    const auto log = aries_replay::loadProxyLog(aries_replay::resolveReplayLogPath(relPath), aries_replay::ReplayDir::RX);
    const auto bytes = aries_replay::flattenBytes(log.chunks);
    size_t b130 = 0, a110 = 0;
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
                    if (cmd == 130) {
                        b130++;
                    } else if (cmd == 110) {
                        a110++;
                    }
                    i += 6 + sz;
                    continue;
                }
            }
        }
        ++i;
    }
    if (bat130Out) *bat130Out = b130;
    if (analog110Out) *analog110Out = a110;
    return b130 + a110;
}

} // namespace

TEST_F(Batch4BatteryContractTest, RealLogReplay_AllTenBatteryAndIna219Files)
{
    // 1-3) Standalone INA219 raw bus[0x02] register replays through real ariesIna219Update()
    replayIna219BusWords("batch_4_battery_esc/b4_ina219_standalone_live_pack_20261218.log", 10u);
    replayIna219BusWords("batch_4_battery_esc/b4_ina219_zero_volt_healthy_i2c0_20261217.log", 100u);
    replayIna219BusWords("batch_4_battery_esc/b4_ina219_low_volt_soak_20261217.log", 500u);

    // 4) Post-fix combined INA219: 74 numeric samples + MSP battery replies
    {
        size_t b130 = 0, a110 = 0;
        const char *rel = "batch_4_battery_esc/b4_ina219_combined_post_fix_20261218.log";
        EXPECT_GT(countMspBatteryReplies(rel, &b130, &a110), 10u) << rel;
        replayIna219BusWords(rel, 50u);
    }

    // 5-7) Starvation & I2C0 error storm fault logs record `bus[0x02]=unavailable` (0 numeric words)
    struct UnavailCase { const char *rel; size_t minUnavail; };
    const UnavailCase unavailCases[] = {
        { "batch_4_battery_esc/b4_ina219_i2c0_starvation_short_fault_20261218.log", 10u },
        { "batch_4_battery_esc/b4_ina219_i2c0_starvation_long_fault_20261218.log", 500u },
        { "batch_4_battery_esc/b4_ina219_i2c0_error_storm_20261221.log", 100u },
    };
    for (const auto &c : unavailCases) {
        size_t b130 = 0, a110 = 0;
        EXPECT_GT(countMspBatteryReplies(c.rel, &b130, &a110), 10u) << c.rel;
        std::ifstream ifs(aries_replay::resolveReplayLogPath(c.rel).c_str(), std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        size_t unavail = 0, pos = 0;
        while ((pos = text.find("bus[0x02]=unavailable", pos)) != std::string::npos) {
            unavail++;
            pos += 21;
        }
        EXPECT_GE(unavail, c.minUnavail) << c.rel;
    }

    // 8-10) ADS1015 clean soak, high-volume soak, and I2C2 error burst fault
    for (const char *rel : {
        "batch_4_battery_esc/b4_ads1015_zero_crc_clean_soak_20261212.log",
        "batch_4_battery_esc/b4_ads1015_battery_soak_20261216.log",
        "batch_4_battery_esc/b4_ads1015_i2c2_error_burst_fault.log",
    }) {
        size_t b130 = 0, a110 = 0;
        EXPECT_GT(countMspBatteryReplies(rel, &b130, &a110), 100u) << rel;
    }
}
