#include <cstdint>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "config/config.h"
#include "drivers/adc.h"
#include "drivers/bus_i2c.h"
#include "drivers/sound_beeper.h"
#include "fc/runtime_config.h"
#include "io/beeper.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "platform/ina219_aries.h"
#include "sensors/battery.h"
#include "sensors/voltage_ids.h"

PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
}

namespace {

struct I2cFixture {
    bool busy = false;
    bool busyReleaseOnPoll = false;
    uint32_t busyPollsBeforeRelease = 0;
    bool complete = false;
    bool error = false;
    uint8_t *rx = nullptr;
    uint32_t submitted = 0;
    uint32_t completed = 0;
    uint32_t queried = 0;
    unsigned readAttempts = 0;
    unsigned requests = 0;
    unsigned writeRequests = 0;
    unsigned polls = 0;
    uint8_t reg = 0;
    uint8_t lastWrite[2] = {};
} bus;

timeUs_t now;
unsigned adcReads;

class AriesIna219BatteryTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        bus = {};
        now = 0;
        adcReads = 0;
        stateFlags = flightModeFlags = armingFlags = 0;
        pgResetAll();
        batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_ADC;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_NONE;
        ariesIna219Init();
        // HD4-06: complete initial 0x399F continuous-mode config write before resetting counters.
        ariesIna219Update(now);
        EXPECT_EQ(bus.writeRequests, 1U);
        EXPECT_EQ(bus.reg, ARIES_INA219_CONFIG_REG);
        EXPECT_EQ(bus.lastWrite[0], 0x39U);
        EXPECT_EQ(bus.lastWrite[1], 0x9FU);
        bus.complete = true;
        bus.error = false;
        bus.completed = bus.submitted;
        ariesIna219Update(now);
        bus.readAttempts = 0;
        bus.requests = 0;
        bus.polls = 0;
        bus.queried = 0;
        bus.complete = false;
        bus.reg = 0;
        batteryInit();
    }

    void finish(uint16_t raw, bool error = false)
    {
        ASSERT_NE(bus.rx, nullptr);
        bus.rx[0] = raw >> 8;
        bus.rx[1] = raw & 0xff;
        bus.complete = true;
        bus.error = error;
        bus.completed = bus.submitted;
        ariesIna219Update(++now);
    }

    void publish(uint16_t raw, bool error = false)
    {
        ariesIna219Update(now);
        ASSERT_EQ(bus.reg, 0x02);
        finish(raw, error);
    }

    void settle(uint16_t raw)
    {
        for (unsigned i = 0; i < 60; ++i) {
            now += 50000;
            publish(raw);
            batteryUpdateVoltage(now);
            batteryUpdatePresence();
            batteryUpdateStates(now);
        }
    }
};

} // namespace

extern "C" {

timeUs_t micros(void) { return now; }
timeMs_t millis(void) { return now / 1000U; }
uint16_t getVrefMv(void) { return 3300; }
uint16_t adcGetValue(adcSource_e) { ++adcReads; return 4095; }
bool adcIsChannelValid(adcSource_e) { return true; }
void beeper(beeperMode_e) {}
void changePidProfileFromCellCount(uint8_t) {}
void schedulerIgnoreTaskExecTime(void) {}
void ariesI2cRequestTurn(i2cDevice_e, uint8_t) {}
bool isEepromWriteInProgress(void) { return false; }
bool isMotorProtocolEnabled(void) { return true; }
bool mixerIsOutputSaturated(int, float) { return false; }
float getMotorMixRange(void) { return 0.0f; }

bool i2cWriteBuffer(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t len, uint8_t *tx)
{
    EXPECT_EQ(device, I2CDEV_0);
    EXPECT_EQ(addr, 0x40);
    EXPECT_EQ(reg, 0x00);
    EXPECT_EQ(len, 2);
    if (bus.busy) {
        return false;
    }
    ++bus.writeRequests;
    ++bus.submitted;
    bus.reg = reg;
    bus.lastWrite[0] = tx[0];
    bus.lastWrite[1] = tx[1];
    bus.complete = false;
    return true;
}

bool i2cReadBuffer(i2cDevice_e device, uint8_t addr, uint8_t reg, uint8_t len, uint8_t *rx)
{
    EXPECT_EQ(device, I2CDEV_0);
    EXPECT_EQ(addr, 0x40);
    EXPECT_TRUE(reg == 0x00 || reg == 0x02);
    EXPECT_EQ(len, 2);
    ++bus.readAttempts;
    if (bus.busy) {
        return false;
    }
    ++bus.requests;
    ++bus.submitted;
    bus.reg = reg;
    bus.rx = rx;
    bus.complete = false;
    return true;
}

bool i2cBusy(i2cDevice_e device, bool *error)
{
    EXPECT_EQ(device, I2CDEV_0);
    ++bus.polls;
    if (bus.busy && bus.busyReleaseOnPoll) {
        if (bus.busyPollsBeforeRelease > 0) {
            --bus.busyPollsBeforeRelease;
        } else {
            bus.busy = false;
        }
    }
    if (error) {
        *error = false;
    }
    return bus.busy;
}

uint32_t ariesI2cGetLastSeq(i2cDevice_e) { return bus.submitted; }

bool ariesI2cQuerySeq(i2cDevice_e device, uint32_t sequence, bool *error)
{
    EXPECT_EQ(device, I2CDEV_0);
    bus.queried = sequence;
    if (!bus.complete) {
        return true;
    }
    *error = bus.error || sequence != bus.completed;
    bus.rx = nullptr;
    return false;
}

} // extern "C"

TEST_F(AriesIna219BatteryTest, StartupWithoutSensorNeverUsesAnalogInputOrClaimsBatteryPresent)
{
    batteryUpdateVoltage(now);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);
    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_WAITING);

    publish(0xffff, true);
    batteryUpdateVoltage(now);

    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_I2C_ERROR);
    EXPECT_EQ(ariesIna219GetSample(now).reads, 0U);
    EXPECT_EQ(getBatteryCellCount(), 0);
    EXPECT_EQ(getBatteryVoltageLatest(), 0);
    EXPECT_EQ(adcReads, 0U);
}

TEST_F(AriesIna219BatteryTest, DecodesBigEndianRawWordAndExcludesStatusBitsFromVoltage)
{
    const struct {
        uint16_t raw, millivolts, centivolts;
    } samples[] = {{0x0002, 0, 0}, {0x19b2, 3288, 329}, {0x7e93, 16200, 1620}, {0xcb22, 26000, 2600}};

    for (const auto &sample : samples) {
        SCOPED_TRACE(sample.raw);
        now += 50000;
        publish(sample.raw);
        batteryUpdateVoltage(now);

        const auto observed = ariesIna219GetSample(now);
        EXPECT_EQ(observed.status, ARIES_INA219_READY);
        EXPECT_EQ(observed.raw, sample.raw);
        EXPECT_EQ(observed.millivolts, sample.millivolts);
        EXPECT_EQ(getBatteryVoltageLatest(), sample.centivolts);
    }
    EXPECT_EQ(ariesIna219GetSample(now).reads, 4U);
    EXPECT_EQ(adcReads, 0U);
}

TEST_F(AriesIna219BatteryTest, PendingAndOutOfRangeWordsCannotRefreshAValidReading)
{
    publish(0x7e92);
    ASSERT_EQ(ariesIna219GetSample(now).reads, 1U);

    const uint16_t invalidWords[] = {0x7e90, 0xcb2a, 0xffff};
    for (const uint16_t raw : invalidWords) {
        SCOPED_TRACE(raw);
        now += 50000;
        publish(raw);
        batteryUpdateVoltage(now);

        const auto sample = ariesIna219GetSample(now);
        EXPECT_EQ(sample.status, raw == 0x7e90 ? ARIES_INA219_NOT_READY : ARIES_INA219_INVALID);
        EXPECT_EQ(sample.reads, 1U);
        EXPECT_EQ(getBatteryVoltage(), 0);
        EXPECT_EQ(getBatteryVoltageLatest(), 0);
        EXPECT_EQ(getBatteryCellCount(), 0);
    }
}

TEST_F(AriesIna219BatteryTest, SharedBusAndForeignCompletionDoNotPublishAnotherDevicesBytes)
{
    bus.busy = true;
    ariesIna219Update(now);
    EXPECT_EQ(bus.requests, 0U);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_WAITING);

    bus.busy = false;
    ariesIna219Update(++now);
    ASSERT_EQ(bus.requests, 1U);
    const uint32_t ours = bus.submitted;
    ariesIna219Update(++now);
    EXPECT_EQ(bus.queried, ours);
    EXPECT_EQ(ariesIna219GetSample(now).reads, 0U);

    bus.rx[0] = 0x7e;
    bus.rx[1] = 0x92;
    bus.complete = true;
    bus.completed = ++bus.submitted;
    ariesIna219Update(++now);

    EXPECT_EQ(bus.queried, ours);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_I2C_ERROR);
    EXPECT_EQ(ariesIna219GetSample(now).reads, 0U);
    ariesIna219Update(now + 10000);
    EXPECT_EQ(bus.requests, 1U);
}

TEST_F(AriesIna219BatteryTest, StaleReadingClearsBothMetersAndCellCountAcrossClockWrap)
{
    now = UINT32_MAX - 3200000U;
    settle(0x7e92);
    ASSERT_EQ(getBatteryCellCount(), 4);
    ASSERT_GT(getBatteryVoltage(), 1610);
    const auto sample = ariesIna219GetSample(now);

    bus.busy = true;
    now += 249999;
    ariesIna219Update(now);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
    now += 1;
    batteryUpdateVoltage(now);

    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_STALE);
    EXPECT_EQ(ariesIna219GetSample(now).reads, sample.reads);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);
    EXPECT_EQ(getBatteryCellCount(), 0);
    EXPECT_EQ(getBatteryVoltage(), 0);
    voltageMeter_t meter{};
    voltageMeterRead(VOLTAGE_METER_ID_BATTERY_1, &meter);
    EXPECT_EQ(meter.displayFiltered, 0);
    EXPECT_EQ(meter.unfiltered, 0);

    bus.busy = false;
    settle(0x7e92);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
    EXPECT_EQ(getBatteryCellCount(), 4);
    EXPECT_EQ(getBatteryState(), BATTERY_OK);
}

TEST_F(AriesIna219BatteryTest, TransportFailureAfterValidPackClearsReadingAndRecoveryUsesValidZero)
{
    settle(0x7e92);
    ASSERT_EQ(getBatteryCellCount(), 4);

    now += 50000;
    publish(0x7e92, true); // Simulates an abort after data had already entered the RX buffer.
    batteryUpdateVoltage(now);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_I2C_ERROR);
    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);
    EXPECT_EQ(getBatteryCellCount(), 0);

    now += 50000;
    publish(0x0002);
    batteryUpdateVoltage(now);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
    EXPECT_EQ(ariesIna219GetSample(now).millivolts, 0);
    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(getBatteryCellCount(), 0);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);
}

TEST_F(AriesIna219BatteryTest, BothVoltageConsumersUseFixedScalingAndAnalogCurrentRemainsIndependent)
{
    voltageSensorADCConfigMutable(VOLTAGE_SENSOR_ADC_VBAT)->vbatscale = 0;
    batteryConfigMutable()->currentMeterSource = CURRENT_METER_ADC;
    batteryInit();

    settle(0x7e92);
    voltageMeter_t meter{};
    voltageMeterRead(VOLTAGE_METER_ID_BATTERY_1, &meter);
    batteryUpdateCurrentMeter(now);

    EXPECT_EQ(getBatteryVoltage(), 1620);
    EXPECT_EQ(getBatteryVoltage(), meter.displayFiltered);
    EXPECT_EQ(getBatteryVoltageLatest(), meter.unfiltered);
    EXPECT_EQ(getBatteryCellCount(), 4);
    EXPECT_GT(getAmperageLatest(), 0);
    EXPECT_EQ(adcReads, 1U);
}

TEST_F(AriesIna219BatteryTest, ValidZeroWithSensorConnectedReleasesAnExistingBattery)
{
    settle(0x7e92);
    ASSERT_EQ(getBatteryCellCount(), 4);
    const unsigned previousReads = ariesIna219GetSample(now).reads;

    now += 50000;
    publish(0x0002);
    batteryUpdateVoltage(now);

    EXPECT_GT(ariesIna219GetSample(now).reads, previousReads);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
    EXPECT_EQ(getBatteryVoltageLatest(), 0);
    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);
    EXPECT_EQ(getBatteryCellCount(), 0);
}

TEST_F(AriesIna219BatteryTest, SamplesAreRateLimitedEvenWithAResponsiveBus)
{
    publish(0x7e92);
    ASSERT_EQ(bus.requests, 1U);
    const unsigned initialPolls = bus.polls;

    while (now < 49999) {
        ariesIna219Update(++now);
    }
    EXPECT_EQ(bus.polls, initialPolls);
    EXPECT_EQ(bus.readAttempts, 1U);
    EXPECT_EQ(bus.requests, 1U);
    EXPECT_EQ(ariesIna219GetSample(now).reads, 1U);

    ariesIna219Update(++now);
    EXPECT_EQ(bus.requests, 2U);
    EXPECT_EQ(ariesIna219GetSample(now).reads, 1U);
}

TEST_F(AriesIna219BatteryTest, ValidZeroWhileArmedStillTriggersTheNormalLowVoltageState)
{
    settle(0x7e92);
    ASSERT_EQ(getBatteryCellCount(), 4);
    armingFlags |= ARMED;

    now += 50000;
    publish(0x0002);
    batteryUpdateVoltage(now);
    batteryUpdateStates(now);
    batteryUpdateStates(now);

    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(getBatteryCellCount(), 4);
    EXPECT_EQ(getVoltageState(), BATTERY_CRITICAL);
}

TEST_F(AriesIna219BatteryTest, DisablingVoltageMeterHidesLastSampleFromBothConsumers)
{
    settle(0x7e92);
    ASSERT_EQ(getBatteryVoltage(), 1620);

    batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_NONE;
    batteryUpdateVoltage(now);

    voltageMeter_t meter{};
    voltageMeterRead(VOLTAGE_METER_ID_BATTERY_1, &meter);
    EXPECT_EQ(getBatteryVoltage(), 0);
    EXPECT_EQ(meter.displayFiltered, 0);
    EXPECT_EQ(meter.unfiltered, 0);
}

TEST_F(AriesIna219BatteryTest, ProbeReadsLiveConfigurationWithoutReplacingVoltage)
{
    ariesIna219RequestConfig();
    publish(0x7e92);
    EXPECT_FALSE(ariesIna219GetSample(now).configValid);

    ariesIna219Update(++now);
    ASSERT_EQ(bus.reg, 0x00);
    finish(0x319f);

    const auto sample = ariesIna219GetSample(now);
    EXPECT_TRUE(sample.configValid);
    EXPECT_EQ(sample.configWord, 0x319f);
    EXPECT_EQ(sample.raw, 0x7e92);
    EXPECT_EQ(sample.millivolts, 16200);
    EXPECT_EQ(sample.reads, 1U);

    ariesIna219RequestConfig();
    ariesIna219Update(++now);
    ASSERT_EQ(bus.reg, 0x00);
    finish(0xffff, true);
    EXPECT_FALSE(ariesIna219GetSample(now).configValid);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
}

TEST_F(AriesIna219BatteryTest, PollsSharedI2c0BusToRetireSiblingTransferAndAvoidStarvation)
{
    settle(0x7e92);
    const auto previousSample = ariesIna219GetSample(now);
    const unsigned initialPolls = bus.polls;
    const unsigned initialAttempts = bus.readAttempts;
    ASSERT_EQ(getBatteryVoltage(), 1620);
    ASSERT_EQ(getBatteryCellCount(), 4);

    // IST8310 finished on the wire, but the controller still owns its buffer until polled.
    now += 50000;
    bus.busy = true;
    bus.busyReleaseOnPoll = true;

    ariesIna219Update(now);
    EXPECT_EQ(bus.polls, initialPolls + 1U);
    EXPECT_EQ(bus.readAttempts, initialAttempts + 1U);
    ASSERT_NE(bus.rx, nullptr);
    EXPECT_EQ(bus.reg, ARIES_INA219_BUS_VOLTAGE_REG);
    const uint32_t sequence = bus.submitted;
    EXPECT_EQ(ariesIna219GetSample(now).sampledAt, previousSample.sampledAt);

    finish(0x7e92);
    batteryUpdateVoltage(now);

    EXPECT_EQ(bus.queried, sequence);
    EXPECT_EQ(ariesIna219GetSample(now).status, ARIES_INA219_READY);
    EXPECT_EQ(ariesIna219GetSample(now).sampledAt, now);
    EXPECT_EQ(ariesIna219GetSample(now).reads, previousSample.reads + 1U);
    EXPECT_EQ(getBatteryVoltage(), 1620);
    EXPECT_EQ(getBatteryState(), BATTERY_OK);
}

TEST_F(AriesIna219BatteryTest, DefersDueVoltageWithoutSubmittingWhileSiblingIsStillInFlight)
{
    publish(0x7e92);
    const auto previousSample = ariesIna219GetSample(now);
    const unsigned initialPolls = bus.polls;
    const unsigned initialAttempts = bus.readAttempts;
    now = 50000;
    bus.busy = true;
    bus.busyReleaseOnPoll = true;
    bus.busyPollsBeforeRelease = 1;

    ariesIna219Update(now);
    EXPECT_EQ(bus.polls, initialPolls + 1U);
    EXPECT_EQ(bus.readAttempts, initialAttempts);
    EXPECT_EQ(bus.rx, nullptr);
    EXPECT_EQ(ariesIna219GetSample(now).reads, previousSample.reads);
    EXPECT_EQ(ariesIna219GetSample(now).sampledAt, previousSample.sampledAt);

    // A deferred visit leaves voltage due on the very next visit.
    ariesIna219Update(++now);
    EXPECT_EQ(bus.polls, initialPolls + 2U);
    EXPECT_EQ(bus.readAttempts, initialAttempts + 1U);
    ASSERT_NE(bus.rx, nullptr);
    EXPECT_EQ(bus.reg, ARIES_INA219_BUS_VOLTAGE_REG);
    finish(0x6c7a);

    EXPECT_EQ(ariesIna219GetSample(now).reads, previousSample.reads + 1U);
    EXPECT_EQ(ariesIna219GetSample(now).millivolts, 13884);
}

TEST_F(AriesIna219BatteryTest, PreservesDeferredConfigRequestAndServicesDueVoltageFirst)
{
    publish(0x7e92);
    const unsigned initialAttempts = bus.readAttempts;
    now = 50000;
    ariesIna219RequestConfig();
    bus.busy = true;
    bus.busyReleaseOnPoll = true;
    bus.busyPollsBeforeRelease = 1;

    ariesIna219Update(now);
    EXPECT_EQ(bus.readAttempts, initialAttempts);
    ariesIna219Update(++now);
    ASSERT_NE(bus.rx, nullptr);
    ASSERT_EQ(bus.reg, ARIES_INA219_BUS_VOLTAGE_REG);
    finish(0x6c7a);
    ASSERT_FALSE(ariesIna219GetSample(now).configValid);
    const auto voltage = ariesIna219GetSample(now);

    // Config remains due when another compass transfer delays it between voltage reads.
    bus.busy = true;
    bus.busyPollsBeforeRelease = 1;
    ariesIna219Update(++now);
    EXPECT_EQ(bus.readAttempts, initialAttempts + 1U);
    EXPECT_FALSE(ariesIna219GetSample(now).configValid);
    ariesIna219Update(++now);
    EXPECT_EQ(bus.readAttempts, initialAttempts + 2U);
    ASSERT_NE(bus.rx, nullptr);
    ASSERT_EQ(bus.reg, ARIES_INA219_CONFIG_REG);
    finish(0x399f);

    const auto sample = ariesIna219GetSample(now);
    EXPECT_TRUE(sample.configValid);
    EXPECT_EQ(sample.configWord, 0x399f);
    EXPECT_EQ(sample.millivolts, voltage.millivolts);
    EXPECT_EQ(sample.reads, voltage.reads);
    EXPECT_EQ(sample.sampledAt, voltage.sampledAt);
}
