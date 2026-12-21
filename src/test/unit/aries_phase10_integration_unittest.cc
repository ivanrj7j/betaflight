/*
 * Optimization Phase 10 Integration & End-to-End Verification Suite.
 *
 * Exercises:
 *   1. Physical SPI3 MMIO controller (0x10200200) isolation from SPI0 IMU (SPIDEV_1)
 *      via real spi3_flash_aries.c and bus_spi_aries.c.
 *   2. Betaflight cooperative/preemptive scheduler (scheduler.c) pacing under busy
 *      flash queue & saturated writes without starving REALTIME/HIGH flight tasks.
 *   3. 34-byte integer ariesLogRecord_t capture (validFlags, signed extremes, 32-bit
 *      micros wrap, 50/20 Hz pacing) via real aries_logger_task.c.
 *   4. Mid-DATA / mid-COMMIT power cuts, stop-when-full, and armed erase refusal.
 *   5. Complete MAVLink v2 wire transfer via real mavlink.c + mavlink_log.c +
 *      aries_logger.c (list, slice, exact-90 multiple EOF, unknown ID, wrong/rival
 *      peer, duplicate dedupe, armed erase denial vs disarmed erase, TX backpressure).
 */

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "aries_host_mmio.h"
#include "platform/spi3_flash_aries.h"

#include "common/mavlink.h"
#include "common/time.h"

#include "build/debug.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/bus_spi_impl.h"
#include "drivers/io.h"
#include "drivers/motor.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/aries_logger.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/position.h"
#include "io/gps.h"
#include "io/serial.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "rx/rx.h"
#include "scheduler/scheduler.h"
#include "sensors/battery.h"
#include "sensors/sensors.h"
#include "telemetry/mavlink.h"
#include "telemetry/mavlink_log.h"
#include "telemetry/telemetry.h"

extern task_t tasks[TASK_COUNT];
extern task_attribute_t task_attributes[TASK_COUNT];
gyroDev_t *gyroActiveDev(void);
uint32_t thejas32_spi_controller_index(uint32_t base);
}

namespace {

constexpr uint32_t kPartStart = 0x080000U;
constexpr uint32_t kPartEnd   = 0x090000U; // 64 KiB test slice in upper 2 MiB space
constexpr uint32_t kFlashSize = 0x200000U;
extern uint32_t simTimeUs;

struct HostNorModel {
    std::vector<uint8_t> mem;
    uint8_t manufacturer = 0x1FU;
    uint8_t devHi = 0x86U;
    uint8_t devLo = 0x01U;
    bool wel = false;
    bool refuseWel = false;
    unsigned busyPollsLeft = 0U;
    unsigned xferCount = 0U;
    uint32_t transferTimeUs = 0;
    bool chargeWireTimeAt12_5MHz = false;
    int cutAfterXfer = -1;
    std::vector<std::vector<uint8_t>> history;

    HostNorModel() : mem(kFlashSize, 0xFFU) {}

    void resetFlash()
    {
        std::fill(mem.begin(), mem.end(), 0xFFU);
        wel = false;
        refuseWel = false;
        busyPollsLeft = 0U;
        xferCount = 0U;
        transferTimeUs = 0U;
        chargeWireTimeAt12_5MHz = false;
        cutAfterXfer = -1;
        history.clear();
    }

    static bool transfer(void *ctx, uint32_t controller, const uint8_t *tx, uint8_t *rx, size_t len)
    {
        auto *self = static_cast<HostNorModel *>(ctx);
        if (self == nullptr || controller != ARIES_SPI3_CONTROLLER_BASE || tx == nullptr || len == 0U) {
            return false;
        }
        if (self->cutAfterXfer >= 0 && self->xferCount >= static_cast<unsigned>(self->cutAfterXfer)) {
            return false;
        }
        self->xferCount++;
        const uint32_t wireUs = self->chargeWireTimeAt12_5MHz
            ? static_cast<uint32_t>((static_cast<uint64_t>(len) * 64ULL + 99ULL) / 100ULL)
            : self->transferTimeUs;
        simTimeUs += wireUs;
        self->history.emplace_back(tx, tx + len);
        if (rx != nullptr) {
            std::fill(rx, rx + len, 0xFFU);
        }

        const uint8_t op = tx[0];
        if (op == 0x9FU && len >= 4U) { // RDID
            if (rx != nullptr) {
                rx[1] = self->manufacturer;
                rx[2] = self->devHi;
                rx[3] = self->devLo;
            }
            return true;
        }
        if (op == 0x05U && len >= 2U) { // RDSR
            uint8_t sr = self->wel ? 0x02U : 0x00U;
            if (self->busyPollsLeft > 0U) {
                self->busyPollsLeft--;
                sr |= 0x01U;
            }
            if (rx != nullptr) {
                rx[1] = sr;
            }
            return true;
        }
        if (op == 0x06U) { // WREN
            if (!self->refuseWel) {
                self->wel = true;
            }
            return true;
        }
        if (op == 0x03U && len >= 4U) { // READ
            const uint32_t addr = (uint32_t(tx[1]) << 16) | (uint32_t(tx[2]) << 8) | tx[3];
            for (size_t i = 4U; i < len; i++) {
                const uint32_t a = (addr + static_cast<uint32_t>(i - 4U)) % kFlashSize;
                if (rx != nullptr) {
                    rx[i] = self->mem[a];
                }
            }
            return true;
        }
        if (op == 0x02U && len > 4U) { // PAGE PROGRAM (256 B wrap within page)
            if (!self->wel) {
                return true;
            }
            self->wel = false;
            const uint32_t addr = (uint32_t(tx[1]) << 16) | (uint32_t(tx[2]) << 8) | tx[3];
            const uint32_t pageBase = addr & ~0xFFU;
            uint32_t off = addr & 0xFFU;
            for (size_t i = 4U; i < len; i++) {
                self->mem[pageBase + (off & 0xFFU)] &= tx[i];
                off++;
            }
            return true;
        }
        if (op == 0x20U && len == 4U) { // SECTOR ERASE 4 KiB
            if (!self->wel) {
                return true;
            }
            self->wel = false;
            const uint32_t addr = (uint32_t(tx[1]) << 16) | (uint32_t(tx[2]) << 8) | tx[3];
            const uint32_t secBase = addr & ~0xFFFU;
            for (uint32_t i = 0; i < 4096U && secBase + i < kFlashSize; i++) {
                self->mem[secBase + i] = 0xFFU;
            }
            return true;
        }
        return false;
    }
};

// Virtual time + FC state + UART rings backing integrated harness
uint32_t simTimeUs = 0U;
uint32_t sensorMask = 0U;
bool failsafeActive = false;
failsafePhase_e simFailsafePhase = FAILSAFE_IDLE;
int32_t simAltCm = 0;
bool batteryConfigured = false;
bool amperageConfigured = false;
uint16_t simVbatCv = 0U;
int32_t simCurrCa = 0;
bool simPlanActive = false;
uint8_t simPlanWp = 0U;

unsigned simGyroRuns = 0U;
unsigned simFilterRuns = 0U;
unsigned simPidRuns = 0U;
unsigned simRxRuns = 0U;
unsigned simLoggerRuns = 0U;
unsigned simTelemetryRuns = 0U;
bool simRxReady = false;
bool simFilterReady = false;
bool simPidReady = false;

serialPort_t simSerialPort{};
std::deque<uint8_t> simRxBytes;
std::vector<uint8_t> simTxBytes;
size_t simUartFifoCap = 8192U;
size_t simUartFifoUsed = 0U;
bool simTelemetryEnabled = true;

constexpr uint8_t kGcsSys = 255U;
constexpr uint8_t kGcsComp = 190U;

struct DecodedLogRecord {
    uint8_t recordType;
    uint8_t version;
    uint16_t validFlags;
    uint32_t timeUs;
    int16_t rollDeciDeg;
    int16_t pitchDeciDeg;
    int16_t yawDeciDeg;
    int16_t vbatCv;
    int16_t currCa;
    uint8_t flightMode;
    uint8_t armedState;
    int32_t lat1e7;
    int32_t lon1e7;
    int32_t altCm;
    uint8_t missionWp;
    uint8_t failsafePhase;
};

template <typename T>
T readLe(const uint8_t *p)
{
    T v{};
    std::memcpy(&v, p, sizeof(T));
    return v;
}

DecodedLogRecord decodeRecord(const uint8_t *p)
{
    DecodedLogRecord r{};
    r.recordType = p[0];
    r.version = p[1];
    r.validFlags = readLe<uint16_t>(p + 2);
    r.timeUs = readLe<uint32_t>(p + 4);
    r.rollDeciDeg = readLe<int16_t>(p + 8);
    r.pitchDeciDeg = readLe<int16_t>(p + 10);
    r.yawDeciDeg = readLe<int16_t>(p + 12);
    r.vbatCv = readLe<int16_t>(p + 14);
    r.currCa = readLe<int16_t>(p + 16);
    r.flightMode = p[18];
    r.armedState = p[19];
    r.lat1e7 = readLe<int32_t>(p + 20);
    r.lon1e7 = readLe<int32_t>(p + 24);
    r.altCm = readLe<int32_t>(p + 28);
    r.missionWp = p[32];
    r.failsafePhase = p[33];
    return r;
}

void initTestSchedulerTasks()
{
    std::memset(tasks, 0, sizeof(tasks));
    for (int i = 0; i < TASK_COUNT; i++) {
        tasks[i].attribute = &task_attributes[i];
    }

    gyroActiveDev()->gyroModeSPI = GYRO_EXTI_NO_INT;
    pgResetAll();
    schedulerInit();
    for (int i = 0; i < TASK_COUNT; i++) {
        tasks[i].lastExecutedAtUs = simTimeUs;
    }
    schedulerEnableGyro();
    setTaskEnabled(TASK_GYRO, true);
    setTaskEnabled(TASK_FILTER, true);
    setTaskEnabled(TASK_PID, true);
    setTaskEnabled(TASK_RX, true);
    setTaskEnabled(TASK_TELEMETRY, true);
    setTaskEnabled(TASK_ARIES_LOGGER, true);
}

class Phase10IntegrationTest : public ::testing::Test {
protected:
    HostNorModel nor;

    void SetUp() override
    {
        thejas32_host_reset_all();
        std::memset(spiDevice, 0, sizeof(spiDevice));
        std::memset(&GPS_home_llh, 0, sizeof(GPS_home_llh));
        std::memset(&gpsSol, 0, sizeof(gpsSol));
        std::memset(&attitude, 0, sizeof(attitude));
        std::memset(&rxRuntimeState, 0, sizeof(rxRuntimeState));
        std::memset(&mixerConfig_System, 0, sizeof(mixerConfig_System));
        std::memset(&telemetryConfig_System, 0, sizeof(telemetryConfig_System));

        armingFlags = 0U;
        ariesLoggerSetArmed(false);
        flightModeFlags = 0U;
        stateFlags = 0U;
        simTimeUs = 100000U;
        sensorMask = 0U;
        failsafeActive = false;
        simFailsafePhase = FAILSAFE_IDLE;
        simAltCm = 0;
        batteryConfigured = false;
        amperageConfigured = false;
        simVbatCv = 0U;
        simCurrCa = 0;
        simPlanActive = false;
        simPlanWp = 0U;
        simGyroRuns = 0U;
        simFilterRuns = 0U;
        simPidRuns = 0U;
        simRxRuns = 0U;
        simLoggerRuns = 0U;
        simTelemetryRuns = 0U;
        simRxReady = true;
        simFilterReady = true;
        simPidReady = true;

        simRxBytes.clear();
        simTxBytes.clear();
        simUartFifoCap = 8192U;
        simUartFifoUsed = 0U;
        simTelemetryEnabled = true;

        ariesSpi3FlashResetErrors();
        ariesLoggerTaskResetTiming();
        nor.resetFlash();
    }

    void queueProbe(uint32_t partStart, uint32_t partEnd, uint32_t timeoutUs, uint16_t txPerService)
    {
        const ariesLoggerConfig_t cfg = {
            .partitionStart = partStart,
            .partitionEnd = partEnd,
            .timeoutUs = timeoutUs,
            .transactionsPerService = txPerService,
            .recordingEnabled = true,
        };
        ASSERT_EQ(ariesLoggerReset(&cfg, HostNorModel::transfer, &nor), ARIES_LOG_OK);
        const ariesFlashRequest_t req = { ARIES_FLASH_OP_PROBE, 0U, 0U, nullptr, nullptr };
        ASSERT_EQ(ariesLoggerQueueFlash(&req), ARIES_LOG_OK);
    }

    void resetAndProbe(uint32_t partStart = kPartStart, uint32_t partEnd = kPartEnd,
                       uint32_t timeoutUs = 500000U, uint16_t txPerService = 16U)
    {
        ASSERT_NO_FATAL_FAILURE(queueProbe(partStart, partEnd, timeoutUs, txPerService));
        for (int i = 0; i < 600; i++) {
            simTimeUs += 1000U;
            const ariesLogResult_e res = ariesLoggerService(simTimeUs);
            if (res == ARIES_LOG_OK) {
                return;
            }
            ASSERT_EQ(res, ARIES_LOG_BUSY);
        }
        FAIL() << "probe did not finish";
    }

    void flushLogger(unsigned maxTicks = 200U, uint32_t stepUs = 5000U)
    {
        for (unsigned i = 0; i < maxTicks; i++) {
            simTimeUs += stepUs;
            const ariesLogResult_e res = ariesLoggerService(simTimeUs);
            if (res == ARIES_LOG_OK && !ariesLoggerIsBusy()) {
                return;
            }
        }
    }

    void openMavlinkPort()
    {
        initMAVLinkTelemetry();
        checkMAVLinkTelemetryState();
    }

    void pushMavMsg(const mavlink_message_t &msg)
    {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
        simRxBytes.insert(simRxBytes.end(), buf, buf + len);
    }

    std::vector<mavlink_message_t> pumpMavlinkTicks(unsigned ticks, unsigned stepMs = 10U,
                                                    size_t txDrainPerTick = 8192U,
                                                    size_t uartFifoCap = 8192U)
    {
        std::vector<mavlink_message_t> out;
        static mavlink_message_t parseMsg;
        static mavlink_status_t parseStatus;
        std::memset(&parseStatus, 0, sizeof(parseStatus));
        size_t consumedTx = 0U;
        simTxBytes.clear();
        simUartFifoCap = uartFifoCap;

        for (unsigned i = 0; i < ticks; i++) {
            simTimeUs += stepMs * 1000U;
            simUartFifoUsed = (simUartFifoUsed > txDrainPerTick) ? (simUartFifoUsed - txDrainPerTick) : 0U;
            ariesLoggerTaskStep(simTimeUs);
            handleMAVLinkTelemetry();

            while (consumedTx < simTxBytes.size()) {
                const uint8_t b = simTxBytes[consumedTx++];
                if (mavlink_parse_char(MAVLINK_COMM_0, b, &parseMsg, &parseStatus) == MAVLINK_FRAMING_OK) {
                    out.push_back(parseMsg);
                }
            }
        }
        return out;
    }

    void recordFixedLog(uint32_t idPayloadBytes, uint8_t seed)
    {
        ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
        std::vector<uint8_t> bytes(idPayloadBytes);
        for (uint32_t i = 0; i < idPayloadBytes; i++) {
            bytes[i] = static_cast<uint8_t>((seed * 31U + i * 7U) & 0xFFU);
        }
        ASSERT_EQ(ariesLoggerAppend(bytes.data(), idPayloadBytes), ARIES_LOG_OK);
        ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
        flushLogger();
    }
};

TEST_F(Phase10IntegrationTest, AuditDrv8_PopulatedProbeYieldsWithinAFlightLoopPeriod)
{
    ASSERT_NO_FATAL_FAILURE(resetAndProbe());
    ASSERT_NO_FATAL_FAILURE(recordFixedLog(720, 5));
    ASSERT_EQ(ariesLoggerLogCount(), 1U);
    ASSERT_NO_FATAL_FAILURE(queueProbe(kPartStart, kPartEnd, 500000, 16));
    nor.transferTimeUs = 240;
    simTimeUs = UINT32_MAX - 300;
    const auto start = simTimeUs;

    ariesLoggerTaskStep(simTimeUs);

    EXPECT_LE(simTimeUs - start, 1000U);
    EXPECT_TRUE(ariesLoggerIsBusy());
    ASSERT_NO_FATAL_FAILURE(flushLogger(600U, 5000U));
    EXPECT_TRUE(ariesLoggerIsStorageReady());
    EXPECT_EQ(ariesLoggerLogCount(), 1U);
}

// =============================================================================
// Runtime Concurrency Audit Batch 1 — RT1-01 (Logger Dispatch Budget vs 125 us)
// =============================================================================

TEST_F(Phase10IntegrationTest, AuditRt1_01_LoggerTaskStep_YieldsWithin125UsGyroWindowAcrossWrap)
{
    // Arrange: Ready NOR partition, armed session closing with 600 B queued,
    // 40 us charged per SPI3 transaction, and 32-bit micros() about to wrap.
    ASSERT_NO_FATAL_FAILURE(resetAndProbe(kPartStart, kPartEnd, 500000U, 16U));
    std::vector<uint8_t> payload(600U);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 29U + 13U) & 0xFFU);
    }
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerAppend(payload.data(), static_cast<uint32_t>(payload.size())), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);

    nor.transferTimeUs = 40U;
    simTimeUs = UINT32_MAX - 100U;
    const uint32_t start = simTimeUs;

    // Act: Execute a single foreground logger dispatch step.
    ariesLoggerTaskStep(simTimeUs);

    // Assert: One dispatch must yield inside the 125 us 8 kHz gyro interval
    // (wrap-safe subtraction) leaving pending work for later passes, and
    // eventual completion must recover the exact 600-byte payload.
    const uint32_t elapsedUs = static_cast<uint32_t>(simTimeUs - start);
    EXPECT_LE(elapsedUs, 125U)
        << "RT1-01: Single logger dispatch consumed " << elapsedUs << " us (> 125 us gyro window)";
    EXPECT_TRUE(ariesLoggerIsBusy());

    nor.transferTimeUs = 0U;
    ASSERT_NO_FATAL_FAILURE(flushLogger(300U, 1000U));
    DISABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(false);
    ASSERT_NO_FATAL_FAILURE(resetAndProbe(kPartStart, kPartEnd, 500000U, 16U));
    ASSERT_EQ(ariesLoggerLogCount(), 1U);
    ariesLogInfo_t info{};
    ASSERT_EQ(ariesLoggerLogAt(0, &info), ARIES_LOG_OK);
    EXPECT_EQ(info.length, payload.size());
    std::vector<uint8_t> recovered(payload.size(), 0xAAU);
    uint32_t bytesRead = 0U;
    ASSERT_EQ(ariesLoggerReadLog(info.id, 0U, recovered.data(), static_cast<uint32_t>(recovered.size()), &bytesRead), ARIES_LOG_OK);
    ASSERT_NO_FATAL_FAILURE(flushLogger(300U, 1000U));
    EXPECT_EQ(bytesRead, payload.size());
    EXPECT_EQ(recovered, payload);
}

TEST_F(Phase10IntegrationTest, AuditRt1_01_LoggerTaskStep_WithRealistic12_5MHzWireTime_RespectsGyroWindow)
{
    // Arrange: Charge exact 12.5 MHz SPI3 wire time (ceil(len * 0.64 us)) on
    // every command while draining an armed 600-byte multi-frame commit.
    ASSERT_NO_FATAL_FAILURE(resetAndProbe(kPartStart, kPartEnd, 500000U, 16U));
    std::vector<uint8_t> payload(600U);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 41U + 7U) & 0xFFU);
    }
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerAppend(payload.data(), static_cast<uint32_t>(payload.size())), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);

    nor.chargeWireTimeAt12_5MHz = true;
    uint32_t maxDispatchUs = 0U;
    bool finished = false;

    // Act: Drive the real logger task step until the session commits.
    for (unsigned step = 0U; step < 400U; ++step) {
        const uint32_t stepStart = simTimeUs;
        ariesLoggerTaskStep(simTimeUs);
        const uint32_t stepUs = static_cast<uint32_t>(simTimeUs - stepStart);
        if (stepUs > maxDispatchUs) {
            maxDispatchUs = stepUs;
        }
        EXPECT_LE(stepUs, 125U)
            << "RT1-01: Dispatch step " << step << " took " << stepUs
            << " us of 12.5 MHz wire time (> 125 us gyro window)";
        if (!ariesLoggerIsBusy()) {
            finished = true;
            break;
        }
        simTimeUs += 1000U;
    }

    // Assert: All dispatches respected 125 us and the committed log matches bit-for-bit.
    EXPECT_TRUE(finished) << "Logger failed to finish within 400 task steps (maxDispatchUs=" << maxDispatchUs << ")";
    EXPECT_LE(maxDispatchUs, 125U);
    nor.chargeWireTimeAt12_5MHz = false;
    DISABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(false);

    ASSERT_NO_FATAL_FAILURE(resetAndProbe(kPartStart, kPartEnd, 500000U, 16U));
    ASSERT_EQ(ariesLoggerLogCount(), 1U);
    ariesLogInfo_t info{};
    ASSERT_EQ(ariesLoggerLogAt(0, &info), ARIES_LOG_OK);
    EXPECT_EQ(info.length, payload.size());
    std::vector<uint8_t> recovered(payload.size(), 0x55U);
    uint32_t bytesRead = 0U;
    ASSERT_EQ(ariesLoggerReadLog(info.id, 0U, recovered.data(), static_cast<uint32_t>(recovered.size()), &bytesRead), ARIES_LOG_OK);
    ASSERT_NO_FATAL_FAILURE(flushLogger(300U, 1000U));
    EXPECT_EQ(bytesRead, payload.size());
    EXPECT_EQ(recovered, payload);

    // Real-world flight consequence:
    // Checking elapsed >= 500 us only at state boundaries lets a dispatch start
    // a 166.4 us page program or verify readback just before the budget expires,
    // causing severe jitter across the 8 kHz gyro cadence.
}

TEST_F(Phase10IntegrationTest, AuditTel1_ArmingDuringProbeRetriesOnceAndRecords)
{
    ASSERT_NO_FATAL_FAILURE(queueProbe(kPartStart, kPartEnd, 500000, 1));
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    EXPECT_NE(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_FALSE(ariesLoggerIsStorageReady());

    for (unsigned i = 0; i < 600; ++i) {
        simTimeUs += 10000;
        ariesLoggerTaskStep(simTimeUs);
    }

    ASSERT_TRUE(ariesLoggerIsStorageReady());
    EXPECT_TRUE(ariesLoggerIsRecording());
    ariesLoggerStopLog();
    DISABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(false);
    flushLogger();
    ariesLogInfo_t log{};
    EXPECT_EQ(ariesLoggerLogCount(), 1U);
    EXPECT_EQ(ariesLoggerLogAt(0, &log), ARIES_LOG_OK);
    EXPECT_GT(log.length, 0U);
}

TEST_F(Phase10IntegrationTest, AuditTel1_ProbeCompletionAfterDisarmCreatesNoSession)
{
    ASSERT_NO_FATAL_FAILURE(queueProbe(kPartStart, kPartEnd, 500000, 1));
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    EXPECT_NE(ariesLoggerStartLog(), ARIES_LOG_OK);
    ariesLoggerTaskStep(simTimeUs);
    ASSERT_FALSE(ariesLoggerIsStorageReady());
    ariesLoggerStopLog();
    DISABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(false);

    for (unsigned i = 0; i < 600; ++i) {
        simTimeUs += 10000;
        ariesLoggerTaskStep(simTimeUs);
    }

    EXPECT_TRUE(ariesLoggerIsStorageReady());
    EXPECT_FALSE(ariesLoggerIsRecording());
    EXPECT_EQ(ariesLoggerLogCount(), 0U);
    EXPECT_TRUE(std::none_of(nor.history.begin(), nor.history.end(),
        [](const auto &command) { return command[0] == 0x02 || command[0] == 0x20; }));
}

TEST_F(Phase10IntegrationTest, AuditTel1_RearmWhilePreviousCommitIsPendingRecordsAnIndependentLog)
{
    ASSERT_NO_FATAL_FAILURE(resetAndProbe(kPartStart, kPartEnd, 500000, 1));
    const std::array<uint8_t, 4> firstData{0x11, 0x22, 0x33, 0x44};
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerAppend(firstData.data(), firstData.size()), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    ASSERT_TRUE(ariesLoggerIsBusy());

    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    EXPECT_NE(ariesLoggerStartLog(), ARIES_LOG_OK);
    for (unsigned i = 0; i < 40; ++i) {
        simTimeUs += 10000;
        ariesLoggerTaskStep(simTimeUs);
    }

    EXPECT_TRUE(ariesLoggerIsRecording());
    ariesLoggerStopLog();
    DISABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(false);
    flushLogger();
    ariesLogInfo_t first{}, second{};
    ASSERT_EQ(ariesLoggerLogAt(0, &first), ARIES_LOG_OK);
    EXPECT_EQ(first.length, firstData.size());
    EXPECT_EQ(ariesLoggerLogAt(1, &second), ARIES_LOG_OK);
    EXPECT_GT(second.id, first.id);
    EXPECT_GT(second.length, 0U);
    EXPECT_EQ(ariesLoggerLogCount(), 2U);
}

TEST_F(Phase10IntegrationTest, AuditTel1_FailedMediaProbeHasStatusDistinctFromAnEmptyCatalog)
{
    nor.manufacturer = 0;
    ASSERT_NO_FATAL_FAILURE(queueProbe(kPartStart, kPartEnd, 500000, 16));
    flushLogger();
    ASSERT_FALSE(ariesLoggerIsStorageReady());
    openMavlinkPort();
    mavlink_message_t request{};
    mavlink_msg_log_request_list_pack(kGcsSys, kGcsComp, &request, 1, MAV_COMP_ID_AUTOPILOT1, 0, UINT16_MAX);
    pushMavMsg(request);

    const auto outputs = pumpMavlinkTicks(20);

    const auto hasStorageWarning = [](const mavlink_message_t &message) {
        if (message.msgid != MAVLINK_MSG_ID_STATUSTEXT) {
            return false;
        }
        mavlink_statustext_t status{};
        mavlink_msg_statustext_decode(&message, &status);
        const std::string text(status.text, strnlen(status.text, sizeof(status.text)));
        return status.severity <= MAV_SEVERITY_WARNING &&
            (text.find("storage") != std::string::npos || text.find("Log") != std::string::npos);
    };
    EXPECT_EQ(std::count_if(outputs.begin(), outputs.end(), hasStorageWarning), 1);

    nor.manufacturer = 0x1f;
    ASSERT_NO_FATAL_FAILURE(resetAndProbe());
    pushMavMsg(request);
    const auto healthy = pumpMavlinkTicks(20);
    EXPECT_EQ(std::count_if(healthy.begin(), healthy.end(), hasStorageWarning), 0);
    const auto entry = std::find_if(healthy.begin(), healthy.end(), [](const auto &message) {
        return message.msgid == MAVLINK_MSG_ID_LOG_ENTRY;
    });
    ASSERT_NE(entry, healthy.end());
    mavlink_log_entry_t decoded{};
    mavlink_msg_log_entry_decode(&*entry, &decoded);
    EXPECT_EQ(decoded.num_logs, 0U);
}

TEST_F(Phase10IntegrationTest, AuditTel8_LargeSequentialDownloadIsLinearAndSeeksStayExact)
{
    ASSERT_NO_FATAL_FAILURE(resetAndProbe());
    ASSERT_NO_FATAL_FAILURE(recordFixedLog(68, 4));
    std::vector<uint8_t> payload(9000);
    for (size_t offset = 0; offset < payload.size(); ++offset) {
        payload[offset] = static_cast<uint8_t>((offset ^ (offset >> 5)) & 0xffU);
    }
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    for (size_t offset = 0; offset < payload.size(); offset += 720) {
        const auto length = std::min<size_t>(720, payload.size() - offset);
        ASSERT_EQ(ariesLoggerAppend(payload.data() + offset, length), ARIES_LOG_OK);
        flushLogger();
    }
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    flushLogger();
    ariesLogInfo_t log{};
    ASSERT_EQ(ariesLoggerLogAt(1, &log), ARIES_LOG_OK);
    ASSERT_EQ(log.length, payload.size());
    openMavlinkPort();

    auto download = [&](uint32_t start, uint32_t count, unsigned ticks, bool eofExpected) {
        mavlink_message_t request{};
        mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &request, 1, MAV_COMP_ID_AUTOPILOT1,
            log.id, start, count);
        pushMavMsg(request);
        const auto frames = pumpMavlinkTicks(ticks, 10, 96, 256);
        std::vector<uint8_t> result;
        unsigned eofCount = 0;
        for (const auto &frame : frames) {
            if (frame.msgid == MAVLINK_MSG_ID_LOG_DATA) {
                mavlink_log_data_t data{};
                mavlink_msg_log_data_decode(&frame, &data);
                ASSERT_EQ(data.id, log.id);
                ASSERT_EQ(data.ofs, start + result.size());
                ASSERT_LE(data.count, sizeof(data.data));
                ASSERT_LE(result.size() + data.count, count);
                if (data.count == 0) {
                    ++eofCount;
                }
                result.insert(result.end(), data.data, data.data + data.count);
            }
        }
        EXPECT_EQ(eofCount, eofExpected ? 1U : 0U);
        ASSERT_EQ(result.size(), count);
        EXPECT_TRUE(std::equal(result.begin(), result.end(), payload.begin() + start));
    };

    const auto initialTransfers = nor.xferCount;
    ASSERT_NO_FATAL_FAILURE(download(0, payload.size(), 1800, true));
    EXPECT_LE(nor.xferCount - initialTransfers, 4U * (payload.size() / 90));
    const auto beforeShortDownload = nor.xferCount;
    ASSERT_NO_FATAL_FAILURE(download(0, 900, 150, false));
    EXPECT_LE(nor.xferCount - beforeShortDownload, 4U * (900U / 90U));
    ASSERT_NO_FATAL_FAILURE(download(712, 191, 80, false));
    ASSERT_NO_FATAL_FAILURE(download(13, 91, 80, false));
    ASSERT_NO_FATAL_FAILURE(download(7349, 195, 100, false));
}

// ============================================================================
// 1. Physical SPI3 MMIO Driver & SPI0 Bus Error Isolation
// ============================================================================

TEST_F(Phase10IntegrationTest, Spi3Driver_InitConfiguresMode3Div8AndLeavesSpi0Untouched)
{
    thejas32_host_spi[0].Control = 0x00A5U;
    thejas32_host_spi[0].Baudrate = (2U << 4);
    thejas32_host_spi[0].Status = 0xC0U;
    spiDevice[SPIDEV_1].errorCount = 7U;

    ariesSpi3FlashInit();

    EXPECT_EQ(thejas32_host_spi[3].Baudrate, (1U << 4)); // DIV_8 = 12.5 MHz
    EXPECT_EQ(thejas32_host_spi[3].Control, (3U << 4));  // Mode 3, CSAAT=0
    EXPECT_EQ(thejas32_host_spi[0].Control, 0x00A5U);
    EXPECT_EQ(thejas32_host_spi[0].Baudrate, (2U << 4));
    EXPECT_EQ(spiDevice[SPIDEV_1].errorCount, 7U);
}

TEST_F(Phase10IntegrationTest, Spi3Driver_TransfersCleanlyClearsCsaatAndIsolatesSpi0Errors)
{
    thejas32_host_spi[3].Status = (1UL << 7) | (1UL << 6); // TX_EMPTY | RX_COMPLETE
    thejas32_host_spi[3].RxData = 0xA5U;

    const uint8_t tx[4] = { 0x9FU, 0x00U, 0x00U, 0x00U };
    uint8_t rx[4] = { 0 };
    ASSERT_TRUE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, tx, rx, sizeof(tx)));
    for (size_t i = 0; i < sizeof(rx); i++) {
        EXPECT_EQ(rx[i], 0xA5U);
    }
    EXPECT_EQ(thejas32_host_spi[3].Control & (1UL << 8), 0U); // CSAAT cleared
    EXPECT_EQ(thejas32_host_spi[3].TxData, 0x00U);

    // Wrong controller & null TX fail without touching SPI0 error counter
    EXPECT_FALSE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI0_BASE, tx, rx, 4U));
    EXPECT_FALSE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, nullptr, rx, 4U));
    EXPECT_EQ(spiDevice[SPIDEV_1].errorCount, 0U);

    // Also prove bus_spi_aries.c polled timeout on unmapped SPI3 leaves SPIDEV_1 errorCount untouched
    thejas32_host_spi[3].Status = 0U; // No TX_EMPTY -> triggers timeout in bus_spi_aries.c
    uint8_t dummyTx[2] = { 0x05U, 0x00U };
    uint8_t dummyRx[2] = { 0 };
    EXPECT_FALSE(spiInternalReadWriteBufPolled(reinterpret_cast<spiResource_t *>(THEJAS32_SPI3_BASE), dummyTx, dummyRx, 2));
    EXPECT_EQ(spiDevice[SPIDEV_1].errorCount, 0U);
}

TEST_F(Phase10IntegrationTest, Spi3Driver_BusyRxTimeoutAndOverrunIsolateRecoveryAndCountErrors)
{
    ariesSpi3FlashInit();
    thejas32_host_spi[0].Control = 0x0030U;

    const uint8_t cmd[2] = { 0x05U, 0x00U };
    uint8_t rx[2] = { 0 };

    // 1) Busy stuck
    thejas32_host_spi[3].Status = (1UL << 4);
    EXPECT_FALSE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, cmd, rx, sizeof(cmd)));
    EXPECT_EQ(ariesSpi3FlashErrorCount(), 1U);
    EXPECT_EQ(thejas32_host_spi[3].Control & (1UL << 8), 0U);

    // 2) TX ready, RX_COMPLETE never asserts
    thejas32_host_spi[3].Status = (1UL << 7);
    EXPECT_FALSE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, cmd, rx, sizeof(cmd)));
    EXPECT_EQ(ariesSpi3FlashErrorCount(), 2U);

    // 3) Overrun flag latched
    thejas32_host_spi[3].Status = (1UL << 7) | (1UL << 6) | (1UL << 5);
    EXPECT_FALSE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, cmd, rx, sizeof(cmd)));
    EXPECT_EQ(ariesSpi3FlashErrorCount(), 3U);

    // 4) Recovery when Status clears
    thejas32_host_spi[3].Status = (1UL << 7) | (1UL << 6);
    thejas32_host_spi[3].RxData = 0x1FU;
    EXPECT_TRUE(ariesSpi3FlashTransfer(nullptr, THEJAS32_SPI3_BASE, cmd, rx, sizeof(cmd)));
    EXPECT_EQ(rx[1], 0x1FU);
    EXPECT_EQ(thejas32_host_spi[0].Control, 0x0030U);
    EXPECT_EQ(spiDevice[SPIDEV_1].errorCount, 0U);

    ariesSpi3FlashResetErrors();
    EXPECT_EQ(ariesSpi3FlashErrorCount(), 0U);
}

// ============================================================================
// 2. Real Scheduler Non-Blocking Load & Integer Schema Capture
// ============================================================================

TEST_F(Phase10IntegrationTest, Scheduler_RunsGyroAndRxWithoutStarvationUnderBusyFlash)
{
    resetAndProbe();
    initTestSchedulerTasks();

    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);

    // Force NOR WIP=1 busy continuously across 50 ms bursts inside 500 ms simulated flight
    nor.busyPollsLeft = 500U;
    const uint32_t endTimeUs = simTimeUs + 500000U;
    while (simTimeUs < endTimeUs) {
        const uint32_t beforeUs = simTimeUs;
        scheduler();
        if (simTimeUs == beforeUs) {
            simTimeUs += 100U; // idle slice advance
        }
    }

    EXPECT_GE(simGyroRuns, 480U);
    EXPECT_GE(simPidRuns, 480U);
    EXPECT_GE(simRxRuns, 24U);
    EXPECT_GE(simLoggerRuns, 40U);

    nor.busyPollsLeft = 0U;
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    ariesLoggerSetArmed(false);
    DISABLE_ARMING_FLAG(ARMED);
    flushLogger(400U);
    EXPECT_EQ(ariesLoggerLogCount(), 1U);
}

TEST_F(Phase10IntegrationTest, SchemaCapture_ValidFlagsSignedExtremesAnd32BitTimeWrap)
{
    // Part A: Absent optional sensors leave validFlags bits clear even with 0 values
    ariesLogRecord_t recMissing{};
    attitude.values.roll = 0;
    attitude.values.pitch = 0;
    attitude.values.yaw = 0;
    ariesLoggerPopulateFlightRecord(&recMissing, 123456U);
    EXPECT_EQ(recMissing.recordType, ARIES_LOG_RECORD_MAGIC);
    EXPECT_EQ(recMissing.version, ARIES_LOG_SCHEMA_VERSION);
    EXPECT_EQ(recMissing.validFlags, (ARIES_LOG_VALID_ATTITUDE | ARIES_LOG_VALID_FAILSAFE));
    EXPECT_EQ(recMissing.vbatCv, 0);
    EXPECT_EQ(recMissing.altCm, 0);

    // Part B: Full flight logging across 32-bit micros() wrap with negative/extreme fields
    resetAndProbe();
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);

    sensorMask = SENSOR_BARO;
    simAltCm = -250;
    batteryConfigured = true;
    amperageConfigured = true;
    simVbatCv = 1680U;
    simCurrCa = -125;
    attitude.values.roll = -451;
    attitude.values.pitch = 220;
    attitude.values.yaw = -1795;
    flightModeFlags = AUTOPILOT_MODE;
    simPlanActive = true;
    simPlanWp = 7U;
    simFailsafePhase = FAILSAFE_LANDING;

    // Sample 1 at 0xFFFFFF80 (just before wrap)
    ariesLoggerTaskStep(0xFFFFFF80U);
    // Step 10 ms later (0x00002690): elapsed ~10 ms < 20 ms -> should NOT emit 2nd sample yet
    ariesLoggerTaskStep(0x00002690U);
    // Engage busy NOR before sample 2 queues DATA chunk so flash writer stays active at 0x00009BC0
    nor.busyPollsLeft = 200U;
    // Step 20 ms later (0x00004DA0): elapsed >= 20 ms (50 Hz) across wrap -> emits 2nd sample
    attitude.values.roll = 315;
    ariesLoggerTaskStep(0x00004DA0U);

    // Throttles to 20 Hz when flash is busy
    ariesLoggerTaskStep(0x00009BC0U); // +20 ms while writer active -> busy=true -> waits for 50 ms
    ariesLoggerTaskStep(0x00011110U); // +50 ms -> emits 3rd sample while busy

    nor.busyPollsLeft = 0U;
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    ariesLoggerSetArmed(false);
    DISABLE_ARMING_FLAG(ARMED);
    flushLogger();

    // Reboot & verify raw flash record decoding
    resetAndProbe();
    ASSERT_EQ(ariesLoggerLogCount(), 1U);
    ariesLogInfo_t info{};
    ASSERT_EQ(ariesLoggerLogAt(0U, &info), ARIES_LOG_OK);
    ASSERT_EQ(info.length, 3U * sizeof(ariesLogRecord_t));

    std::vector<uint8_t> raw(info.length);
    uint32_t bytesRead = 0U;
    ASSERT_EQ(ariesLoggerReadLog(info.id, 0U, raw.data(), info.length, &bytesRead), ARIES_LOG_OK);
    flushLogger();
    ASSERT_EQ(bytesRead, info.length);

    const DecodedLogRecord s0 = decodeRecord(raw.data());
    const DecodedLogRecord s1 = decodeRecord(raw.data() + sizeof(ariesLogRecord_t));
    const DecodedLogRecord s2 = decodeRecord(raw.data() + 2U * sizeof(ariesLogRecord_t));

    EXPECT_EQ(s0.timeUs, 0xFFFFFF80U);
    EXPECT_EQ(s0.rollDeciDeg, -451);
    EXPECT_EQ(s0.pitchDeciDeg, 220);
    EXPECT_EQ(s0.yawDeciDeg, -1795);
    EXPECT_EQ(s0.vbatCv, 1680);
    EXPECT_EQ(s0.currCa, -125);
    EXPECT_EQ(s0.flightMode, 5U); // AUTOPILOT_MODE
    EXPECT_EQ(s0.armedState, 1U);
    EXPECT_EQ(s0.lat1e7, 0);
    EXPECT_EQ(s0.lon1e7, 0);
    EXPECT_EQ(s0.altCm, -250);
    EXPECT_EQ(s0.missionWp, 7U);
    EXPECT_EQ(s0.failsafePhase, static_cast<uint8_t>(FAILSAFE_LANDING));
    EXPECT_EQ(s0.validFlags, static_cast<uint16_t>(
        ARIES_LOG_VALID_ATTITUDE | ARIES_LOG_VALID_ALT | ARIES_LOG_VALID_VBAT |
        ARIES_LOG_VALID_CURR | ARIES_LOG_VALID_MISSION | ARIES_LOG_VALID_FAILSAFE));

    EXPECT_EQ(s1.timeUs, 0x00004DA0U);
    EXPECT_EQ(s1.rollDeciDeg, 315);
    EXPECT_EQ(s2.timeUs, 0x00011110U);
}

// ============================================================================
// 3. Power-Loss Cuts, Partition Exhaustion & Armed Erase Refusal
// ============================================================================

TEST_F(Phase10IntegrationTest, PowerLoss_MidDataAndMidCommitPreserveCommittedFlights)
{
    resetAndProbe();
    recordFixedLog(102U, 3U);
    ASSERT_EQ(ariesLoggerLogCount(), 1U);

    // Start Flight 2 and cut SPI power right after 2 xfers (mid DATA program)
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    std::vector<uint8_t> f2(200U, 0x5AU);
    ASSERT_EQ(ariesLoggerAppend(f2.data(), f2.size()), ARIES_LOG_OK);
    nor.cutAfterXfer = static_cast<int>(nor.xferCount + 3U);
    simTimeUs += 5000U;
    (void)ariesLoggerService(simTimeUs);

    nor.cutAfterXfer = -1;
    resetAndProbe();
    ASSERT_EQ(ariesLoggerLogCount(), 1U);

    ariesLogInfo_t info1{};
    ASSERT_EQ(ariesLoggerLogAt(0U, &info1), ARIES_LOG_OK);
    EXPECT_EQ(info1.length, 102U);
    std::vector<uint8_t> read1(102U);
    uint32_t out1 = 0U;
    ASSERT_EQ(ariesLoggerReadLog(info1.id, 0U, read1.data(), 102U, &out1), ARIES_LOG_OK);
    flushLogger();
    ASSERT_EQ(out1, 102U);
    EXPECT_EQ(read1[0], 3U * 31U & 0xFFU);

    // Next write succeeds cleanly into upper erased space after skipped torn page, then cut mid-COMMIT
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    std::vector<uint8_t> f3(68U, 0x33U);
    ASSERT_EQ(ariesLoggerAppend(f3.data(), f3.size()), ARIES_LOG_OK);
    // Let DATA frame complete (stopLog queues COMMIT)
    flushLogger();
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    // Cut mid COMMIT transfer
    nor.cutAfterXfer = static_cast<int>(nor.xferCount + 2U);
    simTimeUs += 5000U;
    (void)ariesLoggerService(simTimeUs);

    nor.cutAfterXfer = -1;
    resetAndProbe();
    // Uncommitted F3 must not appear as committed; Flight 1 remains intact
    ASSERT_EQ(ariesLoggerLogCount(), 1U);
    // New post-recovery Flight 4 writes cleanly and commits
    recordFixedLog(34U, 9U);
    EXPECT_EQ(ariesLoggerLogCount(), 2U);
}

TEST_F(Phase10IntegrationTest, PartitionExhaustion_StopsCleanlyAndArmedBlocksErase)
{
    // Sentinel outside partition (below 0x080000 and above 0x083000) must stay untouched
    nor.mem[0x07F500U] = 0x5AU;
    nor.mem[0x083000U] = 0xA5U;
    resetAndProbe(0x080000U, 0x083000U); // 12 KiB tiny partition

    recordFixedLog(240U, 5U);
    ASSERT_EQ(ariesLoggerLogCount(), 1U);

    // Refuses erase while armed
    ariesLoggerSetArmed(true);
    EXPECT_EQ(ariesLoggerEraseAllLogs(), ARIES_LOG_BUSY);
    ariesLoggerSetArmed(false);

    // Fill partition until stop-when-full asserts cleanly without overwriting Log 1
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    std::vector<uint8_t> block(200U, 0x77U);
    bool sawFull = false;
    for (int i = 0; i < 80; i++) {
        const ariesLogResult_e res = ariesLoggerAppend(block.data(), block.size());
        if (res == ARIES_LOG_UNAVAILABLE) {
            sawFull = true;
            break;
        }
        flushLogger();
    }
    EXPECT_TRUE(sawFull);
    EXPECT_TRUE(ariesLoggerIsStorageFull());
    EXPECT_GT(ariesLoggerDroppedRecords(), 0U);
    (void)ariesLoggerStopLog();
    flushLogger();

    // Even when full, Log 1 remains completely intact and readable
    ariesLogInfo_t log1{};
    ASSERT_EQ(ariesLoggerLogAt(0U, &log1), ARIES_LOG_OK);
    EXPECT_EQ(log1.length, 240U);
    std::vector<uint8_t> verify1(240U);
    uint32_t readLen = 0U;
    ASSERT_EQ(ariesLoggerReadLog(log1.id, 0U, verify1.data(), 240U, &readLen), ARIES_LOG_OK);
    flushLogger();
    ASSERT_EQ(readLen, 240U);
    EXPECT_EQ(verify1[0], (5U * 31U) & 0xFFU);

    // Disarmed full-partition erase clears only [0x080000, 0x083000)
    ASSERT_EQ(ariesLoggerEraseAllLogs(), ARIES_LOG_OK);
    flushLogger(300U);
    EXPECT_EQ(ariesLoggerLogCount(), 0U);
    EXPECT_FALSE(ariesLoggerIsStorageFull());
    EXPECT_EQ(nor.mem[0x07F500U], 0x5AU);
    EXPECT_EQ(nor.mem[0x083000U], 0xA5U);
    EXPECT_EQ(nor.mem[0x080000U], 0xFFU);
    EXPECT_EQ(nor.mem[0x082FFFU], 0xFFU);
}

// ============================================================================
// 4. Real MAVLink v2 Wire Log Transfer & Backpressure Tests
// ============================================================================

TEST_F(Phase10IntegrationTest, MavlinkWire_ListDownloadExact90EofSlicesUnknownAndCancel)
{
    resetAndProbe();
    openMavlinkPort();

    // 1) Empty flash -> LOG_ENTRY(id=0, num_logs=0, size=0)
    mavlink_message_t req{};
    mavlink_msg_log_request_list_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 0U, 0xFFFFU);
    pushMavMsg(req);
    auto frames = pumpMavlinkTicks(5U);
    auto findEntries = [](const std::vector<mavlink_message_t> &msgs) {
        std::vector<mavlink_log_entry_t> out;
        for (const auto &m : msgs) {
            if (m.msgid == MAVLINK_MSG_ID_LOG_ENTRY) {
                mavlink_log_entry_t e{};
                mavlink_msg_log_entry_decode(&m, &e);
                out.push_back(e);
            }
        }
        return out;
    };
    auto emptyEntries = findEntries(frames);
    ASSERT_EQ(emptyEntries.size(), 1U);
    EXPECT_EQ(emptyEntries[0].num_logs, 0U);
    EXPECT_EQ(emptyEntries[0].size, 0U);

    // 2) Record 3 logs: 68B, 180B (exact 2*90), 306B
    recordFixedLog(68U, 1U);
    recordFixedLog(180U, 2U);
    recordFixedLog(306U, 3U);

    // List subrange [2..3]
    mavlink_msg_log_request_list_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 2U, 3U);
    pushMavMsg(req);
    auto listFrames = pumpMavlinkTicks(10U);
    auto entries = findEntries(listFrames);
    ASSERT_EQ(entries.size(), 2U);
    EXPECT_EQ(entries[0].id, 2U);
    EXPECT_EQ(entries[0].num_logs, 3U);
    EXPECT_EQ(entries[0].last_log_num, 3U);
    EXPECT_EQ(entries[0].size, 180U);
    EXPECT_EQ(entries[1].id, 3U);
    EXPECT_EQ(entries[1].size, 306U);

    // 3) Download exact 180B log -> must include two 90B LOG_DATA plus trailing count=0 EOF
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 2U, 0U, 180U);
    pushMavMsg(req);
    auto dl2 = pumpMavlinkTicks(20U);
    std::vector<mavlink_log_data_t> data2;
    for (const auto &m : dl2) {
        if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
            mavlink_log_data_t d{};
            mavlink_msg_log_data_decode(&m, &d);
            data2.push_back(d);
        }
    }
    ASSERT_EQ(data2.size(), 3U);
    EXPECT_EQ(data2[0].ofs, 0U);
    EXPECT_EQ(data2[0].count, 90U);
    EXPECT_EQ(data2[1].ofs, 90U);
    EXPECT_EQ(data2[1].count, 90U);
    EXPECT_EQ(data2[2].ofs, 180U);
    EXPECT_EQ(data2[2].count, 0U);
    for (uint32_t i = 0; i < 90U; i++) {
        EXPECT_EQ(data2[0].data[i], static_cast<uint8_t>((2U * 31U + i * 7U) & 0xFFU));
        EXPECT_EQ(data2[1].data[i], static_cast<uint8_t>((2U * 31U + (i + 90U) * 7U) & 0xFFU));
    }

    // 4) Past-EOF, exact EOF, and unknown ID cleanly emit single count=0 packet
    const std::vector<std::pair<uint16_t, uint32_t>> eofProbes = {{2U, 180U}, {2U, 500U}, {99U, 0U}};
    for (const auto &probe : eofProbes) {
        const uint16_t qid = probe.first;
        const uint32_t qofs = probe.second;
        mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, qid, qofs, 90U);
        pushMavMsg(req);
        auto eofFrames = pumpMavlinkTicks(4U);
        bool sawZero = false;
        for (const auto &m : eofFrames) {
            if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
                mavlink_log_data_t d{};
                mavlink_msg_log_data_decode(&m, &d);
                if (d.id == qid && d.ofs == qofs && d.count == 0U) {
                    sawZero = true;
                }
            }
        }
        EXPECT_TRUE(sawZero) << "qid=" << qid << " qofs=" << qofs;
    }

    // 5) LOG_REQUEST_END cancels mid-transfer of 306B Log 3 cleanly
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 3U, 0U, 306U);
    pushMavMsg(req);
    auto headChunk = pumpMavlinkTicks(2U);
    size_t sentBeforeEnd = 0U;
    for (const auto &m : headChunk) {
        if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
            sentBeforeEnd++;
        }
    }
    EXPECT_GE(sentBeforeEnd, 1U);
    mavlink_msg_log_request_end_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1);
    pushMavMsg(req);
    auto afterEnd = pumpMavlinkTicks(15U);
    size_t sentAfterEnd = 0U;
    for (const auto &m : afterEnd) {
        if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
            sentAfterEnd++;
        }
    }
    EXPECT_EQ(sentAfterEnd, 0U);
}

TEST_F(Phase10IntegrationTest, MavlinkWire_WrongTargetRivalPeerDuplicateAndArmedErase)
{
    resetAndProbe();
    openMavlinkPort();
    recordFixedLog(306U, 4U);

    // Wrong target system (2 != 1) ignored
    mavlink_message_t req{};
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 2U, MAV_COMP_ID_AUTOPILOT1, 1U, 0U, 306U);
    pushMavMsg(req);
    auto wrongTgtFrames = pumpMavlinkTicks(5U);
    for (const auto &m : wrongTgtFrames) {
        EXPECT_NE(m.msgid, MAVLINK_MSG_ID_LOG_DATA);
    }

    // Start valid download from (255, 190), inject duplicate identical request AND rival (254, 190) cancel/list
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 1U, 0U, 306U);
    pushMavMsg(req);
    // Duplicate active request right behind it -> must not reset offset or duplicate chunks
    pushMavMsg(req);
    auto step1 = pumpMavlinkTicks(2U);
    // Rival peer tries LOG_REQUEST_END + LOG_REQUEST_LIST mid-stream -> ignored
    mavlink_msg_log_request_end_pack(254U, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1);
    pushMavMsg(req);
    mavlink_msg_log_request_list_pack(254U, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 0U, 0xFFFFU);
    pushMavMsg(req);
    auto step2 = pumpMavlinkTicks(25U);

    std::vector<uint8_t> reassembled(306U, 0U);
    std::vector<unsigned> hits(306U, 0U);
    auto ingest = [&](const std::vector<mavlink_message_t> &msgs) {
        for (const auto &m : msgs) {
            EXPECT_NE(m.msgid, MAVLINK_MSG_ID_LOG_ENTRY); // rival list ignored
            if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
                mavlink_log_data_t d{};
                mavlink_msg_log_data_decode(&m, &d);
                ASSERT_EQ(d.id, 1U);
                for (uint8_t k = 0; k < d.count; k++) {
                    ASSERT_LT(d.ofs + k, 306U);
                    reassembled[d.ofs + k] = d.data[k];
                    hits[d.ofs + k]++;
                }
            }
        }
    };
    ingest(step1);
    ingest(step2);
    for (size_t i = 0; i < 306U; i++) {
        EXPECT_EQ(hits[i], 1U) << "offset " << i;
        EXPECT_EQ(reassembled[i], static_cast<uint8_t>((4U * 31U + i * 7U) & 0xFFU));
    }

    // Armed LOG_ERASE must deny and preserve flash; disarmed LOG_ERASE must wipe cleanly
    ENABLE_ARMING_FLAG(ARMED);
    ariesLoggerSetArmed(true);
    mavlink_msg_log_erase_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1);
    pushMavMsg(req);
    auto armedEraseFrames = pumpMavlinkTicks(5U);
    bool sawDenyStatus = false;
    for (const auto &m : armedEraseFrames) {
        if (m.msgid == MAVLINK_MSG_ID_STATUSTEXT) {
            mavlink_statustext_t st{};
            mavlink_msg_statustext_decode(&m, &st);
            if (std::strstr(st.text, "denied") != nullptr) {
                sawDenyStatus = true;
            }
        }
    }
    EXPECT_TRUE(sawDenyStatus);
    EXPECT_EQ(ariesLoggerLogCount(), 1U);

    // Disarm -> LOG_ERASE wipes partition cleanly
    ariesLoggerSetArmed(false);
    DISABLE_ARMING_FLAG(ARMED);
    pushMavMsg(req);
    pumpMavlinkTicks(80U);
    EXPECT_EQ(ariesLoggerLogCount(), 0U);
}

TEST_F(Phase10IntegrationTest, MavlinkWire_SevereTxBackpressurePreservesBytesAndAllowsCommandAck)
{
    resetAndProbe();
    openMavlinkPort();
    recordFixedLog(450U, 11U); // 5 * 90 B chunks + trailing zero EOF

    mavlink_message_t req{};
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 1U, 0U, 450U);
    pushMavMsg(req);

    // Pump initial chunks + inject COMMAND_LONG(UINT16_MAX) under bounded 160 B FIFO / 32 B/tick drain backpressure
    auto partA = pumpMavlinkTicks(12U, 10U, 32U, 160U);
    mavlink_message_t cmdMsg{};
    mavlink_msg_command_long_pack(kGcsSys, kGcsComp, &cmdMsg, 1U, MAV_COMP_ID_AUTOPILOT1,
                                  UINT16_MAX, 0U, 0, 0, 0, 0, 0, 0, 0);
    pushMavMsg(cmdMsg);
    auto partB = pumpMavlinkTicks(80U, 10U, 32U, 160U);

    std::vector<uint8_t> reassembled(450U, 0U);
    std::vector<bool> seen(450U, false);
    bool sawTrailingEof = false;
    bool sawCmdAck = false;
    auto collect = [&](const std::vector<mavlink_message_t> &msgs) {
        for (const auto &m : msgs) {
            if (m.msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
                mavlink_command_ack_t ack{};
                mavlink_msg_command_ack_decode(&m, &ack);
                if (ack.command == UINT16_MAX && ack.result == MAV_RESULT_UNSUPPORTED) {
                    sawCmdAck = true;
                }
            } else if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
                mavlink_log_data_t d{};
                mavlink_msg_log_data_decode(&m, &d);
                if (d.id == 1U) {
                    if (d.count == 0U && d.ofs == 450U) {
                        sawTrailingEof = true;
                    }
                    for (uint8_t k = 0; k < d.count; k++) {
                        ASSERT_LT(d.ofs + k, 450U);
                        reassembled[d.ofs + k] = d.data[k];
                        seen[d.ofs + k] = true;
                    }
                }
            }
        }
    };
    collect(partA);
    collect(partB);

    EXPECT_TRUE(sawCmdAck);
    EXPECT_TRUE(sawTrailingEof);
    for (size_t i = 0; i < 450U; i++) {
        EXPECT_TRUE(seen[i]) << "missing offset " << i;
        EXPECT_EQ(reassembled[i], static_cast<uint8_t>((11U * 31U + i * 7U) & 0xFFU));
    }
}

// =============================================================================
// Runtime Concurrency Audit Batch 2 — RT2-05 (MAVLink Urgent Bypass & Heartbeat)
// =============================================================================

TEST_F(Phase10IntegrationTest, AuditRt2_05_UrgentCommandAck_BypassesBlockedBulkLogDataFrame)
{
    // Arrange: Queue a full 90-byte LOG_DATA frame (~109 B on wire with non-zero
    // tail byte) while UART0 keeps exactly 60 B free: too small for LOG_DATA,
    // plenty of room for a ~22 B COMMAND_ACK.
    resetAndProbe();
    openMavlinkPort();
    std::vector<uint8_t> payload(450U);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(((i * 37U + 19U) % 254U) + 1U); // non-zero bytes
    }
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerAppend(payload.data(), static_cast<uint32_t>(payload.size())), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    flushLogger();

    mavlink_message_t req{};
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 1U, 0U, 450U);
    pushMavMsg(req);

    // Fix free room at 60 B (cap=120, used=60) and stop draining so LOG_DATA stays blocked at head.
    simUartFifoUsed = 60U;
    (void)pumpMavlinkTicks(2U, 10U, 0U, 120U);

    // Act: Inject COMMAND_LONG(UINT16_MAX) while LOG_DATA remains blocked with 60 B free.
    mavlink_message_t cmdMsg{};
    mavlink_msg_command_long_pack(kGcsSys, kGcsComp, &cmdMsg, 1U, MAV_COMP_ID_AUTOPILOT1,
                                  UINT16_MAX, 0U, 0, 0, 0, 0, 0, 0, 0);
    pushMavMsg(cmdMsg);
    auto duringBackpressure = pumpMavlinkTicks(4U, 10U, 0U, 120U);

    bool sawImmediateAck = false;
    for (const auto &m : duringBackpressure) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
            mavlink_command_ack_t ack{};
            mavlink_msg_command_ack_decode(&m, &ack);
            if (ack.command == UINT16_MAX && ack.result == MAV_RESULT_UNSUPPORTED) {
                sawImmediateAck = true;
            }
        }
    }

    // Assert: Urgent COMMAND_ACK must emit while 60 B is free instead of waiting behind LOG_DATA.
    EXPECT_TRUE(sawImmediateAck)
        << "RT2-05: Urgent COMMAND_ACK (~22 B) was head-of-line blocked behind queued LOG_DATA (~109 B) with 60 B free";

    // Drain cleanly and confirm the queued log transfer still finishes intact.
    auto rest = pumpMavlinkTicks(80U, 10U, 32U, 160U);
    bool sawTrailingEof = false;
    for (const auto &m : rest) {
        if (m.msgid == MAVLINK_MSG_ID_LOG_DATA) {
            mavlink_log_data_t d{};
            mavlink_msg_log_data_decode(&m, &d);
            if (d.id == 1U && d.count == 0U && d.ofs == 450U) {
                sawTrailingEof = true;
            }
        }
    }
    EXPECT_TRUE(sawTrailingEof);
}

TEST_F(Phase10IntegrationTest, AuditRt2_05_HeartbeatStillRuns_WhileBulkLogDataIsBackpressured)
{
    // Arrange: Put a ~109 B LOG_DATA frame at the head of mavTxQueue with 60 B
    // free room (cannot fit LOG_DATA, easily fits a ~21 B HEARTBEAT).
    // Match telemetry.c default mavlink_extra2_rate = 2 Hz (500 ms heartbeat).
    resetAndProbe();
    freeMAVLinkTelemetryPort();
    telemetryConfig_System.mavlink_extra2_rate = 2U;
    openMavlinkPort();
    std::vector<uint8_t> payload(450U);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>(((i * 53U + 7U) % 254U) + 1U);
    }
    ASSERT_EQ(ariesLoggerStartLog(), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerAppend(payload.data(), static_cast<uint32_t>(payload.size())), ARIES_LOG_OK);
    ASSERT_EQ(ariesLoggerStopLog(), ARIES_LOG_OK);
    flushLogger();

    mavlink_message_t req{};
    mavlink_msg_log_request_data_pack(kGcsSys, kGcsComp, &req, 1U, MAV_COMP_ID_AUTOPILOT1, 1U, 0U, 450U);
    pushMavMsg(req);

    // Act: Hold backpressure steady at 60 B free for 1.5 s (> 1 Hz heartbeat interval).
    simUartFifoUsed = 60U;
    auto msgs = pumpMavlinkTicks(150U, 10U, 0U, 120U);

    // Assert: Periodic heartbeat must not be suppressed merely because bulk TX stays queued.
    bool sawHeartbeat = false;
    for (const auto &m : msgs) {
        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            sawHeartbeat = true;
            break;
        }
    }
    EXPECT_TRUE(sawHeartbeat)
        << "RT2-05: HEARTBEAT was suppressed for 1.5 s while bulk LOG_DATA waited in mavTxQueue";

    // Real-world flight consequence:
    // FIFO head-of-line blocking and returning early while mavTxQueueUsed() > 0
    // stall command ACKs and silence link heartbeats under sustained bulk TX load.
}

} // namespace

// =============================================================================
// Runtime Concurrency Audit Batch 6 — RT6-02 (Flush Closing Log Before Reboot)
// =============================================================================
#include <cstdio>

namespace {

TEST_F(Phase10IntegrationTest, AuditRt6_02_RebootAfterDisarm_CommitsClosingFlightBeforeReset)
{
    // Arrange: Load src/main/msp/msp.c and inspect mspRebootFn().
    // disarm() calls ariesLoggerStopLog(), which only marks sessionClosing=true
    // for a later 100 Hz logger task. An MSP firmware reboot runs immediately in
    // the same foreground call once disarmed, dropping the uncommitted flight.
    static const char *const prefixes[] = { "../../", "../", "./" };
    std::string mspSrc;
    for (const char *prefix : prefixes) {
        std::string path = std::string(prefix) + "src/main/msp/msp.c";
        FILE *f = std::fopen(path.c_str(), "rb");
        if (f) {
            std::fseek(f, 0, SEEK_END);
            const long sz = std::ftell(f);
            std::rewind(f);
            if (sz > 0) {
                mspSrc.assign(static_cast<size_t>(sz), '\0');
                mspSrc.resize(std::fread(&mspSrc[0], 1, static_cast<size_t>(sz), f));
            }
            std::fclose(f);
            break;
        }
    }
    ASSERT_FALSE(mspSrc.empty()) << "Failed to locate src/main/msp/msp.c";

    const size_t fnStart = mspSrc.find("static void mspRebootFn(");
    ASSERT_NE(fnStart, std::string::npos);
    const size_t resetPos = mspSrc.find("systemReset();", fnStart);
    ASSERT_NE(resetPos, std::string::npos);
    const std::string preResetBody = mspSrc.substr(fnStart, resetPos - fnStart);

    // Assert: mspRebootFn() must flush/commit any pending closing ARIES logger
    // session (bounded) before invoking systemReset().
    const bool flushesLogger = (preResetBody.find("ariesLogger") != std::string::npos) ||
                               (preResetBody.find("aries_logger") != std::string::npos);
    EXPECT_TRUE(flushesLogger)
        << "RT6-02: mspRebootFn() calls systemReset() immediately after motorShutdown() without committing a closing ariesLogger session";

    // Real-world flight consequence:
    // Rebooting right after disarm leaves valid DATA frames on SPI3 without the
    // trailing COMMIT frame, so the boot scanner drops the just-ended flight.
}

} // namespace

// ============================================================================
// C Link-Time Stubs for Scheduler, MAVLink, SPI3, and Logger Task Integration
// ============================================================================
extern "C" {
void ariesPhase10TestSystemTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 5U;
}
void ariesPhase10TestGyroTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 15U;
    simGyroRuns++;
    simFilterReady = true;
    simPidReady = true;
}
void ariesPhase10TestFilterTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 35U;
    simFilterRuns++;
}
void ariesPhase10TestPidTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 45U;
    simPidRuns++;
}
bool ariesPhase10TestRxCheck(timeUs_t currentTimeUs, timeDelta_t currentDeltaTimeUs)
{
    (void)currentTimeUs;
    return simRxReady && (currentDeltaTimeUs >= TASK_PERIOD_HZ(50));
}
void ariesPhase10TestRxTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 25U;
    simRxRuns++;
}
void ariesPhase10TestTelemetryTask(timeUs_t currentTimeUs)
{
    (void)currentTimeUs;
    simTimeUs += 10U;
    simTelemetryRuns++;
    handleMAVLinkTelemetry();
}
void ariesPhase10TestLoggerTask(timeUs_t nowUs)
{
    ariesLoggerTaskStep(static_cast<uint32_t>(nowUs));
    simTimeUs += 20U;
    simLoggerRuns++;
}

gpsLocation_t GPS_home_llh{};
gpsSolutionData_t gpsSol{};
attitudeEulerAngles_t attitude{};
uint8_t armingFlags;
uint16_t flightModeFlags;
uint8_t stateFlags;
uint16_t rssi;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
rxRuntimeState_t rxRuntimeState{};
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
mixerConfig_t mixerConfig_System{};
telemetryConfig_t telemetryConfig_System{};
serialPort_t *telemetrySharedPort = nullptr;
const uint32_t baudRates[BAUD_COUNT] = { 0, 9600, 19200, 38400, 57600, 115200 };
uint32_t SystemCoreClock = 100000000U;

uint32_t millis(void) { return simTimeUs / 1000U; }
uint32_t micros(void) { return simTimeUs; }
int32_t clockCyclesToMicros(int32_t cycles) { return cycles / 100; }
int32_t clockCyclesTo10thMicros(int32_t cycles) { return cycles / 10; }
int32_t clockCyclesTo100thMicros(int32_t cycles) { return cycles; }
uint32_t clockMicrosToCycles(uint32_t us) { return us * 100U; }
uint32_t getCycleCounter(void) { return simTimeUs * 100U; }

bool sensors(uint32_t mask) { return (sensorMask & mask) != 0U; }
bool failsafeIsActive(void) { return failsafeActive; }
failsafePhase_e failsafePhase(void) { return simFailsafePhase; }
int32_t getEstimatedAltitudeCm(void) { return simAltCm; }
bool isBatteryVoltageConfigured(void) { return batteryConfigured; }
uint16_t getBatteryVoltage(void) { return simVbatCv; }
uint16_t getBatteryAverageCellVoltage(void) { return simVbatCv; }
uint8_t getBatteryCellCount(void) { return 4U; }
uint8_t calculateBatteryPercentageRemaining(void) { return 80U; }
batteryState_e getBatteryState(void) { return batteryConfigured ? BATTERY_OK : BATTERY_NOT_PRESENT; }
bool isAmperageConfigured(void) { return amperageConfigured; }
int32_t getAmperage(void) { return simCurrCa; }
int32_t getMAhDrawn(void) { return 0; }
uint16_t getRssi(void) { return 0; }

bool flightPlanNavIsActive(void) { return simPlanActive; }
uint8_t flightPlanNavGetCurrentIndex(void) { return simPlanWp; }
void flightPlanNavSetReachedListener(void (*)(uint8_t)) {}

armingDisableFlags_e getArmingDisableFlags(void) { return static_cast<armingDisableFlags_e>(0); }
const char *getArmingDisableFlagName(armingDisableFlags_e) { return nullptr; }
void disarm(flightLogDisarmReason_e) {}
void rcModeClearExternalOverrides(void) {}
void rcModeSetExternalOverride(boxId_e, bool) {}
void motorShutdown(void) {}
void systemReset(void) {}
void systemResetToBootloader(bootloaderRequestType_e) {}
void GPS_reset_home_position(void) {}

void rxFrameCheck(timeUs_t, timeDelta_t) {}
gyroDev_t testGyroDev{};
gyroDev_t *gyroActiveDev(void) { return &testGyroDev; }
bool gyroFilterReady(void) { const bool r = simFilterReady; simFilterReady = false; return r; }
bool pidLoopReady(void) { const bool r = simPidReady; simPidReady = false; return r; }
void failsafeCheckDataFailurePeriod(void) {}
void failsafeUpdateState(void) {}

serialPortIdentifier_e telemetryProviderPort(uint8_t) { return SERIAL_PORT_UART0; }
uint8_t telemetryProviderBaud(uint8_t, serialPortIdentifier_e) { return BAUD_115200; }
bool telemetryCheckRxPortShared(serialPortIdentifier_e, SerialRXType) { return false; }
bool telemetryDetermineEnabledState(portSharing_e) { return simTelemetryEnabled; }
portSharing_e determinePortSharing(serialPortIdentifier_e, serialPortFunction_e) { return PORTSHARING_NOT_SHARED; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr,
                             void *, uint32_t, portMode_e, portOptions_e) { return &simSerialPort; }
void closeSerialPort(serialPort_t *) {}
void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
uint32_t serialRxBytesWaiting(const serialPort_t *) { return static_cast<uint32_t>(simRxBytes.size()); }
uint8_t serialRead(serialPort_t *)
{
    const uint8_t b = simRxBytes.front();
    simRxBytes.pop_front();
    return b;
}
uint32_t serialTxBytesFree(const serialPort_t *)
{
    return (simUartFifoUsed < simUartFifoCap) ? static_cast<uint32_t>(simUartFifoCap - simUartFifoUsed) : 0U;
}
void serialWrite(serialPort_t *, uint8_t byte)
{
    if (simUartFifoUsed < simUartFifoCap) {
        simUartFifoUsed++;
    }
    simTxBytes.push_back(byte);
}
}
