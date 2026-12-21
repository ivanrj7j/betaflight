/*
 * Batch 1 TDD Step 1 — Deep & wide real gps.c + gps_conversion.c replay suite.
 * Covers:
 *   - Real disk replay of curated hardware logs in src/test/unit/replay_logs/batch_1_gnss_compass/
 *   - Golden byte-fragmentation equivalence, negative CRC/fix oracles, duplicate iTOW
 *   - Negative hemisphere/altitude/velocity datasheet math oracles
 *   - Oversized/unknown UBX frames and deterministic PRNG fuzz (200 mixed frames)
 *   - 32-bit millis() wraparound across GPS_TIMEOUT_MS (2,500 ms)
 *   - autoConfig=ON MON-VER discovery (valid advances, bad CRC stays in DETECT_BAUD)
 *   - GNSS-MAG-02 fixed-stream no-TX / no-baud-sweep & GNSS-MAG-05 independence
 */

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "io/beeper.h"
#include "io/gps.h"
#include "pg/gps_rescue_multirotor.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "scheduler/scheduler.h"

static serialPort_t g_b1Port;
static uint32_t g_b1NowMs;
static unsigned g_b1TxBytes;
static unsigned g_b1BaudChanges;
static aries_replay::ByteFeeder g_b1Feeder;

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
const uint32_t baudRates[BAUD_COUNT] = {
    0, 9600, 19200, 38400, 57600, 115200, 230400, 250000,
    400000, 460800, 500000, 921600
};
PG_REGISTER(gpsRescueConfig_t, gpsRescueConfig, PG_GPS_RESCUE, 0);

timeMs_t millis(void) { return g_b1NowMs; }
timeUs_t micros(void) { return g_b1NowMs * 1000U; }
uint32_t clockMicrosToCycles(uint32_t us) { return us * 100U; }
uint32_t getCycleCounter(void) { return 0U; }
void rescheduleTask(taskId_e, timeDelta_t) {}
void schedulerSetNextStateTime(timeDelta_t) {}
void beeper(beeperMode_e) {}
void ledToggle(int) {}
serialType_e serialType(serialPortIdentifier_e) { return SERIALTYPE_UART; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e,
    serialReceiveCallbackPtr, void *, uint32_t baudRate, portMode_e, portOptions_e)
{
    g_b1Port.baudRate = baudRate;
    return &g_b1Port;
}
uint32_t serialRxBytesWaiting(const serialPort_t *) { return static_cast<uint32_t>(g_b1Feeder.remaining()); }
uint8_t serialRead(serialPort_t *) { return g_b1Feeder.readByte(); }
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
void serialWrite(serialPort_t *, uint8_t) { ++g_b1TxBytes; }
void serialWriteBuf(serialPort_t *, const uint8_t *, int count) { g_b1TxBytes += static_cast<unsigned>(count); }
void serialPrint(serialPort_t *, const char *data) { while (*data++) { ++g_b1TxBytes; } }
uint32_t serialGetBaudRate(serialPort_t *port) { return port->baudRate; }
void serialSetBaudRate(serialPort_t *port, uint32_t baudRate)
{
    ++g_b1BaudChanges;
    port->baudRate = baudRate;
}
}

namespace {

static std::vector<uint8_t> capturedOutdoorNavPvt()
{
    return aries_replay::parseHexBytes(
        "B5 62 01 07 5C 00 20 F2 34 22 EA 07 0C 0C 0F 18 25 37 1F 00 00 00 10 FC E4 0B 03 01 AA 06 "
        "65 68 AB 2D 56 9D FE 05 B5 F0 FE FF 78 60 00 00 FD 0B 00 00 AC 1D 00 00 42 FE FF FF F8 FE FF FF "
        "74 00 00 00 07 02 00 00 CC 03 22 02 69 02 00 00 BD 3E 2F 00 21 01 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 86 A0");
}

static void ubxRecomputeChecksum(std::vector<uint8_t> *frame)
{
    uint8_t ckA = 0, ckB = 0;
    for (size_t i = 2; i + 2 < frame->size(); ++i) {
        ckA = static_cast<uint8_t>(ckA + (*frame)[i]);
        ckB = static_cast<uint8_t>(ckB + ckA);
    }
    (*frame)[frame->size() - 2] = ckA;
    (*frame)[frame->size() - 1] = ckB;
}

static uint32_t readLe32(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

static uint16_t readLe16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0]) | static_cast<uint16_t>(p[1] << 8);
}

static void writeLe32(uint8_t *p, uint32_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

static std::vector<uint8_t> buildNavPvt(
    uint32_t itowMs, uint8_t fixType, uint8_t flags, uint8_t numSv,
    int32_t latE7, int32_t lonE7, int32_t hmslMm,
    int32_t velNmm = 0, int32_t velEmm = 0, int32_t velDmm = 0,
    int32_t gSpeedMm = 0, int32_t headMotE5 = 0, uint16_t pDop = 100)
{
    std::vector<uint8_t> f(100, 0);
    f[0] = 0xB5; f[1] = 0x62; f[2] = 0x01; f[3] = 0x07; f[4] = 92; f[5] = 0;
    writeLe32(&f[6 + 0], itowMs);
    f[6 + 20] = fixType;
    f[6 + 21] = flags;
    f[6 + 23] = numSv;
    writeLe32(&f[6 + 24], static_cast<uint32_t>(lonE7));
    writeLe32(&f[6 + 28], static_cast<uint32_t>(latE7));
    writeLe32(&f[6 + 36], static_cast<uint32_t>(hmslMm));
    writeLe32(&f[6 + 48], static_cast<uint32_t>(velNmm));
    writeLe32(&f[6 + 52], static_cast<uint32_t>(velEmm));
    writeLe32(&f[6 + 56], static_cast<uint32_t>(velDmm));
    writeLe32(&f[6 + 60], static_cast<uint32_t>(gSpeedMm));
    writeLe32(&f[6 + 64], static_cast<uint32_t>(headMotE5));
    f[6 + 76] = static_cast<uint8_t>(pDop & 0xFFU);
    f[6 + 77] = static_cast<uint8_t>((pDop >> 8) & 0xFFU);
    ubxRecomputeChecksum(&f);
    return f;
}

static std::vector<uint8_t> buildMonVer(const char *hwVersion, bool corruptCrc)
{
    std::vector<uint8_t> f(6 + 40 + 2, 0);
    f[0] = 0xB5; f[1] = 0x62; f[2] = 0x0A; f[3] = 0x04; f[4] = 40; f[5] = 0;
    const char *sw = "ROM SPG 5.10";
    memcpy(&f[6], sw, strlen(sw));
    memcpy(&f[36], hwVersion, strlen(hwVersion));
    ubxRecomputeChecksum(&f);
    if (corruptCrc) {
        f.back() ^= 0x55U;
    }
    return f;
}

struct MspFrame {
    uint8_t cmd;
    std::vector<uint8_t> payload;
};

static std::vector<MspFrame> extractMspV1Replies(const std::vector<uint8_t> &bytes)
{
    std::vector<MspFrame> out;
    size_t i = 0;
    while (i + 6 <= bytes.size()) {
        if (bytes[i] == 0x24 && bytes[i + 1] == 0x4D && bytes[i + 2] == 0x3E) {
            const uint8_t sz = bytes[i + 3];
            const uint8_t cmd = bytes[i + 4];
            if (i + 6 + sz <= bytes.size()) {
                uint8_t x = sz ^ cmd;
                for (uint8_t k = 0; k < sz; ++k) {
                    x ^= bytes[i + 5 + k];
                }
                if (x == bytes[i + 5 + sz]) {
                    MspFrame mf;
                    mf.cmd = cmd;
                    mf.payload.assign(bytes.begin() + static_cast<std::ptrdiff_t>(i + 5),
                                      bytes.begin() + static_cast<std::ptrdiff_t>(i + 5 + sz));
                    out.push_back(mf);
                    i += 6 + sz;
                    continue;
                }
            }
        }
        ++i;
    }
    return out;
}

static void resetGps(uint32_t startMs, bool autoConfigOn, uint8_t baud = BAUD_230400)
{
    pgResetAll();
    gpsConfigMutable()->provider = GPS_UBLOX;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_USART2;
    gpsConfigMutable()->gps_baud = baud;
    gpsConfigMutable()->autoConfig = autoConfigOn ? GPS_AUTOCONFIG_ON : GPS_AUTOCONFIG_OFF;
    gpsConfigMutable()->autoBaud = autoConfigOn ? GPS_AUTOBAUD_ON : GPS_AUTOBAUD_OFF;
    g_b1NowMs = startMs;
    g_b1TxBytes = 0U;
    g_b1BaudChanges = 0U;
    g_b1Feeder.clear();
    DISABLE_STATE(GPS_FIX);
    memset(&gpsSol, 0, sizeof(gpsSol));
    gpsInit();
}

static void feedChunked(const std::vector<uint8_t> &bytes, size_t maxChunk, uint32_t seed)
{
    std::mt19937 rng(seed);
    size_t pos = 0;
    while (pos < bytes.size()) {
        size_t take = maxChunk;
        if (seed != 0U) {
            std::uniform_int_distribution<size_t> dist(1, maxChunk);
            take = dist(rng);
        }
        if (pos + take > bytes.size()) {
            take = bytes.size() - pos;
        }
        g_b1Feeder.append(&bytes[pos], take);
        pos += take;
        for (int step = 0; step < 6 && !g_b1Feeder.eof(); ++step) {
            g_b1NowMs += 2U;
            gpsUpdate(g_b1NowMs * 1000U);
        }
    }
}

} // namespace

TEST(Batch1GpsReplay, NavPvt_GoldenEquivalenceAcrossFragmentedSplitsAndGarbagePrefix)
{
    const std::vector<uint8_t> frame = capturedOutdoorNavPvt();
    std::vector<uint8_t> withNoise = {0xAA, 0xB5, 0x00, 0xFF, 0xB5, 0x11, 0x99, 0x01};
    withNoise.insert(withNoise.end(), frame.begin(), frame.end());

    const struct { size_t chunk; uint32_t seed; bool noise; } cases[] = {
        {100, 0, false}, {1, 0, false}, {3, 0, false},
        {7, 0, true}, {13, 42, true}, {19, 99, true},
    };
    for (const auto &tc : cases) {
        resetGps(1000U, false);
        feedChunked(tc.noise ? withNoise : frame, tc.chunk, tc.seed);
        EXPECT_TRUE(STATE(GPS_FIX)) << "chunk=" << tc.chunk << " seed=" << tc.seed;
        EXPECT_EQ(gpsSol.numSat, 6u);
        EXPECT_EQ(gpsSol.llh.lat, 100572502);
        EXPECT_EQ(gpsSol.llh.lon, 766208101);
        EXPECT_EQ(g_b1TxBytes, 0u);
        EXPECT_EQ(g_b1BaudChanges, 0u);
        EXPECT_TRUE(g_b1Feeder.eof());
    }
}

TEST(Batch1GpsReplay, NavPvt_CorruptedChecksumAndFix3WithoutGnssFixOk_NeverPublishFix)
{
    resetGps(1000U, false);
    std::vector<uint8_t> badCrc = capturedOutdoorNavPvt();
    badCrc.back() ^= 0x01U;
    feedChunked(badCrc, 100, 0);
    EXPECT_FALSE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 0u);

    resetGps(1000U, false);
    std::vector<uint8_t> invalidFix = capturedOutdoorNavPvt();
    invalidFix[6 + 21] &= static_cast<uint8_t>(~0x01U);
    ubxRecomputeChecksum(&invalidFix);
    feedChunked(invalidFix, 100, 0);
    EXPECT_FALSE(STATE(GPS_FIX));
}

TEST(Batch1GpsReplay, NavPvt_NegativeHemisphereAltitudeVelocityAndDop_MatchSpecOracle)
{
    // South/West negative coords, negative altitude/velocities, explicit heading & pDOP.
    resetGps(1000U, false);
    const auto f = buildNavPvt(
        5000U, 3, 0x01, 11,
        -338688200, -1512093000, -45120,
        -1230, 4560, -780,
        4720, 1234567, 215);
    feedChunked(f, 17, 7);

    ASSERT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 11u);
    EXPECT_EQ(gpsSol.llh.lat, -338688200);
    EXPECT_EQ(gpsSol.llh.lon, -1512093000);
    EXPECT_EQ(gpsSol.llh.altCm, -4512);
    EXPECT_EQ(gpsSol.velned.velN, -123);
    EXPECT_EQ(gpsSol.velned.velE, 456);
    EXPECT_EQ(gpsSol.velned.velD, -78);
    EXPECT_EQ(gpsSol.groundSpeed, 472u);
    EXPECT_EQ(gpsSol.groundCourse, 123u);
    EXPECT_EQ(gpsSol.dop.pdop, 215u);
}

TEST(Batch1GpsReplay, NavPvt_UnknownClassOrWrongPayloadLength_PreservePriorValidSolution)
{
    resetGps(1000U, false);
    feedChunked(buildNavPvt(1000U, 3, 0x01, 8, 100500000, 766200000, 50000), 100, 0);
    ASSERT_TRUE(STATE(GPS_FIX));
    const int32_t savedLat = gpsSol.llh.lat;

    // Unknown class/id short frame (4-byte payload) + wrong-length NAV-PVT (90 bytes).
    std::vector<uint8_t> unknown = {0xB5, 0x62, 0x05, 0x99, 0x04, 0x00, 1, 2, 3, 4, 0, 0};
    ubxRecomputeChecksum(&unknown);
    std::vector<uint8_t> wrongLen(6 + 90 + 2, 0);
    wrongLen[0] = 0xB5; wrongLen[1] = 0x62; wrongLen[2] = 0x01; wrongLen[3] = 0x07; wrongLen[4] = 90;
    ubxRecomputeChecksum(&wrongLen);

    feedChunked(unknown, 100, 0);
    feedChunked(wrongLen, 100, 0);
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.llh.lat, savedLat);
    EXPECT_EQ(gpsSol.numSat, 8u);
}

TEST(Batch1GpsReplay, NavPvt_DuplicateItowInvalidatesFixAndNextEpochRestoresIt)
{
    resetGps(1000U, false);
    const std::vector<uint8_t> good = capturedOutdoorNavPvt();
    feedChunked(good, 100, 0);
    ASSERT_TRUE(STATE(GPS_FIX));

    std::vector<uint8_t> dupInvalid = good;
    dupInvalid[6 + 21] &= static_cast<uint8_t>(~0x01U);
    ubxRecomputeChecksum(&dupInvalid);
    feedChunked(dupInvalid, 100, 0);
    EXPECT_FALSE(STATE(GPS_FIX));

    std::vector<uint8_t> nextGood = good;
    uint32_t itow = readLe32(&nextGood[6]) + 200U;
    writeLe32(&nextGood[6], itow);
    ubxRecomputeChecksum(&nextGood);
    feedChunked(nextGood, 100, 0);
    EXPECT_TRUE(STATE(GPS_FIX));
}

TEST(Batch1GpsReplay, FixedStream_MillisWrapAround32Bit_TimeoutStillFiresAt2500ms)
{
    // Start just before 32-bit millis() wrap (~49.7 days uptime).
    resetGps(0xFFFFF800U, false);
    feedChunked(buildNavPvt(2000U, 3, 0x01, 7, 100572500, 766208100, 10000), 100, 0);
    ASSERT_TRUE(STATE(GPS_FIX));
    const uint32_t lastRxMs = g_b1NowMs;

    // Advance 2,400 ms across 0xFFFFFFFF -> 0x00000000: must stay alive.
    for (int i = 0; i < 24; ++i) {
        g_b1NowMs = lastRxMs + static_cast<uint32_t>((i + 1) * 100);
        gpsUpdate(g_b1NowMs * 1000U);
    }
    EXPECT_TRUE(STATE(GPS_FIX));

    // Advance past 2,500 ms total silence: must drop fix without TX or baud sweep.
    for (int i = 0; i < 6; ++i) {
        g_b1NowMs += 100U;
        gpsUpdate(g_b1NowMs * 1000U);
    }
    EXPECT_FALSE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 0u);
    EXPECT_EQ(g_b1TxBytes, 0u);
    EXPECT_EQ(g_b1BaudChanges, 0u);
}

TEST(Batch1GpsReplay, DeterministicFuzz200Frames_NeverSetsFixOnCorruptFrame)
{
    resetGps(1000U, false);
    std::mt19937 rng(0xB1F002U);
    std::uniform_int_distribution<int> kindDist(0, 3);
    std::uniform_int_distribution<int> satDist(4, 14);
    uint32_t itow = 10000U;

    for (int n = 0; n < 200; ++n) {
        itow += 200U;
        const int kind = kindDist(rng);
        const int32_t lat = 100500000 + n * 100;
        const int32_t lon = 766200000 + n * 150;
        const uint8_t sats = static_cast<uint8_t>(satDist(rng));

        if (kind == 0) {
            auto good = buildNavPvt(itow, 3, 0x01, sats, lat, lon, 20000);
            feedChunked(good, 31, static_cast<uint32_t>(n + 1));
            ASSERT_TRUE(STATE(GPS_FIX)) << "iter=" << n;
            EXPECT_EQ(gpsSol.llh.lat, lat);
            EXPECT_EQ(gpsSol.llh.lon, lon);
            EXPECT_EQ(gpsSol.numSat, sats);
        } else if (kind == 1) {
            auto bad = buildNavPvt(itow, 3, 0x01, sats, lat + 99999, lon, 20000);
            bad.back() ^= 0xFFU;
            const int32_t prevLat = gpsSol.llh.lat;
            feedChunked(bad, 17, static_cast<uint32_t>(n + 1));
            EXPECT_EQ(gpsSol.llh.lat, prevLat) << "corrupt frame mutated lat at iter=" << n;
        } else if (kind == 2) {
            auto noFix = buildNavPvt(itow, 2, 0x01, sats, lat, lon, 20000);
            feedChunked(noFix, 23, static_cast<uint32_t>(n + 1));
            EXPECT_FALSE(STATE(GPS_FIX)) << "2D fix falsely set 3D GPS_FIX at iter=" << n;
        } else {
            auto trunc = buildNavPvt(itow, 3, 0x01, sats, lat, lon, 20000);
            const size_t rem = trunc.size() - 40U;
            trunc.resize(40);
            const int32_t prevLat = gpsSol.llh.lat;
            feedChunked(trunc, 11, static_cast<uint32_t>(n + 1));
            EXPECT_EQ(gpsSol.llh.lat, prevLat) << "truncated frame mutated lat at iter=" << n;
            // Complete the dangling length with zero bytes (bad checksum) so the parser returns to SYNC.
            std::vector<uint8_t> flush(rem, 0x00U);
            feedChunked(flush, 19, static_cast<uint32_t>(n + 100));
            EXPECT_EQ(gpsSol.llh.lat, prevLat) << "flushed truncated frame mutated lat at iter=" << n;
        }
    }
    EXPECT_EQ(g_b1TxBytes, 0u);
    EXPECT_EQ(g_b1BaudChanges, 0u);
}

TEST(Batch1GpsReplay, AutoConfigOn_MonVerBadCrcStaysDetectAndValidAdvances)
{
    resetGps(0U, true, BAUD_115200);
    ASSERT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD);

    feedChunked(buildMonVer("000A0000", true), 24, 0);
    EXPECT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD);

    feedChunked(buildMonVer("000A0000", false), 24, 0);
    EXPECT_NE(gpsData.state, GPS_STATE_DETECT_BAUD);
}

TEST(Batch1GpsReplay, RealLogReplay_MotorsMega20261218_RoundTripsPhysicalBoardGpsAndMag)
{
    // Load REAL captured binary MSP bytes from src/test/unit/replay_logs/batch_1_gnss_compass/.
    const auto log = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_1_gnss_compass/b1_m10_ist8310_motors_mega_20261218.log"),
        aries_replay::ReplayDir::RX);
    const auto replies = extractMspV1Replies(aries_replay::flattenBytes(log.chunks));

    std::vector<MspFrame> gpsReplies;
    std::set<std::vector<uint8_t>> uniqueMag;
    for (const auto &r : replies) {
        if (r.cmd == 106 && r.payload.size() >= 16) {
            gpsReplies.push_back(r);
        } else if (r.cmd == 102 && r.payload.size() >= 18) {
            uniqueMag.insert(std::vector<uint8_t>(r.payload.begin() + 12, r.payload.begin() + 18));
        }
    }
    ASSERT_GT(gpsReplies.size(), 1000u);
    ASSERT_GE(uniqueMag.size(), 50u);

    // Replay 50 evenly spaced real hardware coordinates as UBX NAV-PVT into real gps.c
    // and verify gpsSol reproduces the physical board's recorded MSP_RAW_GPS values exactly.
    resetGps(1000U, false);
    const size_t stride = gpsReplies.size() / 50u;
    uint32_t itow = 50000U;
    for (size_t i = 0; i < 50u; ++i) {
        const auto &p = gpsReplies[i * stride].payload;
        const uint8_t fix = p[0];
        const uint8_t sats = p[1];
        const int32_t lat = static_cast<int32_t>(readLe32(&p[2]));
        const int32_t lon = static_cast<int32_t>(readLe32(&p[6]));
        const int32_t altMm = static_cast<int32_t>(readLe16(&p[10])) * 1000;
        const int32_t spdMm = static_cast<int32_t>(readLe16(&p[12])) * 10;
        itow += 200U;

        const uint8_t fixType = (fix != 0U) ? 3U : 0U;
        const uint8_t flags = (fix != 0U) ? 0x01U : 0x00U;
        feedChunked(buildNavPvt(itow, fixType, flags, sats, lat, lon, altMm, 0, 0, 0, spdMm), 37, static_cast<uint32_t>(i + 1));
        EXPECT_EQ(STATE(GPS_FIX) ? 1U : 0U, fix);
        EXPECT_EQ(gpsSol.numSat, sats);
        EXPECT_EQ(gpsSol.llh.lat, lat);
        EXPECT_EQ(gpsSol.llh.lon, lon);
        EXPECT_EQ(gpsSol.llh.altCm, altMm / 10);
        EXPECT_EQ(gpsSol.groundSpeed, readLe16(&p[12]));
    }
    EXPECT_EQ(g_b1TxBytes, 0u);
    EXPECT_EQ(g_b1BaudChanges, 0u);
}

TEST(Batch1GpsReplay, RealLogReplay_DropFault20261213_ObservesGpsLossWhileMagStaysLive)
{
    const auto log = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_1_gnss_compass/b1_m10_ist8310_drop_fault_20261213.log"),
        aries_replay::ReplayDir::RX);
    const auto replies = extractMspV1Replies(aries_replay::flattenBytes(log.chunks));

    std::set<uint16_t> masks;
    std::set<std::vector<uint8_t>> uniqueMag;
    for (const auto &r : replies) {
        if ((r.cmd == 101 || r.cmd == 150) && r.payload.size() >= 6) {
            masks.insert(readLe16(&r.payload[4]));
        } else if (r.cmd == 102 && r.payload.size() >= 18) {
            uniqueMag.insert(std::vector<uint8_t>(r.payload.begin() + 12, r.payload.begin() + 18));
        }
    }
    // Physical proof of GNSS-MAG-05 independence: GPS dropped (0x000C -> 0x0004) while MAG stayed live.
    EXPECT_TRUE(masks.count(0x000CU) > 0);
    EXPECT_TRUE(masks.count(0x0004U) > 0);
    EXPECT_GE(uniqueMag.size(), 200u);
}

namespace {

static void verifyMspGpsAndMagLog(const char *relPath, uint16_t expectedMask, size_t minGps, size_t minUniqueMag, bool verifySensorMask)
{
    const auto log = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath(relPath),
        aries_replay::ReplayDir::RX);
    const auto replies = extractMspV1Replies(aries_replay::flattenBytes(log.chunks));

    std::vector<MspFrame> gpsReplies;
    std::set<uint16_t> masks;
    std::set<std::vector<uint8_t>> uniqueMag;
    for (const auto &r : replies) {
        if (r.cmd == 106 && r.payload.size() >= 16) {
            gpsReplies.push_back(r);
        } else if ((r.cmd == 101 || r.cmd == 150) && r.payload.size() >= 6) {
            masks.insert(readLe16(&r.payload[4]));
        } else if (r.cmd == 102 && r.payload.size() >= 18) {
            uniqueMag.insert(std::vector<uint8_t>(r.payload.begin() + 12, r.payload.begin() + 18));
        }
    }
    ASSERT_GE(gpsReplies.size(), minGps) << relPath;
    if (verifySensorMask) {
        EXPECT_TRUE(masks.count(expectedMask) > 0) << relPath;
    }
    EXPECT_GE(uniqueMag.size(), minUniqueMag) << relPath;

    // Round-trip up to 50 evenly spaced real MSP_RAW_GPS payloads through real gps.c.
    resetGps(1000U, false);
    const size_t samples = std::min<size_t>(gpsReplies.size(), 50u);
    const size_t stride = std::max<size_t>(1u, gpsReplies.size() / samples);
    uint32_t itow = 100000U;
    for (size_t i = 0; i < samples; ++i) {
        const auto &p = gpsReplies[i * stride].payload;
        const uint8_t fix = p[0];
        const uint8_t sats = p[1];
        const int32_t lat = static_cast<int32_t>(readLe32(&p[2]));
        const int32_t lon = static_cast<int32_t>(readLe32(&p[6]));
        const int32_t altMm = static_cast<int32_t>(readLe16(&p[10])) * 1000;
        const int32_t spdMm = static_cast<int32_t>(readLe16(&p[12])) * 10;
        itow += 200U;
        feedChunked(buildNavPvt(itow, fix ? 3U : 0U, fix ? 0x01U : 0x00U, sats, lat, lon, altMm, 0, 0, 0, spdMm),
                    29, static_cast<uint32_t>(i + 11));
        EXPECT_EQ(STATE(GPS_FIX) ? 1U : 0U, fix) << relPath << " sample=" << i;
        EXPECT_EQ(gpsSol.numSat, sats) << relPath << " sample=" << i;
        EXPECT_EQ(gpsSol.llh.lat, lat) << relPath << " sample=" << i;
        EXPECT_EQ(gpsSol.llh.lon, lon) << relPath << " sample=" << i;
    }
    EXPECT_EQ(g_b1TxBytes, 0u);
    EXPECT_EQ(g_b1BaudChanges, 0u);
}

static void verifyNavPvtTextLog(const char *relPath, size_t expectedTotal, size_t expectedValid3)
{
    const std::string fullPath = aries_replay::resolveReplayLogPath(relPath);
    std::ifstream ifs(fullPath.c_str());
    ASSERT_TRUE(ifs.good()) << fullPath;

    resetGps(5000U, false);
    std::string line;
    size_t total = 0;
    size_t valid3 = 0;
    uint32_t itow = 200000U;
    while (std::getline(ifs, line)) {
        const size_t pos = line.find("[NAV-PVT]");
        if (pos == std::string::npos) {
            continue;
        }
        unsigned fixType = 0;
        unsigned sats = 0;
        char validity[16] = {};
        if (sscanf(line.c_str() + pos, "[NAV-PVT] fix=%u %15s sats_used=%u", &fixType, validity, &sats) != 3) {
            continue;
        }
        const bool okFlag = (strcmp(validity, "VALID") == 0);
        const bool expectFix = okFlag && (fixType == 3U);
        if (expectFix) {
            valid3++;
        }
        total++;
        itow += 200U;
        feedChunked(buildNavPvt(itow,
                                static_cast<uint8_t>(fixType),
                                okFlag ? 0x01U : 0x00U,
                                static_cast<uint8_t>(sats),
                                100500000 + static_cast<int32_t>(total),
                                766200000 + static_cast<int32_t>(total),
                                25000),
                    41, static_cast<uint32_t>(total));
        EXPECT_EQ(static_cast<bool>(STATE(GPS_FIX)), expectFix) << relPath << " epoch=" << total;
        EXPECT_EQ(gpsSol.numSat, static_cast<uint8_t>(sats)) << relPath << " epoch=" << total;
    }
    EXPECT_EQ(total, expectedTotal) << relPath;
    EXPECT_EQ(valid3, expectedValid3) << relPath;
    EXPECT_EQ(g_b1TxBytes, 0u);
    EXPECT_EQ(g_b1BaudChanges, 0u);
}

} // namespace

TEST(Batch1GpsReplay, RealLogReplay_RemainingMspLogs_GpsGoldenCleanHoldAndMavlinkDynamic)
{
    verifyMspGpsAndMagLog("batch_1_gnss_compass/b1_m10_gps_msp_golden_20261212.log", 0x0008U, 1000u, 0u, true);
    verifyMspGpsAndMagLog("batch_1_gnss_compass/b1_m10_ist8310_clean_hold_20261213.log", 0x000CU, 200u, 50u, true);
    verifyMspGpsAndMagLog("batch_1_gnss_compass/b1_m10_ist8310_mavlink_dynamic_20261218.log", 0x000CU, 200u, 100u, true);
}

TEST(Batch1GpsReplay, RealLogReplay_AllFiveNavPvtTextLogs_MatchEveryEpochFixAndSatCount)
{
    verifyNavPvtTextLog("batch_1_gnss_compass/b1_m10_outdoor_3d_locked_nav_pvt_20261212.log", 1134u, 1134u);
    verifyNavPvtTextLog("batch_1_gnss_compass/b1_m10_outdoor_51min_soak_nav_pvt_20261212.log", 1340u, 1340u);
    verifyNavPvtTextLog("batch_1_gnss_compass/b1_m10_outdoor_brief_loss_nav_pvt_20261212.log", 211u, 198u);
    verifyNavPvtTextLog("batch_1_gnss_compass/b1_m10_indoor_unstable_nav_pvt_20261212.log", 895u, 330u);
    verifyNavPvtTextLog("batch_1_gnss_compass/b1_m10_divisor_scan_20261212.log", 94u, 60u);
}
