/*
 * Optimization Phase 7. Exercise the production UBX byte parser with synthetic
 * frames using the u-blox M10 interface description (UBX-NAV-PVT).
 */

#include <array>
#include <cstdint>
#include <sstream>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "common/utils.h"
#include "fc/runtime_config.h"
#include "io/gps.h"

void serialWrite(serialPort_t *, uint8_t)
{
    ADD_FAILURE() << "A NAV-PVT input test unexpectedly attempted a serial write";
}
}

namespace {

using Payload = std::array<uint8_t, 92>;
using Bytes = std::vector<uint8_t>;

void putLe32(Payload &payload, size_t offset, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) {
        payload[offset + i] = static_cast<uint8_t>(value >> (8 * i));
    }
}

Payload navPvt(uint32_t tow)
{
    Payload payload{};
    putLe32(payload, 0, tow);
    payload[20] = 3; // 3D fix
    payload[21] = 1; // gnssFixOK
    payload[23] = 9;
    putLe32(payload, 24, static_cast<uint32_t>(-1221234567)); // Signed lon, degrees * 1e7
    putLe32(payload, 28, 471234567);                         // Lat, degrees * 1e7
    putLe32(payload, 32, 25900);                             // Ellipsoid height, mm
    putLe32(payload, 36, static_cast<uint32_t>(-12340));      // Mean sea level, mm
    putLe32(payload, 48, static_cast<uint32_t>(-350));        // North, mm/s
    putLe32(payload, 52, 900);                               // East, mm/s
    putLe32(payload, 56, static_cast<uint32_t>(-400));        // Down, mm/s
    putLe32(payload, 60, 3000);                              // Ground speed, mm/s
    putLe32(payload, 64, 27123000);                          // Course, degrees * 1e5
    return payload;
}

Bytes ubxFrame(uint8_t cls, uint8_t id, const Bytes &payload)
{
    Bytes frame{
        0xb5, 0x62, cls, id,
        static_cast<uint8_t>(payload.size()),
        static_cast<uint8_t>(payload.size() >> 8),
    };
    frame.insert(frame.end(), payload.begin(), payload.end());

    uint8_t ckA = 0;
    uint8_t ckB = 0;
    for (size_t i = 2; i < frame.size(); ++i) {
        ckA += frame[i];
        ckB += ckA;
    }
    frame.push_back(ckA);
    frame.push_back(ckB);
    return frame;
}

Bytes navFrame(const Payload &payload)
{
    return ubxFrame(0x01, 0x07, Bytes(payload.begin(), payload.end()));
}

unsigned feed(const Bytes &frame)
{
    unsigned published = 0;
    for (uint8_t byte : frame) {
        published += gpsNewFrame(byte);
    }
    return published;
}

Bytes capturedHex(const char *hex)
{
    std::istringstream input(hex);
    Bytes bytes;
    unsigned value;
    while (input >> std::hex >> value) {
        bytes.push_back(static_cast<uint8_t>(value));
    }
    return bytes;
}

class AriesPhase7NavPvtTest : public testing::Test {
protected:
    void SetUp() override
    {
        gpsConfigMutable()->provider = GPS_UBLOX;
        gpsSol = {};
        gpsSetFixState(false);
    }
};

TEST_F(AriesPhase7NavPvtTest, SplitFrame_OnlyPublishesAfterFinalChecksum)
{
    // Arrange a complete position and velocity solution split across reads.
    const Bytes frame = navFrame(navPvt(123400));
    ASSERT_EQ(frame.size(), 100u);
    gpsSol.llh.lat = 150;

    // Act and assert at each boundary. Incomplete input must keep the last solution coherent.
    EXPECT_EQ(feed(Bytes(frame.begin(), frame.begin() + 37)), 0u);
    EXPECT_EQ(feed(Bytes(frame.begin() + 37, frame.end() - 1)), 0u);
    EXPECT_EQ(gpsSol.llh.lat, 150);
    EXPECT_FALSE(STATE(GPS_FIX));

    ASSERT_TRUE(gpsNewFrame(frame.back()));
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.time, 123400u);
    EXPECT_EQ(gpsSol.llh.lon, -1221234567);
    EXPECT_EQ(gpsSol.llh.lat, 471234567);
    EXPECT_EQ(gpsSol.llh.altCm, -1234);
    EXPECT_EQ(gpsSol.velned.velN, -35);
    EXPECT_EQ(gpsSol.velned.velE, 90);
    EXPECT_EQ(gpsSol.velned.velD, -40);
    EXPECT_EQ(gpsSol.groundSpeed, 300u);
    EXPECT_EQ(gpsSol.groundCourse, 2712u);
    EXPECT_EQ(gpsSol.numSat, 9u);
}

TEST_F(AriesPhase7NavPvtTest, CorruptChecksum_EachByteIsCheckedAndNextFrameRecovers)
{
    ASSERT_EQ(feed(navFrame(navPvt(123400))), 1u);

    for (size_t checksumByte : {2u, 1u}) {
        SCOPED_TRACE(checksumByte);
        Bytes corrupt = navFrame(navPvt(123500));
        corrupt[corrupt.size() - checksumByte] ^= 0x80;

        EXPECT_EQ(feed(corrupt), 0u);
        EXPECT_EQ(gpsSol.time, 123400u);
        EXPECT_TRUE(STATE(GPS_FIX));
    }

    EXPECT_EQ(feed(navFrame(navPvt(123600))), 1u);
    EXPECT_EQ(gpsSol.time, 123600u);
}

TEST_F(AriesPhase7NavPvtTest, WrongPayloadLength_DoesNotPublishStaleFields)
{
    // Arrange a previous fix. A malformed but checksummed frame can reuse old buffer contents.
    const Payload newer = navPvt(123500);
    const Bytes encodedPayload(newer.begin(), newer.end());
    uint32_t priorTow = 123400u;
    for (size_t invalidLength : {24u, 91u, 93u}) {
        SCOPED_TRACE(invalidLength);
        ASSERT_EQ(feed(navFrame(navPvt(priorTow))), 1u);
        Bytes malformed = encodedPayload;
        malformed.resize(invalidLength);

        EXPECT_EQ(feed(ubxFrame(0x01, 0x07, malformed)), 0u);
        EXPECT_EQ(gpsSol.time, priorTow);
        priorTow += 10u;
    }

    EXPECT_EQ(feed(navFrame(newer)), 1u);
    EXPECT_EQ(gpsSol.time, 123500u);
}

TEST_F(AriesPhase7NavPvtTest, NoiseAndUnrelatedMessage_DoNotPublishPosition)
{
    const Payload payload = navPvt(123400);
    gpsSol.time = 42;

    EXPECT_EQ(feed({0x24, 'G', 'N', 0x0a, 0xb5, 0x00}), 0u);
    EXPECT_EQ(feed(ubxFrame(0x7f, 0x07, Bytes(payload.begin(), payload.end()))), 0u);
    EXPECT_EQ(gpsSol.time, 42u);
    EXPECT_EQ(feed(navFrame(payload)), 1u);
}

TEST_F(AriesPhase7NavPvtTest, ValidPacketWithInvalidFix_ClearsPreviouslyUsableFix)
{
    for (const auto &fix : {std::array<uint8_t, 2>{3, 0}, std::array<uint8_t, 2>{2, 1}}) {
        ASSERT_EQ(feed(navFrame(navPvt(123400))), 1u);
        ASSERT_TRUE(STATE(GPS_FIX));
        Payload invalidFix = navPvt(123500);
        invalidFix[20] = fix[0];
        invalidFix[21] = fix[1];

        feed(navFrame(invalidFix));

        EXPECT_FALSE(STATE(GPS_FIX)) << "fixType=" << unsigned(fix[0]) << ", flags=" << unsigned(fix[1]);
    }
}

TEST_F(AriesPhase7NavPvtTest, ConsecutiveEpochs_Keep100MsIntervalAcrossWeekRollover)
{
    constexpr uint32_t weekMs = 604800000;
    const uint32_t epochs[] = {weekMs - 200, weekMs - 100, 0, 100};
    ASSERT_EQ(feed(navFrame(navPvt(epochs[0]))), 1u);

    for (size_t i = 1; i < sizeof(epochs) / sizeof(epochs[0]); ++i) {
        SCOPED_TRACE(epochs[i]);
        ASSERT_EQ(feed(navFrame(navPvt(epochs[i]))), 1u);
        EXPECT_EQ(gpsSol.time, epochs[i]);
        EXPECT_EQ(gpsSol.navIntervalMs, 100u);
    }
}

TEST_F(AriesPhase7NavPvtTest, RepeatedMeasurementEpochDoesNotRepublishPositionOrVelocity)
{
    // Arrange a good fix and a checksum-valid repeat with different payload fields.
    constexpr uint32_t epoch = 785400;
    ASSERT_EQ(feed(navFrame(navPvt(epoch))), 1u);
    const int32_t latitude = gpsSol.llh.lat;
    const int16_t eastVelocity = gpsSol.velned.velE;
    Payload repeat = navPvt(epoch);
    putLe32(repeat, 28, latitude + 1000);
    putLe32(repeat, 52, 4000);

    // Act and assert: even a live serial link must not feed a frozen GNSS epoch to the estimator.
    for (unsigned i = 0; i < 3; ++i) {
        SCOPED_TRACE(i);
        EXPECT_EQ(feed(navFrame(repeat)), 0u);
        EXPECT_EQ(gpsSol.llh.lat, latitude);
        EXPECT_EQ(gpsSol.velned.velE, eastVelocity);
    }

    // A fresh measurement must recover publishing at the actual interval.
    putLe32(repeat, 0, epoch + 100);
    ASSERT_EQ(feed(navFrame(repeat)), 1u);
    EXPECT_EQ(gpsSol.llh.lat, latitude + 1000);
    EXPECT_EQ(gpsSol.velned.velE, 400);
    EXPECT_EQ(gpsSol.navIntervalMs, 100u);
}

TEST_F(AriesPhase7NavPvtTest, PhysicalM10Packets_DropAndRecoverFixWithoutConfusingChecksumWithValidity)
{
    // Arrange: full, unmodified 100-byte UBX NAV-PVT packets from the outdoor
    // 20:54:38 and indoor 20:31:48 COM9 captures. All three pass UBX checksum;
    // the middle packet says fixType=3 but clears gnssFixOK.
    const Bytes outdoorFix = capturedHex(
        "B5 62 01 07 5C 00 20 F2 34 22 EA 07 0C 0C 0F 18 25 37 1F 00 00 00 10 FC E4 0B 03 01 AA 06 "
        "65 68 AB 2D 56 9D FE 05 B5 F0 FE FF 78 60 00 00 FD 0B 00 00 AC 1D 00 00 42 FE FF FF F8 FE FF FF "
        "74 00 00 00 07 02 00 00 CC 03 22 02 69 02 00 00 BD 3E 2F 00 21 01 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 86 A0");
    const Bytes indoorInvalid = capturedHex(
        "B5 62 01 07 5C 00 00 09 20 22 EA 07 0C 0C 0F 01 2E 37 9B 00 00 00 98 CA B0 2F 03 00 EA 04 "
        "23 71 AB 2D AF A4 FE 05 E3 C5 FD FF A5 35 FF FF 12 6A 00 00 D3 44 01 00 A3 01 00 00 53 00 00 00 "
        "CC 0B 00 00 AB 01 00 00 1C 56 00 02 18 17 00 00 00 F9 41 00 0F 27 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 7A F6");
    const Bytes outdoorRecovery = capturedHex(
        "B5 62 01 07 5C 00 28 F9 34 22 EA 07 0C 0C 0F 18 27 37 1F 00 00 00 42 3A F9 FF 03 01 AA 06 "
        "FB 67 AB 2D 9E 9D FE 05 67 E7 FE FF 29 57 00 00 6E 0B 00 00 81 1A 00 00 00 00 00 00 0E FF FF FF "
        "49 FD FF FF F2 00 00 00 CC 03 22 02 9E 05 00 00 04 4D 2F 00 21 01 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 A1 DB");
    ASSERT_EQ(outdoorFix.size(), 100u);
    ASSERT_EQ(indoorInvalid.size(), 100u);
    ASSERT_EQ(outdoorRecovery.size(), 100u);

    // Act and assert: a decoded 3D fix is usable only with gnssFixOK set.
    EXPECT_EQ(feed(outdoorFix), 1u);
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 6u);
    EXPECT_EQ(gpsSol.llh.lat, 100572502);
    EXPECT_EQ(gpsSol.llh.lon, 766208101);
    EXPECT_EQ(gpsSol.llh.altCm, 2469);
    EXPECT_EQ(gpsSol.dop.pdop, 289u);

    EXPECT_EQ(feed(indoorInvalid), 1u);
    EXPECT_FALSE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 4u);
    EXPECT_EQ(gpsSol.llh.lat, 100574383);
    EXPECT_EQ(gpsSol.llh.lon, 766210339);

    EXPECT_EQ(feed(outdoorRecovery), 1u);
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 6u);
    EXPECT_EQ(gpsSol.llh.lat, 100572574);
    EXPECT_EQ(gpsSol.llh.lon, 766207995);
}

TEST_F(AriesPhase7NavPvtTest, PhysicalM10Valid2D_ReportsCoordinatesWithoutClaiming3DFix)
{
    // Arrange: the complete indoor 20:31:46 frame. UBX checksum A3 07 is
    // valid and gnssFixOK=1, but fixType=2 with only three satellites used.
    const Bytes indoor2D = capturedHex(
        "B5 62 01 07 5C 00 30 01 20 22 EA 07 0C 0C 0F 01 2C 37 92 00 00 00 D6 CA B0 2F 02 01 EA 03 "
        "44 70 AB 2D C0 A4 FE 05 E5 E1 FD FF A7 51 FF FF 83 5E 00 00 CC 28 01 00 CF 04 00 00 D8 00 00 00 "
        "73 05 00 00 E2 04 00 00 1C 56 00 02 7F 20 00 00 59 9E 41 00 56 03 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 A3 07");
    ASSERT_EQ(indoor2D.size(), 100u);

    // Act and assert: the position remains useful for diagnosis, while the
    // Betaflight usable-fix flag correctly requires a valid 3D solution.
    EXPECT_EQ(feed(indoor2D), 1u);
    EXPECT_FALSE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 3u);
    EXPECT_EQ(gpsSol.llh.lat, 100574400);
    EXPECT_EQ(gpsSol.llh.lon, 766210116);
}

} // namespace
