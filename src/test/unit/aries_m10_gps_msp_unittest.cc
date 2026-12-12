/*
 * M10 bench profile: request the real MSP_RAW_GPS response through the ARIES
 * UART0 protocol harness. GPS values are supplied as fixture state because
 * the physical NAV-PVT parser is independently exercised by Phase 7 tests.
 */

#include "aries_msp_cli_full_protocol_unittest.cc"

extern "C" {
#include "io/gps.h"

gpsSolutionData_t gpsSol;
uint16_t GPS_distanceToHome;
int16_t GPS_directionToHome;
uint8_t GPS_update;
uint8_t GPS_numCh;
GPS_svinfo_t GPS_svinfo[GPS_SV_MAXSATS_M8N];
PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);

void gpsSetFixState(bool valid)
{
    if (valid) {
        ENABLE_STATE(GPS_FIX);
    } else {
        DISABLE_STATE(GPS_FIX);
    }
}
}

TEST_F(AriesMspCliFullProtocolTest, M10Bench_RawGpsOnUart0_EncodesFixCoordinatesAndQuality)
{
    // Arrange: values matching a plausible M10 NAV-PVT solution. A stale or
    // incorrectly ordered MSP field would make Configurator display bad data.
    gpsSol = {};
    gpsSetFixState(true);
    gpsSol.numSat = 6;
    gpsSol.llh.lat = 100572502;
    gpsSol.llh.lon = 766208101;
    gpsSol.llh.altCm = 2469;
    gpsSol.groundSpeed = 52;
    gpsSol.groundCourse = 1234;
    gpsSol.dop.pdop = 289;
    gpsSol.dop.hdop = 300;
    gpsSol.dop.vdop = 500;
    gpsSol.numSatInView = 9;

    // Act: ask the real MSP dispatcher over the same UART0 path Configurator uses.
    std::vector<uint8_t> reply;
    pushRxAndPumpUart0(buildMspV1(MSP_RAW_GPS), reply);

    // Assert: complete MSPv1 frame, exact field order, and correct checksum.
    ASSERT_EQ(reply.size(), 29u);
    EXPECT_EQ(reply[0], '$');
    EXPECT_EQ(reply[1], 'M');
    EXPECT_EQ(reply[2], '>');
    EXPECT_EQ(reply[3], 23u);
    EXPECT_EQ(reply[4], MSP_RAW_GPS);
    const auto le16 = [&reply](size_t offset) {
        return static_cast<uint16_t>(reply[offset] | (reply[offset + 1] << 8));
    };
    const auto le32 = [&reply](size_t offset) {
        return static_cast<uint32_t>(reply[offset]) |
               (static_cast<uint32_t>(reply[offset + 1]) << 8) |
               (static_cast<uint32_t>(reply[offset + 2]) << 16) |
               (static_cast<uint32_t>(reply[offset + 3]) << 24);
    };
    EXPECT_EQ(reply[5], 1u);
    EXPECT_EQ(reply[6], 6u);
    EXPECT_EQ(le32(7), 100572502u);
    EXPECT_EQ(le32(11), 766208101u);
    EXPECT_EQ(le16(15), 24u);
    EXPECT_EQ(le16(17), 52u);
    EXPECT_EQ(le16(19), 1234u);
    EXPECT_EQ(le16(21), 289u);
    EXPECT_EQ(le16(23), 300u);
    EXPECT_EQ(le16(25), 500u);
    EXPECT_EQ(reply[27], 9u);
    uint8_t checksum = 0;
    for (size_t i = 3; i < reply.size(); ++i) {
        checksum ^= reply[i];
    }
    EXPECT_EQ(checksum, 0u);
}

TEST_F(AriesMspCliFullProtocolTest, M10Bench_RawGpsWithoutFix_ReportsNoUsableSolution)
{
    // Arrange: a checksum-valid receiver packet can have fixType=3 with
    // gnssFixOK clear. Configurator must not present this as a current fix.
    gpsSol = {};
    gpsSetFixState(false);
    gpsSol.numSat = 4;
    gpsSol.llh.lat = 100574383;
    gpsSol.llh.lon = 766210339;

    // Act and assert: retain the diagnostic coordinates/satellite count, but
    // explicitly transmit fix=0 so the display does not imply a valid position.
    std::vector<uint8_t> reply;
    pushRxAndPumpUart0(buildMspV1(MSP_RAW_GPS), reply);
    ASSERT_EQ(reply.size(), 29u);
    EXPECT_EQ(reply[5], 0u);
    EXPECT_EQ(reply[6], 4u);
}
