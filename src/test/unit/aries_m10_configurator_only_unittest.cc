/*
 * Replay Configurator traffic through the full MSP parser with CLI disabled.
 * Reuse the GPS and receiver fixtures that exercise the ARIES UART0 path.
 */

#include "aries_m10_gps_msp_unittest.cc"

TEST_F(AriesMspCliFullProtocolTest, ConfiguratorOnly_CliTriggersDoNotCaptureTheMspPort)
{
    // Configurator can send the binary CLI trigger during its feature probes.
    // A CLI-free image must keep the port available for MSP after those bytes.
    std::vector<uint8_t> reply;
    pushRxAndPumpUart0({ '#', '\r', '\n', 0x02 }, reply);
    EXPECT_TRUE(reply.empty());
    EXPECT_EQ(s_cliEntries, 0U);

    gpsSol = {};
    gpsSetFixState(true);
    gpsSol.numSat = 6;
    pushRxAndPumpUart0(buildMspV1(MSP_RAW_GPS), reply);
    ASSERT_EQ(reply.size(), 29U);
    EXPECT_EQ(reply[2], '>');
    EXPECT_EQ(reply[4], MSP_RAW_GPS);
    EXPECT_EQ(reply[5], 1U);
}
