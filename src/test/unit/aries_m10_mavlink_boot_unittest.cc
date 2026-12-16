/*
 * Exercise the real ARIES configuration and parameter groups with both
 * the M10 sensor selection and the USB MAVLink profile enabled.
 */

#include "aries_phase8_mavlink_boot_unittest.cc"

extern "C" {
#include "io/gps.h"
#include "pg/gps.h"
}

class AriesM10MavlinkBootTest : public Phase8MavlinkBootTest {
protected:
    void expectBenchPorts()
    {
        EXPECT_TRUE(featureIsEnabled(FEATURE_TELEMETRY));
        EXPECT_TRUE(featureIsEnabled(FEATURE_RX_SERIAL));
        EXPECT_TRUE(featureIsEnabled(FEATURE_GPS));

        EXPECT_EQ(SERIAL_PORT_UART0, telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK));
        EXPECT_EQ(BAUD_115200, telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART0));
        EXPECT_EQ(SERIAL_PORT_USART1, rxConfig()->rx_uart);
        EXPECT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
        EXPECT_FALSE(rxConfig()->serialrx_inverted);
        EXPECT_FALSE(rxConfig()->halfDuplex);
        EXPECT_EQ(SERIAL_PORT_USART2, gpsConfig()->gps_uart);
        EXPECT_EQ(BAUD_230400, gpsConfig()->gps_baud);
        EXPECT_EQ(GPS_UBLOX, gpsConfig()->provider);
        EXPECT_EQ(GPS_AUTOCONFIG_OFF, gpsConfig()->autoConfig);
        EXPECT_EQ(GPS_AUTOBAUD_OFF, gpsConfig()->autoBaud);

        for (unsigned slot = 0; slot < MAX_MSP_PORT_COUNT; slot++) {
            EXPECT_EQ(SERIAL_PORT_NONE, mspConfig()->msp_uart[slot]);
        }
        const portSharing_e sharing = determinePortSharing(SERIAL_PORT_UART0, FUNCTION_TELEMETRY_MAVLINK);
        EXPECT_EQ(PORTSHARING_NOT_SHARED, sharing);
        EXPECT_TRUE(telemetryDetermineEnabledState(sharing));
        EXPECT_TRUE(isSerialConfigValid());
    }
};

TEST_F(AriesM10MavlinkBootTest, BlankEeprom_EnablesM10AndEr8WithDisarmedUsbMavlink)
{
    // A new image must acquire all three links on first boot without a GCS
    // parameter write. A disabled feature can leave a compiled driver idle.
    pgResetAll();
    DISABLE_ARMING_FLAG(ARMED);

    runInitEepromSequence();

    expectBenchPorts();
}

TEST_F(AriesM10MavlinkBootTest, RetainedDisabledGps_RecoverM10WithoutResettingUserSettings)
{
    // Simulate a warm load with incompatible settings in a retained GPS PG.
    // Those settings could leave GPS disabled or send UBX setup commands.
    pgResetAll();
    featureDisableImmediate(FEATURE_GPS);
    featureDisableImmediate(FEATURE_RX_SERIAL);
    featureEnableImmediate(FEATURE_RX_MSP);
    rxConfigMutable()->serialrx_inverted = true;
    rxConfigMutable()->halfDuplex = true;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_NONE;
    gpsConfigMutable()->gps_baud = BAUD_57600;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
    gpsConfigMutable()->autoBaud = GPS_AUTOBAUD_ON;
    pidProfilesMutable(0)->pid[PID_ROLL].P = 67;
    rxConfigMutable()->mincheck = 1042;
    writeConfigToEEPROM();
    ASSERT_FALSE(s_failureCalled);
    ASSERT_TRUE(isEEPROMStructureValid());

    pgResetAll();
    runInitEepromSequence();

    expectBenchPorts();
    EXPECT_EQ(67, pidProfiles(0)->pid[PID_ROLL].P);
    EXPECT_EQ(1042, rxConfig()->mincheck);
}

TEST_F(AriesM10MavlinkBootTest, RetainedPortConflict_LeavesEachBenchProtocolOnItsOwnUart)
{
    // A stale configuration can put MAVLink on the M10 port or GPS on USB.
    // Recovery must leave UART1 available to the ER8 throughout the boot.
    pgResetAll();
    mspConfigMutable()->msp_uart[0] = SERIAL_PORT_UART0;
    mspConfigMutable()->msp_uart[1] = SERIAL_PORT_USART1;
    telemetryConfigMutable()->providers[0].uart = SERIAL_PORT_USART2;
    telemetryConfigMutable()->providers[0].baud = BAUD_57600;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_UART0;
    writeConfigToEEPROM();
    ASSERT_FALSE(s_failureCalled);
    ASSERT_TRUE(isEEPROMStructureValid());

    pgResetAll();
    runInitEepromSequence();

    expectBenchPorts();
}
