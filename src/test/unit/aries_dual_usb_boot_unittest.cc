#include "aries_phase8_mavlink_boot_unittest.cc"

extern "C" {
#include "io/gps.h"
#include "pg/gps.h"

void serialWrite(serialPort_t *, uint8_t) {}
void serialWriteBufNoFlush(serialPort_t *, const uint8_t *, int) {}
void serialBeginWrite(serialPort_t *) {}
void serialEndWrite(serialPort_t *) {}
uint32_t serialTxBytesFree(const serialPort_t *) { return 1023; }
}

class DualUsbBootTest : public Phase8MavlinkBootTest {
protected:
    void expectPorts()
    {
        EXPECT_FALSE(s_failureCalled);
        EXPECT_TRUE(isSerialConfigValid());
        EXPECT_TRUE(featureIsEnabled(FEATURE_GPS));
        EXPECT_TRUE(featureIsEnabled(FEATURE_TELEMETRY));
        EXPECT_EQ(SERIAL_PORT_UART0, mspConfig()->msp_uart[0]);
        EXPECT_EQ(BAUD_115200, mspConfig()->msp_baud[0]);
        EXPECT_EQ(SERIAL_PORT_UART0, telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK));
        EXPECT_EQ(BAUD_115200, telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART0));
        EXPECT_TRUE(telemetryDetermineEnabledState(determinePortSharing(SERIAL_PORT_UART0, FUNCTION_TELEMETRY_MAVLINK)));
        EXPECT_FALSE(isSerialPortShared(SERIAL_PORT_UART0, FUNCTION_MSP, FUNCTION_TELEMETRY_MAVLINK));
        EXPECT_EQ(SERIAL_PORT_USART1, rxConfig()->rx_uart);
        EXPECT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
        EXPECT_EQ(SERIAL_PORT_USART2, gpsConfig()->gps_uart);
        EXPECT_EQ(BAUD_230400, gpsConfig()->gps_baud);
        EXPECT_EQ(GPS_AUTOCONFIG_OFF, gpsConfig()->autoConfig);
        EXPECT_EQ(GPS_AUTOBAUD_OFF, gpsConfig()->autoBaud);
    }

    serialPort_t *openUsb(serialPortFunction_e function)
    {
        return openSerialPort(SERIAL_PORT_UART0, function, nullptr, nullptr, 115200, MODE_RXTX, SERIAL_NOT_INVERTED);
    }
};

TEST_F(DualUsbBootTest, BlankEeprom_BothProtocolsUseOnePhysicalUartAndIndependentHandles)
{
    runInitEepromSequence();
    expectPorts();
    serialInit(false);
    s_usbOpens = 0;

    auto *msp = openUsb(FUNCTION_MSP);
    auto *mavlink = openUsb(FUNCTION_TELEMETRY_MAVLINK);
    ASSERT_NE(msp, nullptr);
    ASSERT_NE(mavlink, nullptr);
    EXPECT_NE(msp, mavlink);
    EXPECT_EQ(s_usbOpens, 1U);
    EXPECT_EQ(openUsb(FUNCTION_MSP), nullptr);

    closeSerialPort(msp);
    EXPECT_EQ(openUsb(FUNCTION_MSP), msp);
    EXPECT_EQ(s_usbOpens, 1U);
    closeSerialPort(msp);
    closeSerialPort(mavlink);
    EXPECT_EQ(openUsb(FUNCTION_TELEMETRY_MAVLINK), mavlink);
    EXPECT_EQ(s_usbOpens, 2U);
    closeSerialPort(mavlink);
}

TEST_F(DualUsbBootTest, LegacyExclusivePorts_WarmBootRecoversBothAndKeepsTheTune)
{
    for (const bool mspWasEnabled : {false, true}) {
        SCOPED_TRACE(mspWasEnabled);
        pgResetAll();
        mspConfigMutable()->msp_uart[0] = mspWasEnabled ? SERIAL_PORT_UART0 : SERIAL_PORT_NONE;
        mspConfigMutable()->msp_uart[1] = SERIAL_PORT_USART2;
        mspConfigMutable()->msp_baud[0] = BAUD_57600;
        telemetryConfigMutable()->providers[0].protocol = TELEMETRY_PROTOCOL_MAVLINK;
        telemetryConfigMutable()->providers[0].uart = SERIAL_PORT_USART1;
        gpsConfigMutable()->gps_uart = SERIAL_PORT_UART0;
        gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
        pidProfilesMutable(0)->pid[PID_ROLL].P = 67;
        rxConfigMutable()->mincheck = 1042;
        writeConfigToEEPROM();
        ASSERT_TRUE(isEEPROMStructureValid());

        pgResetAll();
        runInitEepromSequence();

        expectPorts();
        EXPECT_EQ(SERIAL_PORT_NONE, mspConfig()->msp_uart[1]);
        EXPECT_EQ(67, pidProfiles(0)->pid[PID_ROLL].P);
        EXPECT_EQ(1042, rxConfig()->mincheck);
    }
}
