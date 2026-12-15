/* M10 bench probe: readable GPS evidence must not split MSP replies. */

#include <string>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "drivers/io.h"
#include "drivers/serial_uart.h"
#include "fc/runtime_config.h"
#include "io/gps.h"
#include "platform/ARIES/include/platform/aries_probe.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "aries_host_mmio.h"

uint32_t _sstack[4];
uint32_t _estack[1];
gpsData_t gpsData;
gpsSolutionData_t gpsSol;
uint8_t stateFlags;
}

namespace {

std::string queuedText(const serialPort_t &port)
{
    std::string result;
    for (unsigned index = port.txBufferTail; index != port.txBufferHead;
         index = (index + 1U) % port.txBufferSize) {
        result += static_cast<char>(port.txBuffer[index]);
    }
    return result;
}

serialPort_t *openMonitorPort()
{
    serialPinConfig_t pins{};
    pins.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pins.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pins);
    return uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200, MODE_RXTX, SERIAL_NOT_INVERTED);
}

class AriesM10GpsProbeTest : public testing::Test {
protected:
    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        _sstack[0] = 0;
        gpsData = {};
        gpsSol = {};
        stateFlags = 0;
        thejas32_host_mcycle_set(0);
    }
};

TEST_F(AriesM10GpsProbeTest, TwoSecondReport_ShowsDecodedFixAndDefersUntilMspRingIsEmpty)
{
    // Arrange a known outdoor position. Simulate an unfinished MSP response
    // even though the 16550 hardware itself reports transmit idle.
    serialPort_t *port = openMonitorPort();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    ariesProbeRecordGpsRxBytes(100);
    ariesProbeRecordGpsNavFrame();
    ariesProbeRecordUart1RxByte();
    ariesProbeRecordUart1RxByte();
    ariesProbeRecordCrsfRcFrame();
    ariesProbeRecordRxConsumed();
    gpsData.lastNavMessage = 1000;
    gpsSol.numSat = 6;
    gpsSol.llh.lat = 100572502;
    gpsSol.llh.lon = 766208101;
    ENABLE_STATE(GPS_FIX);
    THEJAS32_UART(0).UART_LSR = 0x00;
    port->vTable->serialWrite(port, 0x24);
    port->vTable->serialWrite(port, 0x4d);
    THEJAS32_UART(0).UART_LSR = 0x60;
    thejas32_host_mcycle_set(200000000ULL);

    // Act/assert: a pending MSP suffix is left intact and no text is queued.
    ariesProbeTickMain(2000000U);
    EXPECT_EQ(queuedText(*port), "$M");
    EXPECT_EQ(ariesProbeGetState()->lastHbMs, 0U);

    while (!port->vTable->isSerialTransmitBufferEmpty(port)) {
        uartPollTx();
    }
    thejas32_host_mcycle_set(200100000ULL);
    ariesProbeTickMain(2001000U);
    const std::string report = queuedText(*port);
    EXPECT_NE(report.find("[HBHEX 2001,"), std::string::npos);
    EXPECT_NE(report.find("[M10 rx=100 nav=1 fix=1 sats=6 lat=10.0572502 lon=76.6208101 age_ms=1001]"),
              std::string::npos);
    EXPECT_NE(report.find("[RX1 rx=2 crsf=1 task=1]"), std::string::npos);
    EXPECT_EQ(ariesProbeGetState()->lastHbMs, 2001U);
}

TEST_F(AriesM10GpsProbeTest, NoValidNav_ReportsZeroCountsAndNoFix)
{
    // Arrange a connected UART0 with no GNSS traffic, as seen in the first
    // swapped-wire runs. This must look distinct from an invalid GNSS fix.
    serialPort_t *port = openMonitorPort();
    ASSERT_NE(port, nullptr);
    ariesProbeInit();
    THEJAS32_UART(0).UART_LSR = 0x60;
    thejas32_host_mcycle_set(200000000ULL);

    // Act/assert: the raw receive and decoded NAV counts expose where data
    // stops before Configurator is involved.
    ariesProbeTickMain(2000000U);
    const std::string emptyReport = queuedText(*port);
    EXPECT_NE(emptyReport.find("[M10 rx=0 nav=0 fix=0 sats=0 lat=0.0000000 lon=0.0000000 age_ms=0]"),
              std::string::npos);
    EXPECT_NE(emptyReport.find("[RX1 rx=0 crsf=0 task=0]"), std::string::npos);
}

} // namespace
