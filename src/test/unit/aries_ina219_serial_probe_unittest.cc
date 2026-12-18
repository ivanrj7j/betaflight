#include <string>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"
#include "drivers/io.h"
#include "drivers/serial_uart.h"
#include "platform/aries_probe.h"
#include "platform/bsp_thejas32.h"
#include "platform/ina219_aries.h"
#include "aries_host_mmio.h"

uint32_t _stext[4] = {0x13U};
uint32_t _sstack[4];
uint32_t _estack[1];
}

namespace {

ariesIna219Sample_t observed;
unsigned configRequests;

class AriesIna219SerialProbeTest : public ::testing::Test {
protected:
    serialPort_t *port;

    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        observed = {};
        configRequests = 0;
        serialPinConfig_t pins{};
        pins.ioTagTx[0] = DEFIO_TAG_E__PA30;
        pins.ioTagRx[0] = DEFIO_TAG_E__PA31;
        uartPinConfigure(&pins);
        port = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200, MODE_RXTX, SERIAL_NOT_INVERTED);
        ASSERT_NE(port, nullptr);
        ariesProbeInit();
        THEJAS32_UART(0).UART_LSR = 0x60;
    }

    void tick(unsigned ms)
    {
        thejas32_host_mcycle_set(100000ULL * ms);
        ariesProbeTickMain(1000U * ms);
    }

    std::string queued() const
    {
        std::string bytes;
        for (unsigned i = port->txBufferTail; i != port->txBufferHead; i = (i + 1) % port->txBufferSize) {
            bytes += static_cast<char>(port->txBuffer[i]);
        }
        return bytes;
    }
};

} // namespace

extern "C" ariesIna219Sample_t ariesIna219GetSample(timeUs_t) { return observed; }
extern "C" void ariesIna219RequestConfig(void) { ++configRequests; }

TEST_F(AriesIna219SerialProbeTest, CopiesV3FieldsIntoOneQueuedRecordWithoutCli)
{
    observed.sampledAt = 990000;
    observed.reads = 20;
    observed.raw = 0x7e92;
    observed.millivolts = 16200;
    observed.status = ARIES_INA219_READY;
    observed.configWord = 0x319f;
    observed.configValid = true;

    tick(999);
    EXPECT_TRUE(queued().empty());
    tick(1000);

    const auto line = queued();
    EXPECT_NE(line.find("[INA219 config[0x00]=0x319F bus[0x02]=0x7E 0x92 | 16.20 V | 4S (estimated)"), std::string::npos);
    EXPECT_NE(line.find("status=OK reads_ok=20 age_ms=10]\r\n"), std::string::npos);
    EXPECT_EQ(configRequests, 1U);
    EXPECT_EQ(thejas32_host_early_uart_len, 0U);
}

TEST_F(AriesIna219SerialProbeTest, DefersWholeRecordWhenUartOrSoftwareQueueIsBusy)
{
    THEJAS32_UART(0).UART_LSR = 0x20;
    tick(1000);
    EXPECT_TRUE(queued().empty());
    THEJAS32_UART(0).UART_LSR = 0x60;
    port->txBuffer[0] = '$';
    port->txBufferHead = 1;
    tick(1001);
    EXPECT_EQ(queued(), "$");

    port->txBufferTail = port->txBufferHead;
    const unsigned ringSize = port->txBufferSize;
    port->txBufferSize = 40;
    tick(1002);
    EXPECT_TRUE(queued().empty());
    port->txBufferSize = ringSize;
    tick(1003);
    EXPECT_NE(queued().find("status=WAITING"), std::string::npos);
    EXPECT_EQ(configRequests, 1U);
    EXPECT_EQ(thejas32_host_early_uart_len, 0U);
}

TEST_F(AriesIna219SerialProbeTest, DistinguishesZeroVoltsPendingAndUnavailable)
{
    observed.configValid = true;
    observed.configWord = 0x399f;
    observed.raw = 0x0002;
    observed.status = ARIES_INA219_READY;
    tick(1000);
    EXPECT_NE(queued().find("0x00 0x02 | 0.00 V | cell count unknown"), std::string::npos);

    port->txBufferTail = port->txBufferHead;
    observed.raw = 0x7e90;
    observed.status = ARIES_INA219_NOT_READY;
    tick(2000);
    EXPECT_NE(queued().find("0x7E 0x90 | conversion pending"), std::string::npos);

    port->txBufferTail = port->txBufferHead;
    observed.status = ARIES_INA219_STALE;
    tick(3000);
    EXPECT_NE(queued().find("voltage=unavailable"), std::string::npos);
    EXPECT_NE(queued().find("status=STALE"), std::string::npos);
    EXPECT_EQ(queued().find("0.00 V"), std::string::npos);
}
