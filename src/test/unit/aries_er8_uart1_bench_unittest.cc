/* Test-first contract for the ARIES ER8 UART1 capture firmware. */

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <tuple>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "platform/ARIES/bench/er8_uart1_capture.h"

namespace {

constexpr unsigned dataRegister = 0x00;
constexpr unsigned interruptEnableRegister = 0x04;
constexpr unsigned fifoControlRegister = 0x08;
constexpr unsigned lineControlRegister = 0x0c;
constexpr unsigned lineStatusRegister = 0x14;
constexpr uint8_t divisorLatch = 0x80;
constexpr uint8_t dataReady = 0x01;
constexpr uint8_t txEmpty = 0x60;

using RegisterWrite = std::tuple<unsigned, unsigned, uint8_t>;

struct MockUarts {
    std::array<uint8_t, 2> lineControl{};
    std::array<uint8_t, 2> divisor{};
    std::vector<RegisterWrite> writes;
    std::deque<std::pair<uint8_t, uint8_t>> receiver;
    std::vector<uint8_t> hostWire;
    bool hostReady = true;
    uint8_t idleReceiverErrors = 0;
    unsigned receiverReads = 0;
    unsigned receiverWrites = 0;

    uint8_t read(unsigned port, unsigned offset)
    {
        if (offset == lineControlRegister) {
            return lineControl.at(port);
        }
        if (offset == lineStatusRegister) {
            if (port == 0) {
                return hostReady ? txEmpty : 0;
            }
            if (receiver.empty()) {
                const uint8_t errors = idleReceiverErrors;
                idleReceiverErrors = 0;
                return errors;
            }
            const uint8_t errors = receiver.front().second;
            receiver.front().second = 0;
            return dataReady | errors;
        }
        if (offset == dataRegister && port == 1 && !receiver.empty()) {
            const uint8_t value = receiver.front().first;
            receiver.pop_front();
            ++receiverReads;
            return value;
        }
        return 0;
    }

    void write(unsigned port, unsigned offset, uint8_t value)
    {
        if (offset == lineControlRegister) {
            lineControl.at(port) = value;
        }
        if (offset == dataRegister && (lineControl.at(port) & divisorLatch)) {
            divisor.at(port) = value;
        } else if (offset == dataRegister) {
            if (port == 0) {
                EXPECT_TRUE(hostReady) << "TX must be nonblocking";
                hostWire.push_back(value);
            } else {
                ++receiverWrites;
            }
        }
        if (offset != dataRegister || (lineControl.at(port) & divisorLatch)) {
            writes.emplace_back(port, offset, value);
        }
    }
};

TEST(Er8Uart1Bench, Begin_ProgramsSeparateDivisorsAndLeavesUart1ReceiveOnly)
{
    MockUarts io;
    er8_bench::Capture capture;

    capture.begin(io);

    EXPECT_EQ(11, io.divisor[0]);  // 576000 requested at 100 MHz APB.
    EXPECT_EQ(15, io.divisor[1]);  // 420000 requested at 100 MHz APB.
    EXPECT_EQ(0x03, io.lineControl[0]);
    EXPECT_EQ(0x03, io.lineControl[1]);
    for (unsigned port = 0; port < 2; ++port) {
        EXPECT_NE(io.writes.end(), std::find(io.writes.begin(), io.writes.end(),
                  RegisterWrite(port, fifoControlRegister, 0)));
        EXPECT_NE(io.writes.end(), std::find(io.writes.begin(), io.writes.end(),
                  RegisterWrite(port, interruptEnableRegister, 0)));
    }
    EXPECT_EQ(0U, io.receiverWrites);
}

TEST(Er8Uart1Bench, Poll_BridgeBackpressureDoesNotPreventReceiverDrain)
{
    MockUarts io;
    er8_bench::Capture capture;
    capture.begin(io);
    io.hostReady = false;
    for (unsigned index = 0; index < 96; ++index) {
        io.receiver.emplace_back(static_cast<uint8_t>(index), 0);
    }

    for (unsigned index = 0; index < 96; ++index) {
        capture.poll(io, 1);
    }

    EXPECT_EQ(96U, io.receiverReads);
    EXPECT_EQ(96U, capture.counters().rxBytes);
    EXPECT_EQ(0U, capture.counters().droppedBytes);
    EXPECT_TRUE(io.hostWire.empty());
    EXPECT_EQ(0U, io.receiverWrites);
}

TEST(Er8Uart1Bench, Poll_BootRecordMatchesHostTransportFixture)
{
    MockUarts io;
    er8_bench::Capture capture;
    capture.begin(io);
    const std::vector<uint8_t> bootRecord = {
        0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
        0x01, 0x01, 0x01, 0x01, 0x03, 0x8c, 0x87, 0x00,
    };

    for (unsigned index = 0; index < bootRecord.size(); ++index) {
        capture.poll(io, 0);
    }

    ASSERT_GE(io.hostWire.size(), bootRecord.size());
    EXPECT_TRUE(std::equal(bootRecord.begin(), bootRecord.end(), io.hostWire.begin()));
    EXPECT_EQ(0U, io.receiverWrites);
}

TEST(Er8Uart1Bench, Poll_CountsLineErrorsOnTheFirstStatusReadAndWithoutData)
{
    MockUarts io;
    er8_bench::Capture capture;
    capture.begin(io);
    io.receiver.emplace_back(0xc8, 0x06);  // ORE + PE with a received byte.

    capture.poll(io, 1);
    io.idleReceiverErrors = 0x18;  // FE + BI without DR.
    capture.poll(io, 2);
    capture.poll(io, 3);

    EXPECT_EQ(1U, capture.counters().rxBytes);
    EXPECT_EQ(1U, capture.counters().overrunEvents);
    EXPECT_EQ(1U, capture.counters().parityErrors);
    EXPECT_EQ(1U, capture.counters().framingErrors);
    EXPECT_EQ(1U, capture.counters().breakEvents);
}

TEST(Er8Uart1Bench, Poll_RingSaturationCountsEveryDroppedByteAndRecovers)
{
    MockUarts io;
    er8_bench::Capture capture;
    capture.begin(io);
    io.hostReady = false;
    for (unsigned index = 0; index < er8_bench::rxCapacity + 37; ++index) {
        io.receiver.emplace_back(static_cast<uint8_t>(index), 0);
        capture.poll(io, 1);
    }
    const auto lost = capture.counters().droppedBytes;

    io.hostReady = true;
    for (unsigned index = 0; index < (er8_bench::rxCapacity + 1) * 4; ++index) {
        capture.poll(io, 25);
    }
    io.receiver.emplace_back(0xc8, 0);
    capture.poll(io, 26);

    EXPECT_EQ(er8_bench::rxCapacity + 38, capture.counters().rxBytes);
    EXPECT_GT(lost, 0U);
    EXPECT_EQ(lost, capture.counters().droppedBytes);
    EXPECT_FALSE(io.hostWire.empty());
    EXPECT_EQ(0U, io.receiverWrites);
}

}  // namespace
