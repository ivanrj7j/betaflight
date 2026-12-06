/*
 * Optimization Phase 7. Characterize Betaflight's existing PPM frame contract
 * using the real decoder and synthetic timer captures. Fixture times and the
 * mock IO tag do not represent a measured REC BT-101 waveform or board pin.
 */

#include <array>
#include <cstdint>
#include <initializer_list>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/utils.h"
#include "drivers/io.h"
#include "drivers/timer.h"
#include "drivers/rx/rx_pwm.h"
#include "pg/rx_pwm.h"
}

namespace {

timerHardware_t captureTimer{};
timerEdgeHandlerRec_t *edgeCallback;
timerOvrHandlerRec_t *overflowCallback;

constexpr uint16_t syncGapUs = 3500;
constexpr std::array<uint16_t, 8> channels{1000, 2000, 1530, 1470, 1100, 1900, 1200, 1800};

class AriesPhase7PpmTest : public testing::Test {
protected:
    uint32_t captureTime = 0;

    void SetUp() override
    {
        edgeCallback = nullptr;
        overflowCallback = nullptr;
        ppmConfig_t config{};
        config.ioTag = 1; // Fixture-only identifier.
        ppmRxInit(&config);
        ASSERT_NE(edgeCallback, nullptr);
        ASSERT_NE(overflowCallback, nullptr);
        resetPPMDataReceivedState();
        edgeAfter(syncGapUs);
    }

    void edgeAfter(uint16_t intervalUs)
    {
        const uint32_t nextTime = captureTime + intervalUs;
        if ((nextTime >> 16) != (captureTime >> 16)) {
            overflowCallback->fn(overflowCallback, UINT16_MAX);
        }
        captureTime = nextTime;
        edgeCallback->fn(edgeCallback, static_cast<uint16_t>(captureTime));
    }

    void frame(const std::array<uint16_t, 8> &widths)
    {
        for (uint16_t width : widths) {
            edgeAfter(width);
        }
        edgeAfter(syncGapUs);
    }

    void acquire()
    {
        // Upstream requires 25 stable same-size frames before locking the count.
        // The extra frames include initial synchronization and first publication.
        for (unsigned i = 0; i < 30; ++i) {
            frame(channels);
        }
        ASSERT_TRUE(isPPMDataBeingReceived());
        resetPPMDataReceivedState();
    }
};

TEST_F(AriesPhase7PpmTest, ValidFrame_PublishesAllEightChannelsTogetherAfterSync)
{
    acquire();
    ASSERT_FALSE(HasFatalFailure());
    const std::array<uint16_t, 8> changed{2000, 1000, 1470, 1530, 1900, 1100, 1800, 1200};

    // Assert that even the last channel pulse cannot publish a partial stick update.
    for (uint16_t width : changed) {
        edgeAfter(width);
        EXPECT_FALSE(isPPMDataBeingReceived());
        EXPECT_EQ(ppmRead(0), channels[0]);
    }
    edgeAfter(syncGapUs);

    ASSERT_TRUE(isPPMDataBeingReceived());
    for (size_t i = 0; i < changed.size(); ++i) {
        EXPECT_EQ(ppmRead(i), changed[i]) << "channel " << i;
    }
    resetPPMDataReceivedState();
    EXPECT_FALSE(isPPMDataBeingReceived());
}

TEST_F(AriesPhase7PpmTest, WidthAndSyncInsideBoundary_PublishCompleteFrame)
{
    acquire();
    ASSERT_FALSE(HasFatalFailure());
    auto limits = channels;
    limits.front() = 751;
    limits.back() = 2249;

    for (uint16_t width : limits) {
        edgeAfter(width);
    }
    EXPECT_FALSE(isPPMDataBeingReceived());
    edgeAfter(2701);

    ASSERT_TRUE(isPPMDataBeingReceived());
    EXPECT_EQ(ppmRead(0), limits.front());
    EXPECT_EQ(ppmRead(7), limits.back());
}

TEST_F(AriesPhase7PpmTest, InvalidChannelWidths_DoNotRefreshRxAndNextFrameRecovers)
{
    acquire();
    ASSERT_FALSE(HasFatalFailure());

    // Existing decoder treats 750/2250 as exclusive and 2700 as too short for sync.
    for (uint16_t invalidWidth : {749, 750, 2250, 2251, 2700}) {
        SCOPED_TRACE(invalidWidth);
        auto malformed = channels;
        malformed[3] = invalidWidth;
        frame(malformed);
        EXPECT_FALSE(isPPMDataBeingReceived());
        EXPECT_EQ(ppmRead(3), channels[3]);
    }

    frame(channels);
    EXPECT_TRUE(isPPMDataBeingReceived());
}

TEST_F(AriesPhase7PpmTest, WrongChannelCount_DoesNotRefreshRxOrReplaceLastGoodFrame)
{
    acquire();
    ASSERT_FALSE(HasFatalFailure());

    // Exercise both a truncated frame and a ninth pulse after locking to eight.
    edgeAfter(1300);
    edgeAfter(1600);
    edgeAfter(syncGapUs);
    EXPECT_FALSE(isPPMDataBeingReceived());
    EXPECT_EQ(ppmRead(0), channels[0]);

    for (uint16_t width : channels) {
        edgeAfter(width);
    }
    edgeAfter(1400);
    edgeAfter(syncGapUs);
    EXPECT_FALSE(isPPMDataBeingReceived());
    EXPECT_EQ(ppmRead(7), channels[7]);

    frame(channels);
    EXPECT_TRUE(isPPMDataBeingReceived());
}

TEST_F(AriesPhase7PpmTest, CaptureCounterWrap_PreservesChannelWidth)
{
    acquire();
    ASSERT_FALSE(HasFatalFailure());

    // Use a longer sync interval so the next first-channel edge crosses 0xffff.
    const auto gapToWrap = static_cast<uint16_t>(0xff00U - static_cast<uint16_t>(captureTime));
    // If the current timer value is too close to 0xff00, first advance past it.
    if (gapToWrap <= 2700) {
        edgeAfter(syncGapUs);
    }
    edgeAfter(static_cast<uint16_t>(0xff00U - static_cast<uint16_t>(captureTime)));
    ASSERT_EQ(static_cast<uint16_t>(captureTime), 0xff00U);

    frame(channels);

    ASSERT_TRUE(isPPMDataBeingReceived());
    EXPECT_EQ(ppmRead(0), channels[0]);
    EXPECT_EQ(ppmRead(7), channels[7]);
}

} // namespace

extern "C" {

const timerHardware_t *timerAllocate(ioTag_t, resourceOwner_e, uint8_t) { return &captureTimer; }
void timerConfigure(const timerHardware_t *, uint16_t, uint32_t) {}
void pwmICConfig(timerResource_t *, uint8_t, uint16_t, uint8_t) {}
IO_t IOGetByTag(ioTag_t) { return nullptr; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIOAF(IO_t, ioConfig_t, uint8_t) {}

void timerChannelEdgeHandlerInit(timerEdgeHandlerRec_t *handler, timerCCHandlerCallback *callback)
{
    handler->fn = callback;
}

void timerChannelOverflowHandlerInit(timerOvrHandlerRec_t *handler, timerOvrHandlerCallback *callback)
{
    handler->fn = callback;
}

void timerChannelConfigCallbacks(const timerHardware_t *, timerEdgeHandlerRec_t *edge, timerOvrHandlerRec_t *overflow)
{
    edgeCallback = edge;
    overflowCallback = overflow;
}

} // extern "C"
