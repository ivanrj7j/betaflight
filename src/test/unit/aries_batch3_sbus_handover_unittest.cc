/*
 * Batch 3 TDD Step 1 — SBUS session-reset & handover contract tests (HD3-03).
 *
 * Exercises REAL src/main/rx/sbus.c + src/main/rx/sbus_channels.c to verify:
 *   - Healthy 25-byte SBUS frame decode (characterization GREEN)
 *   - HD3-03 (DEFECT — EXPECTED RED on unmodified code): sbusInit() never resets static
 *     sbusFrameData (position, done, frame bytes), so a partial prefix or queued complete
 *     frame survives close/reopen handover and falsely completes after re-initialization.
 */

#include <cstdint>
#include <cstring>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "io/serial.h"
#include "pg/rx.h"
#include "rx/rx.h"
#include "rx/sbus.h"
#include "rx/sbus_channels.h"

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
rssiSource_e rssiSource = RSSI_SOURCE_NONE;
serialPort_t *telemetrySharedPort = nullptr;

static timeUs_t s_nowUs = 1000U;
static serialPort_t s_fakePort;
static serialReceiveCallbackPtr s_lastCb = nullptr;
static void *s_lastCbData = nullptr;
static uint32_t s_lastBaud = 0U;
static portOptions_e s_lastOptions = SERIAL_NOT_INVERTED;

timeUs_t microsISR(void) { return s_nowUs; }
timeUs_t micros(void) { return s_nowUs; }
bool telemetryCheckRxPortShared(serialPortIdentifier_e, uint8_t) { return false; }

serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr rxCb,
                             void *rxCbData, uint32_t baudRate, portMode_e, portOptions_e options)
{
    s_lastCb = rxCb;
    s_lastCbData = rxCbData;
    s_lastBaud = baudRate;
    s_lastOptions = options;
    return &s_fakePort;
}
}

namespace {

static void makeSbusFrame(uint8_t out[25], uint16_t chVal, uint8_t flags)
{
    memset(out, 0, 25);
    out[0] = 0x0F;
    uint32_t bitBuf = 0;
    int bits = 0;
    int idx = 1;
    for (int ch = 0; ch < 16; ++ch) {
        bitBuf |= (static_cast<uint32_t>(chVal & 0x07FFU) << bits);
        bits += 11;
        while (bits >= 8 && idx < 23) {
            out[idx++] = static_cast<uint8_t>(bitBuf & 0xFFU);
            bitBuf >>= 8;
            bits -= 8;
        }
    }
    out[23] = flags;
    out[24] = 0x00;
}

class Batch3SbusHandoverTest : public ::testing::Test {
protected:
    rxConfig_t cfg = {};
    rxRuntimeState_t rt = {};

    void SetUp() override
    {
        s_nowUs = 10000U;
        s_lastCb = nullptr;
        s_lastCbData = nullptr;
        s_lastBaud = 0U;
        s_lastOptions = SERIAL_NOT_INVERTED;
        memset(&cfg, 0, sizeof(cfg));
        memset(&rt, 0, sizeof(rt));
        cfg.rx_uart = SERIAL_PORT_USART1;
        cfg.serialrx_provider = SERIALRX_SBUS;
        cfg.serialrx_inverted = 0; // default SBUS inverted
    }
};

} // namespace

TEST_F(Batch3SbusHandoverTest, HealthyFrameDecodesAndRequests100k8E2Inverted)
{
    ASSERT_TRUE(sbusInit(&cfg, &rt));
    EXPECT_EQ(s_lastBaud, 100000U);
    EXPECT_NE(s_lastOptions & SERIAL_INVERTED, 0);
    EXPECT_NE(s_lastOptions & SERIAL_STOPBITS_2, 0);
    EXPECT_NE(s_lastOptions & SERIAL_PARITY_EVEN, 0);

    uint8_t frame[25];
    makeSbusFrame(frame, 992U, 0x00U);
    for (int i = 0; i < 25; ++i) {
        s_nowUs += 100U;
        s_lastCb(frame[i], s_lastCbData);
    }
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_COMPLETE);
}

TEST_F(Batch3SbusHandoverTest, Defect_Hd3_03_PartialPrefixAndQueuedDoneMustClearOnReopen)
{
    // EXPECTED RED on unmodified code (HD3-03):
    // Advance well past any prior test's static lastByteAtUs so inter-byte gap triggers resync.
    s_nowUs = 50000U;
    ASSERT_TRUE(sbusInit(&cfg, &rt));
    uint8_t frame[25];
    makeSbusFrame(frame, 992U, 0x00U);
    for (int i = 0; i < 25; ++i) {
        s_nowUs += 100U;
        s_lastCb(frame[i], s_lastCbData);
    }

    // 1) Re-open (handover) without draining rcFrameStatusFn() — stale done=true must NOT survive!
    ASSERT_TRUE(sbusInit(&cfg, &rt));
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_PENDING)
        << "HD3-03: stale completed SBUS frame survived sbusInit() reopen";

    // 2) Feed 10 bytes of a partial frame after inter-frame gap, reopen, then feed 15 non-header bytes within timeout:
    s_nowUs += 5000U;
    for (int i = 0; i < 10; ++i) {
        s_nowUs += 100U;
        s_lastCb(frame[i], s_lastCbData);
    }
    ASSERT_TRUE(sbusInit(&cfg, &rt));
    for (int i = 10; i < 25; ++i) {
        s_nowUs += 100U;
        s_lastCb(frame[i], s_lastCbData);
    }
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_PENDING)
        << "HD3-03: partial SBUS frame prefix survived sbusInit() reopen and falsely completed";
}
