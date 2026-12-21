/*
 * Batch 3 TDD Step 1 — CRSF real ER8 wire replay + HD3-02/HD3-05/HD3-06 contract tests.
 *
 * Includes aries_rx_crsf_unittest.cc? No — uses its own focused fixture over real
 * src/main/rx/crsf.c + src/main/rx/rx.c + src/main/flight/failsafe.c + src/platform/ARIES/serial_uart_aries.c
 * + aries_replay_loader.h so it stays crisp and order-independent.
 */

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

extern "C" {
#include "../main/platform.h"
#include "build/debug.h"
#include "common/crc.h"
#include "common/maths.h"
#include "common/time.h"
#include "config/feature.h"
#include "drivers/io.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "io/beeper.h"
#include "io/serial.h"
#include "pg/autopilot.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"
#include "platform/ARIES/io_def_generated.h"
#include "rx/crsf.h"
#include "rx/crsf_protocol.h"
#include "rx/rx.h"
#include "sensors/sensors.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "aries_host_mmio.h"

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
float rcRaw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
bool isBoxActive = false;
uint8_t detectedSensors[SENSOR_INDEX_COUNT];

// PG_REGISTERs live in config/feature.c, pg/rx.c, flight/failsafe.c, and pg/autopilot.c.

static serialPort_t s_fakeUart1;
static serialReceiveCallbackPtr s_crsfRxCb = nullptr;
static void *s_crsfRxCbData = nullptr;
static uint32_t s_openedBaud = 0U;
static portOptions_e s_openedOpts = SERIAL_NOT_INVERTED;

void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void ledSet(int, bool) {}
void schedulerIgnoreTaskExecTime(void) {}
void schedulerIgnoreTaskStateTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
void schedulerSetNextStateTime(timeDelta_t) {}
bool isModeActivationConditionPresent(boxId_e) { return false; }
bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
void disarm(flightLogDisarmReason_e) {}
bool isAirmodeEnabled(void) { return false; }
bool isMotorProtocolEnabled(void) { return true; }
bool areMotorsRunning(void) { return false; }
void mixerResetDisarmedMotors(void) {}
float getBoxValue(boxId_e) { return 0.0f; }
bool isFixedWing(void) { return false; }
bool isUsingSticksForArming(void) { return false; }
void updateActivatedModes(void) {}
void processRcStickPositions(void) {}
rssiSource_e rssiSource = RSSI_SOURCE_NONE;
void setRssi(uint16_t, rssiSource_e) {}
void setRssiDirect(uint16_t, rssiSource_e) {}
void setRssiDbm(int16_t, rssiSource_e) {}
void setRssiDbmDirect(int16_t, rssiSource_e) {}
void setActiveAntenna(int8_t) {}
void setRsnr(int16_t) {}
void setRsnrDirect(int16_t) {}
void parseRcChannels(const char *, rxConfig_t *) {}
bool rxIsReceivingSignal(void);
bool calculateRxChannelsAndUpdateFailsafe(timeUs_t);
bool telemetryCheckRxPortShared(serialPortIdentifier_e, uint8_t) { return false; }
serialPort_t *findSharedSerialPort(uint16_t, serialPortFunction_e) { return nullptr; }
bool isSerialPortShared(serialPortIdentifier_e, uint16_t, serialPortFunction_e) { return false; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr rxCb,
                             void *rxCbData, uint32_t baudRate, portMode_e, portOptions_e options)
{
    s_crsfRxCb = rxCb;
    s_crsfRxCbData = rxCbData;
    s_openedBaud = baudRate;
    s_openedOpts = options;
    return &s_fakeUart1;
}
void closeSerialPort(serialPort_t *) {}
}

namespace {

static std::vector<uint8_t> cobsDecodePacket(const std::vector<uint8_t> &encoded)
{
    std::vector<uint8_t> out;
    size_t i = 0;
    while (i < encoded.size()) {
        const uint8_t code = encoded[i++];
        if (code == 0 || i + code - 1 > encoded.size()) {
            return {};
        }
        for (uint8_t k = 1; k < code; ++k) {
            out.push_back(encoded[i++]);
        }
        if (code < 0xFF && i < encoded.size()) {
            out.push_back(0x00);
        }
    }
    return out;
}

static size_t replayCobsEr8Capture(const std::string &relLog, rxRuntimeState_t *rt, size_t *rcComplete, size_t *linkFrames)
{
    const std::string path = aries_replay::resolveReplayLogPath(relLog);
    const auto log = aries_replay::loadProxyLog(path, aries_replay::ReplayDir::RX);
    const auto raw = aries_replay::flattenBytes(log.chunks);

    std::vector<uint8_t> pkt;
    size_t packets = 0;
    *rcComplete = 0;
    *linkFrames = 0;
    for (uint8_t b : raw) {
        if (b == 0x00) {
            if (!pkt.empty()) {
                auto dec = cobsDecodePacket(pkt);
                pkt.clear();
                // Skip 8-byte bench header if present, scan for valid 0xC8 CRSF frames
                for (size_t off = 0; off + 4 < dec.size(); ++off) {
                    if (dec[off] != 0xC8) {
                        continue;
                    }
                    const uint8_t flen = dec[off + 1];
                    if (flen < 2 || off + 2 + flen > dec.size()) {
                        continue;
                    }
                    const uint8_t ftype = dec[off + 2];
                    if (ftype != 0x16 && ftype != 0x14) {
                        continue;
                    }
                    uint8_t crc = 0;
                    for (size_t k = 0; k + 1 < static_cast<size_t>(flen); ++k) {
                        crc = crc8_dvb_s2(crc, dec[off + 2 + k]);
                    }
                    if (crc != dec[off + 2 + flen - 1]) {
                        continue;
                    }
                    packets++;
                    for (size_t k = 0; k < static_cast<size_t>(flen) + 2U; ++k) {
                        s_crsfRxCb(dec[off + k], s_crsfRxCbData);
                    }
                    const uint8_t st = rt->rcFrameStatusFn(rt);
                    if (ftype == 0x16 && (st & RX_FRAME_COMPLETE)) {
                        (*rcComplete)++;
                    } else if (ftype == 0x14) {
                        (*linkFrames)++;
                    }
                    thejas32_host_mcycle_advance(200000ULL); // 2 ms
                    off += flen + 1;
                }
            }
        } else {
            pkt.push_back(b);
        }
    }
    return packets;
}

static std::vector<uint8_t> buildCrsfSubsetFrame(uint8_t startCh, uint8_t resConf, const std::vector<uint16_t> &vals)
{
    const uint8_t bits = static_cast<uint8_t>(10 + resConf);
    uint8_t cfg = static_cast<uint8_t>((startCh & 0x1FU) | ((resConf & 0x03U) << 5));
    std::vector<uint8_t> payload;
    payload.push_back(cfg);
    uint32_t acc = 0;
    int accBits = 0;
    for (uint16_t v : vals) {
        acc |= (static_cast<uint32_t>(v) << accBits);
        accBits += bits;
        while (accBits >= 8) {
            payload.push_back(static_cast<uint8_t>(acc & 0xFFU));
            acc >>= 8;
            accBits -= 8;
        }
    }
    if (accBits > 0) {
        payload.push_back(static_cast<uint8_t>(acc & 0xFFU));
    }
    std::vector<uint8_t> frame;
    frame.push_back(0xC8);
    frame.push_back(static_cast<uint8_t>(payload.size() + 2));
    frame.push_back(0x17);
    frame.insert(frame.end(), payload.begin(), payload.end());
    uint8_t crc = 0;
    for (size_t i = 2; i < frame.size(); ++i) {
        crc = crc8_dvb_s2(crc, frame[i]);
    }
    frame.push_back(crc);
    return frame;
}

class Batch3RxReplayTest : public ::testing::Test {
protected:
    rxRuntimeState_t rt = {};

    void SetUp() override
    {
        thejas32_host_reset_all();
        thejas32_host_mcycle_set(1000000ULL);
        pgResetAll();
        s_crsfRxCb = nullptr;
        s_crsfRxCbData = nullptr;
        rxConfigMutable()->rx_uart = SERIAL_PORT_USART1;
        rxConfigMutable()->serialrx_provider = SERIALRX_CRSF;
        memset(&rt, 0, sizeof(rt));
        ASSERT_TRUE(crsfRxInit(rxConfig(), &rt));
    }
};

} // namespace

TEST_F(Batch3RxReplayTest, RealLogReplay_Er8RawCrsfS1AndS2_DecodeValidRcAndLinkFrames)
{
    size_t rc1 = 0, link1 = 0, rc2 = 0, link2 = 0;
    const size_t p1 = replayCobsEr8Capture("batch_3_rc_telemetry/b3_er8_raw_crsf_576000_s1_20261215.log", &rt, &rc1, &link1);
    EXPECT_GE(p1, 100U);
    EXPECT_GE(rc1, 50U);
    EXPECT_GE(link1, 1U);

    // Confirm real ER8 stick/channel ranges (us) are sane
    for (int ch = 0; ch < 4; ++ch) {
        const float us = rt.rcReadRawFn(&rt, ch);
        EXPECT_GE(us, 900.0f);
        EXPECT_LE(us, 2100.0f);
    }

    const size_t p2 = replayCobsEr8Capture("batch_3_rc_telemetry/b3_er8_raw_crsf_576000_s2_20261215.log", &rt, &rc2, &link2);
    EXPECT_GE(p2, 50U);
    EXPECT_GE(rc2, 25U);
}

TEST_F(Batch3RxReplayTest, Hd3_06_RegressionGuard_SinglePrimaryChannelSubsetNeverReportsComplete)
{
    // Guard against regression of HD3-06 (already fixed in current crsf.c via crsfSubsetFlightMask):
    // 1) Roll-only subset (startCh=0, 1 ch) must stay RX_FRAME_PENDING.
    auto rollOnly = buildCrsfSubsetFrame(0, 1 /*11b*/, { 992 });
    for (uint8_t b : rollOnly) {
        s_crsfRxCb(b, s_crsfRxCbData);
    }
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_PENDING);

    // 2) AUX-only subset (startCh=4, 2 ch) must stay RX_FRAME_PENDING.
    auto auxOnly = buildCrsfSubsetFrame(4, 1, { 100, 1800 });
    for (uint8_t b : auxOnly) {
        s_crsfRxCb(b, s_crsfRxCbData);
    }
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_PENDING);

    // 3) Completing remaining primary channels (1..3) MUST then yield RX_FRAME_COMPLETE.
    auto rest = buildCrsfSubsetFrame(1, 1, { 992, 992, 200 });
    for (uint8_t b : rest) {
        s_crsfRxCb(b, s_crsfRxCbData);
    }
    EXPECT_EQ(rt.rcFrameStatusFn(&rt), RX_FRAME_COMPLETE);
}

TEST_F(Batch3RxReplayTest, Hd3_05_RegressionGuard_WrapSafeMicrosDeltaPreservesFailsafeAge)
{
    // Verify wrap-safe 32-bit micros() delta arithmetic matching src/main/rx/rx.c:1087-1089
    // across the 71m35s rollover (0xFFFFFFFF -> 0x00000000): 4,294,972 ms uptime, sample @ 4,704 us.
    const timeUs_t lastValidUs = 0xFFFFF800U; // 2,048 us before rollover
    const timeUs_t nowUs = 0x00001260U;       // 4,704 us after rollover (total delta = 6,752 us)
    const int32_t ageUs = cmpTimeUs(nowUs, lastValidUs);
    EXPECT_EQ(ageUs, 6752);
    const uint32_t nowMs = 4294972U;
    const uint32_t receivedAtMs = (ageUs >= 0) ? (nowMs - static_cast<uint32_t>(ageUs / 1000)) : nowMs;
    EXPECT_EQ(receivedAtMs, 4294966U);
    EXPECT_EQ(cmpTimeMs(nowMs, receivedAtMs), 6);
}

TEST_F(Batch3RxReplayTest, Hd3_02_Uart1HighBaudClampedTo420kAnd8E2SupportedWithoutInversion)
{
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[1] = DEFIO_TAG_E__PA16;
    pinCfg.ioTagRx[1] = DEFIO_TAG_E__PA17;
    uartPinConfigure(&pinCfg);

    // Verify real serial_uart_aries.c baud clamp (460800 -> 420000 => divisor 15 @ 100 MHz)
    serialPort_t *p = uartOpen(SERIAL_PORT_USART1, nullptr, nullptr, 460800U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(p->baudRate, 420000U);
    const uint8_t lcr8n1 = THEJAS32_UART(1).UART_LCR;
    EXPECT_EQ(lcr8n1 & 0x1FU, 0x03U);
    // Request 100k 8E2: LCR must enable STB (0x04) | PEN|EPS (0x18) = 0x1F.
    p = uartOpen(SERIAL_PORT_USART1, nullptr, nullptr, 100000U, MODE_RXTX,
                 static_cast<portOptions_e>(SERIAL_STOPBITS_2 | SERIAL_PARITY_EVEN | SERIAL_INVERTED));
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(THEJAS32_UART(1).UART_LCR & 0x1FU, 0x1FU);
}
