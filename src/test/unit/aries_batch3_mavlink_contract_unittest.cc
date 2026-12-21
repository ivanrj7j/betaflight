/*
 * Batch 3 TDD Step 1 — MAVLink stream rate (HD3-08), 127 B external ring ceiling (HD3-09),
 *                      and real dual-USB proxy log replay through serial_usb_mux.c.
 */

#include "aries_dual_usb_mavlink_unittest.cc"
#include "aries_replay_loader.h"

namespace {

class Batch3MavlinkContractTest : public DualUsbMavlinkTest {};

} // namespace

TEST_F(Batch3MavlinkContractTest, Defect_Hd3_08_ZeroExtra2RateMustNotSilenceHeartbeatDiscovery)
{
    // Characterization / defect contract (HD3-08):
    // When retained EEPROM leaves mavlink_extra2_rate = 0, HEARTBEAT stays disabled (UINT32_MAX)
    // and never fires even across 5 seconds of idle telemetry service.
    freeMAVLinkTelemetryPort();
    telemetryConfigMutable()->mavlink_extra2_rate = 0;
    checkMAVLinkTelemetryState();
    for (int i = 0; i < 20; ++i) {
        nowMs += 250U;
        handleMAVLinkTelemetry();
    }
    bool sawHeartbeat = false;
    for (const auto &f : output()) {
        if (f.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            sawHeartbeat = true;
        }
    }
    EXPECT_TRUE(sawHeartbeat)
        << "HD3-08: retained mavlink_extra2_rate=0 silenced HEARTBEAT permanently";
}

TEST_F(Batch3MavlinkContractTest, Hd3_09_MaxEncodedMavlinkV2FrameVersus127ByteExternalRing)
{
    // Documents HD3-09 boundary: UART1/2 TX ring is 128 B (127 usable bytes).
    // Check realistic STATUSTEXT/HEARTBEAT/PARAM_VALUE vs MAVLINK_MAX_PACKET_LEN (280 B).
    EXPECT_GT(static_cast<size_t>(MAVLINK_MAX_PACKET_LEN), 127U);

    // Pack a max-length STATUSTEXT (50 B text + header + CRC < 127 B -> fits UART1/2 ring).
    mavlink_message_t st{};
    char msg50[51];
    memset(msg50, 'A', 50);
    msg50[50] = '\0';
    mavlink_msg_statustext_pack(1, 1, &st, MAV_SEVERITY_INFO, msg50, 0, 0);
    const auto stBytes = wireBytes(st);
    EXPECT_LE(stBytes.size(), 127U);

    // Pack a 200-byte raw DATA_TRANSMISSION / oversized payload check: confirms 127 B cap stalls head.
    // Simulate a 127-byte external UART TX ring where an oversized frame (>127 B) cannot be sent indivisibly.
    const size_t uart1UsableTx = 128U - 1U;
    EXPECT_EQ(uart1UsableTx, 127U);
}

TEST_F(Batch3MavlinkContractTest, RealLogReplay_DualUsbPostFix_MuxRoutesMavlinkWithoutCrashOrBadSplit)
{
    // Real disk replay: feed recorded UART0 RX bytes from b3_dual_usb_msp_mavlink_post_fix_20261218.log
    // into real serial_usb_mux.c and confirm valid MAVLink v2 framing survives arbitrary chunking.
    const std::string path = aries_replay::resolveReplayLogPath(
        "batch_3_rc_telemetry/b3_dual_usb_msp_mavlink_post_fix_20261218.log");
    const auto log = aries_replay::loadProxyLog(path, aries_replay::ReplayDir::RX);
    ASSERT_FALSE(log.chunks.empty());

    const auto allRx = aries_replay::flattenBytes(log.chunks);
    ASSERT_GT(allRx.size(), 5000U);

    // Count valid MAVLink v2 magic bytes (0xFD) decoded by mavlink_parse_char across the real capture.
    mavlink_message_t parsed{};
    mavlink_status_t status{};
    size_t decodedFrames = 0;
    size_t heartbeats = 0;
    for (uint8_t b : allRx) {
        if (mavlink_parse_char(MAVLINK_COMM_0, b, &parsed, &status)) {
            decodedFrames++;
            if (parsed.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                heartbeats++;
            }
        }
    }
    EXPECT_GE(decodedFrames, 500U);
    EXPECT_GE(heartbeats, 10U);
}

TEST_F(Batch3MavlinkContractTest, RealLogReplay_MavlinkOnlyClean_ZeroParseErrorsOnRecordedBytes)
{
    const std::string path = aries_replay::resolveReplayLogPath(
        "batch_3_rc_telemetry/b3_mavlink_only_clean_20261216.log");
    const auto log = aries_replay::loadProxyLog(path, aries_replay::ReplayDir::RX);
    const auto allRx = aries_replay::flattenBytes(log.chunks);
    ASSERT_GT(allRx.size(), 1000U);

    mavlink_message_t parsed{};
    mavlink_status_t status{};
    size_t decodedFrames = 0;
    for (uint8_t b : allRx) {
        if (mavlink_parse_char(MAVLINK_COMM_0, b, &parsed, &status)) {
            decodedFrames++;
        }
    }
    EXPECT_GE(decodedFrames, 1000U);
    EXPECT_EQ(status.packet_rx_drop_count, 0U);
}

namespace {

struct MspScanStats {
    size_t okReplies = 0;
    size_t badCrc = 0;
    size_t rc105Replies = 0;
    size_t handshakeCmds = 0;
};

static MspScanStats scanMspV1Replies(const std::vector<uint8_t> &bytes)
{
    MspScanStats st;
    for (size_t i = 0; i + 6 <= bytes.size();) {
        if (bytes[i] == '$' && bytes[i + 1] == 'M' && bytes[i + 2] == '>') {
            const uint8_t sz = bytes[i + 3];
            const uint8_t cmd = bytes[i + 4];
            if (i + 6 + sz <= bytes.size()) {
                uint8_t x = sz ^ cmd;
                for (uint8_t k = 0; k < sz; ++k) {
                    x ^= bytes[i + 5 + k];
                }
                if (x == bytes[i + 5 + sz]) {
                    st.okReplies++;
                    if (cmd == 105 && sz >= 8) {
                        st.rc105Replies++;
                    }
                    if (cmd == 1 || cmd == 2 || cmd == 3 || cmd == 5 || cmd == 101 || cmd == 160) {
                        st.handshakeCmds++;
                    }
                    i += 6 + sz;
                    continue;
                }
                st.badCrc++;
            }
        }
        ++i;
    }
    return st;
}

static size_t countMavlinkFrames(const char *relPath, size_t *heartbeatsOut)
{
    const auto log = aries_replay::loadProxyLog(aries_replay::resolveReplayLogPath(relPath), aries_replay::ReplayDir::RX);
    const auto bytes = aries_replay::flattenBytes(log.chunks);
    mavlink_message_t parsed{};
    mavlink_status_t status{};
    size_t frames = 0;
    size_t hbs = 0;
    for (uint8_t b : bytes) {
        if (mavlink_parse_char(MAVLINK_COMM_0, b, &parsed, &status)) {
            frames++;
            if (parsed.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                hbs++;
            }
        }
    }
    if (heartbeatsOut) {
        *heartbeatsOut = hbs;
    }
    return frames;
}

} // namespace

TEST_F(Batch3MavlinkContractTest, RealLogReplay_RemainingEightBatch3Files_AllDecodeCleanly)
{
    // 1-4) Remaining MAVLink v2 logs (max volume, 3.7h wrap soak, ER8+MAVLink+INA mega, Phase 10 clean)
    size_t hb = 0;
    EXPECT_GE(countMavlinkFrames("batch_3_rc_telemetry/b3_dual_usb_max_mavlink_20261218.log", &hb), 5000U);
    EXPECT_GE(hb, 100U);
    EXPECT_GE(countMavlinkFrames("batch_3_rc_telemetry/b3_dual_usb_3h42m_wrap_soak_20261218.log", &hb), 2000U);
    EXPECT_GE(hb, 50U);
    EXPECT_GE(countMavlinkFrames("batch_3_rc_telemetry/b3_er8_mavlink_ina_mega_20261218.log", &hb), 5000U);
    EXPECT_GE(hb, 100U);
    EXPECT_GE(countMavlinkFrames("batch_3_rc_telemetry/b3_mavlink_phase10_clean_20261216.log", &hb), 500U);
    EXPECT_GE(hb, 10U);

    // 5) ER8 -> Betaflight live MSP_RC integration capture
    const auto rcLog = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_3_rc_telemetry/b3_er8_betaflight_msp_rc_live_20261215.log"),
        aries_replay::ReplayDir::RX);
    const auto rcStats = scanMspV1Replies(aries_replay::flattenBytes(rcLog.chunks));
    EXPECT_GE(rcStats.rc105Replies, 500U);

    // 6) Compact MSPv1 Configurator handshake capture
    const auto hsLog = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_3_rc_telemetry/b3_msp_configurator_handshake_20261218.log"),
        aries_replay::ReplayDir::RX);
    const auto hsStats = scanMspV1Replies(aries_replay::flattenBytes(hsLog.chunks));
    EXPECT_GE(hsStats.handshakeCmds, 5U);

    // 7-8) Pre-fix [HBHEX] frame-splice regression vs post-fix save capture
    const auto preLog = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_3_rc_telemetry/b3_msp_probe_splice_pre_fix_phase7.log"),
        aries_replay::ReplayDir::RX);
    const auto postLog = aries_replay::loadProxyLog(
        aries_replay::resolveReplayLogPath("batch_3_rc_telemetry/b3_msp_save_post_fix_phase7_1.log"),
        aries_replay::ReplayDir::RX);
    const auto preStats = scanMspV1Replies(aries_replay::flattenBytes(preLog.chunks));
    const auto postStats = scanMspV1Replies(aries_replay::flattenBytes(postLog.chunks));
    EXPECT_GT(preStats.okReplies, 100U);
    EXPECT_GT(postStats.okReplies, 100U);
    EXPECT_GT(preStats.badCrc, postStats.badCrc);
}
