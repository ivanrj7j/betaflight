/*
 * Unit tests for src/test/unit/aries_replay_loader.h.
 * Covers hex/binary/proxy parsing, midnight wraparound, TEXT skipping,
 * ByteFeeder/ChunkFeeder contracts, fail-fast errors, and real curated logs
 * under src/test/unit/replay_logs/.
 */

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include "gtest/gtest.h"
#include "aries_replay_loader.h"

namespace {

using aries_replay::ByteFeeder;
using aries_replay::ChunkFeeder;
using aries_replay::ReplayChunk;
using aries_replay::ReplayDir;
using aries_replay::ReplayLog;
using aries_replay::flattenBytes;
using aries_replay::loadBinaryFile;
using aries_replay::loadProxyLog;
using aries_replay::parseHexBytes;
using aries_replay::resolveReplayLogPath;

class TempFile {
public:
    explicit TempFile(const std::string &content, bool binary = false)
    {
        char tmpl[] = "/tmp/aries_replay_loader_test_XXXXXX";
        const int fd = mkstemp(tmpl);
        if (fd < 0) {
            throw std::runtime_error("mkstemp failed");
        }
        close(fd);
        path_ = tmpl;
        std::ofstream out(path_.c_str(), binary ? (std::ios::binary | std::ios::trunc) : std::ios::trunc);
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
    }

    explicit TempFile(const std::vector<uint8_t> &bytes)
    {
        char tmpl[] = "/tmp/aries_replay_loader_bin_XXXXXX";
        const int fd = mkstemp(tmpl);
        if (fd < 0) {
            throw std::runtime_error("mkstemp failed");
        }
        close(fd);
        path_ = tmpl;
        std::ofstream out(path_.c_str(), std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }

    ~TempFile() { std::remove(path_.c_str()); }
    const std::string &path() const { return path_; }

private:
    std::string path_;
};

} // namespace

TEST(AriesReplayLoader, ParseHexBytes_HandlesMixedFormattingAndRejectsMalformedInput)
{
    // Arrange / Act / Assert: spaced, packed, lowercase, uppercase, and empty.
    EXPECT_EQ(parseHexBytes(""), std::vector<uint8_t>());
    EXPECT_EQ(parseHexBytes("   \t\r\n "), std::vector<uint8_t>());
    EXPECT_EQ(parseHexBytes("24 4d 3E\t00 ff"),
              (std::vector<uint8_t>{0x24, 0x4D, 0x3E, 0x00, 0xFF}));
    EXPECT_EQ(parseHexBytes("b5620107"),
              (std::vector<uint8_t>{0xB5, 0x62, 0x01, 0x07}));

    // Odd nibble or invalid char must fail loudly instead of dropping data.
    EXPECT_THROW(parseHexBytes("A 01"), std::invalid_argument);
    EXPECT_THROW(parseHexBytes("01 A"), std::invalid_argument);
    EXPECT_THROW(parseHexBytes("ZZ 01"), std::invalid_argument);
}

TEST(AriesReplayLoader, LoadProxyLog_ParsesTxRxHandlesCrlfSkipsTextAndMidnightWrap)
{
    // Arrange: mixed CRLF proxy session spanning midnight with TEXT and non-HEX headers.
    const std::string content =
        "[23:59:59.500] [PROXY READY] Target=COM10 @ 115200\r\n"
        "[23:59:59.900] [TX(COM10) <- WS 6B MSP1(< cmd=1 len=0)]\r\n"
        "  HEX  : 24 4D 3C 00 01 01\r\n"
        "[23:59:59.950] [RX <- COM9 12B TEXT]\r\n"
        "[HBHEX 1,2,3,4,5,6,7,8,1]\r\n"
        "[23:59:59.980] [RX1 rx=10 crsf=1]\r\n"
        "  HEX  : AA BB CC\r\n"
        "[00:00:00.100] [RX 9B MSP1(> cmd=1 len=3)]\r\n"
        "  HEX  : 24 4D 3E 03 01 00 01 31 32\r\n"
        "[00:00:00.250] [RX 2B]\r\n"
        "  HEX  : FD 00\r\n";
    TempFile file(content);

    // Act: load BOTH, RX only, and TX only.
    const ReplayLog both = loadProxyLog(file.path(), ReplayDir::BOTH);
    const ReplayLog rxOnly = loadProxyLog(file.path(), ReplayDir::RX);
    const ReplayLog txOnly = loadProxyLog(file.path(), ReplayDir::TX);

    // Assert: RX1 tag ignored, TEXT block counted, midnight wrap preserves +200 ms delta.
    EXPECT_EQ(both.skippedTextBlocks, 1u);
    ASSERT_EQ(both.chunks.size(), 3u);
    EXPECT_EQ(both.chunks[0].dir, ReplayDir::TX);
    EXPECT_EQ(both.chunks[0].bytes, (std::vector<uint8_t>{0x24, 0x4D, 0x3C, 0x00, 0x01, 0x01}));
    EXPECT_EQ(both.chunks[1].dir, ReplayDir::RX);
    EXPECT_EQ(both.chunks[1].timeMs - both.chunks[0].timeMs, 200u);
    EXPECT_EQ(both.chunks[2].timeMs - both.chunks[1].timeMs, 150u);
    EXPECT_EQ(both.chunks[2].bytes, (std::vector<uint8_t>{0xFD, 0x00}));

    ASSERT_EQ(rxOnly.chunks.size(), 2u);
    ASSERT_EQ(txOnly.chunks.size(), 1u);
    EXPECT_EQ(flattenBytes(both.chunks, ReplayDir::RX).size(), 11u);
    EXPECT_EQ(flattenBytes(both.chunks, ReplayDir::TX).size(), 6u);
    EXPECT_EQ(flattenBytes(both.chunks, ReplayDir::BOTH).size(), 17u);
}

TEST(AriesReplayLoader, LoadProxyLog_FailsFastOnMissingFileOrCorruptHex)
{
    EXPECT_THROW(loadProxyLog("/tmp/does_not_exist_aries_replay.log"), std::runtime_error);
    EXPECT_THROW(loadBinaryFile("/tmp/does_not_exist_aries_replay.bin"), std::runtime_error);
    EXPECT_THROW(resolveReplayLogPath("batch_9_nonexistent/missing.log"), std::runtime_error);

    TempFile bad("[12:00:00.000] [RX 2B]\n  HEX  : 24 GG\n");
    EXPECT_THROW(loadProxyLog(bad.path(), ReplayDir::RX), std::invalid_argument);
}

TEST(AriesReplayLoader, LoadBinaryFile_RoundTripsAllByteValuesPastBufferSize)
{
    std::vector<uint8_t> expected(5000);
    for (size_t i = 0; i < expected.size(); ++i) {
        expected[i] = static_cast<uint8_t>(i & 0xFFU);
    }
    TempFile bin(expected);
    EXPECT_EQ(loadBinaryFile(bin.path()), expected);
}

TEST(AriesReplayLoader, ByteFeederAndChunkFeeder_EnforceBoundsResetAndStreamingAppend)
{
    ByteFeeder feeder({0x01, 0x02, 0x03, 0x04});
    EXPECT_EQ(feeder.total(), 4u);
    EXPECT_EQ(feeder.remaining(), 4u);
    EXPECT_FALSE(feeder.eof());

    EXPECT_EQ(feeder.readByte(), 0x01);
    EXPECT_EQ(feeder.readUpTo(0), std::vector<uint8_t>());
    EXPECT_EQ(feeder.readUpTo(2), (std::vector<uint8_t>{0x02, 0x03}));
    EXPECT_EQ(feeder.consumed(), 3u);

    const uint8_t extra[2] = {0xAA, 0xBB};
    feeder.append(extra, 2);
    EXPECT_EQ(feeder.remaining(), 3u);
    EXPECT_EQ(feeder.readUpTo(10), (std::vector<uint8_t>{0x04, 0xAA, 0xBB}));
    EXPECT_TRUE(feeder.eof());
    EXPECT_THROW(feeder.readByte(), std::out_of_range);

    feeder.reset();
    EXPECT_EQ(feeder.remaining(), 6u);
    feeder.clear();
    EXPECT_EQ(feeder.total(), 0u);
    EXPECT_TRUE(feeder.eof());

    std::vector<ReplayChunk> chunks = {
        {100u, ReplayDir::TX, {0x24}},
        {150u, ReplayDir::RX, {0x4D, 0x3E}},
    };
    ChunkFeeder cf(chunks);
    EXPECT_EQ(cf.total(), 2u);
    EXPECT_EQ(cf.next().timeMs, 100u);
    EXPECT_EQ(cf.next().dir, ReplayDir::RX);
    EXPECT_TRUE(cf.eof());
    EXPECT_THROW(cf.next(), std::out_of_range);
    cf.reset();
    EXPECT_EQ(cf.remaining(), 2u);
}

TEST(AriesReplayLoader, RealCuratedReplayLogs_LoadExpectedWireBytesAndSkipTextOnlyLogs)
{
    // Batch 3 MSP handshake log: real TX ($M<) and RX ($M>) wire bytes.
    const ReplayLog msp = loadProxyLog(
        resolveReplayLogPath("batch_3_rc_telemetry/b3_msp_configurator_handshake_20261218.log"),
        ReplayDir::BOTH);
    ASSERT_GT(msp.chunks.size(), 100u);
    const std::vector<uint8_t> mspTx = flattenBytes(msp.chunks, ReplayDir::TX);
    const std::vector<uint8_t> mspRx = flattenBytes(msp.chunks, ReplayDir::RX);
    ASSERT_GE(mspTx.size(), 6u);
    ASSERT_GE(mspRx.size(), 6u);
    EXPECT_EQ(std::vector<uint8_t>(mspTx.begin(), mspTx.begin() + 6),
              (std::vector<uint8_t>{0x24, 0x4D, 0x3C, 0x00, 0x01, 0x01}));
    EXPECT_EQ(std::vector<uint8_t>(mspRx.begin(), mspRx.begin() + 3),
              (std::vector<uint8_t>{0x24, 0x4D, 0x3E}));

    // Batch 3 raw COBS ER8 UART1 capture @ 576000 baud (> 200 KB).
    const ReplayLog er8 = loadProxyLog(
        resolveReplayLogPath("batch_3_rc_telemetry/b3_er8_raw_crsf_576000_s1_20261215.log"),
        ReplayDir::RX);
    EXPECT_GT(flattenBytes(er8.chunks).size(), 200000u);

    // Batch 3 combined dual-USB capture: timestamps stay monotonic across the log.
    const ReplayLog dual = loadProxyLog(
        resolveReplayLogPath("batch_3_rc_telemetry/b3_dual_usb_msp_mavlink_post_fix_20261218.log"),
        ReplayDir::RX);
    ASSERT_GT(dual.chunks.size(), 100u);
    for (size_t i = 1; i < dual.chunks.size(); ++i) {
        EXPECT_GE(dual.chunks[i].timeMs, dual.chunks[i - 1].timeMs);
    }

    // TEXT-only logs return 0 HEX chunks and explicitly report skipped TEXT blocks.
    const ReplayLog navText = loadProxyLog(
        resolveReplayLogPath("batch_1_gnss_compass/b1_m10_outdoor_brief_loss_nav_pvt_20261212.log"),
        ReplayDir::BOTH);
    EXPECT_TRUE(navText.chunks.empty());
    EXPECT_GT(navText.skippedTextBlocks, 100u);

    // Mixed log with a single 1-byte KBD TX ('D' = 0x44) amidst TEXT blocks.
    const ReplayLog navLocked = loadProxyLog(
        resolveReplayLogPath("batch_1_gnss_compass/b1_m10_outdoor_3d_locked_nav_pvt_20261212.log"),
        ReplayDir::BOTH);
    ASSERT_EQ(navLocked.chunks.size(), 1u);
    EXPECT_EQ(navLocked.chunks[0].dir, ReplayDir::TX);
    EXPECT_EQ(navLocked.chunks[0].bytes, (std::vector<uint8_t>{0x44}));
    EXPECT_GT(navLocked.skippedTextBlocks, 100u);

    const ReplayLog inaText = loadProxyLog(
        resolveReplayLogPath("batch_4_battery_esc/b4_ina219_standalone_live_pack_20261218.log"),
        ReplayDir::BOTH);
    EXPECT_TRUE(inaText.chunks.empty());
    EXPECT_GT(inaText.skippedTextBlocks, 5u);
}
