/*
 * Reusable raw-byte replay loader for ARIES host unit tests (C++14, header-only).
 *
 * Reads:
 *   - com_proxy.py logs (`[HH:MM:SS.mmm] [TX|RX ...]` + `  HEX  : ...`)
 *   - raw binary capture files
 *   - inline hex strings
 *
 * Provides deterministic ByteFeeder and ChunkFeeder cursors so tests can push
 * recorded wire bytes straight into real Betaflight/ARIES C parsers and drivers.
 * Fails loudly (exceptions) on missing files, malformed hex, or EOF over-reads.
 */

#ifndef ARIES_REPLAY_LOADER_H
#define ARIES_REPLAY_LOADER_H

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aries_replay {

enum class ReplayDir {
    RX,
    TX,
    BOTH,
};

struct ReplayChunk {
    uint64_t timeMs;
    ReplayDir dir;
    std::vector<uint8_t> bytes;
};

struct ReplayLog {
    std::vector<ReplayChunk> chunks;
    size_t skippedTextBlocks;
};

inline int hexNibble(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    if (ch >= 'a' && ch <= 'f') {
        return 10 + (ch - 'a');
    }
    if (ch >= 'A' && ch <= 'F') {
        return 10 + (ch - 'A');
    }
    return -1;
}

inline std::vector<uint8_t> parseHexBytes(const std::string &text)
{
    std::vector<uint8_t> out;
    int high = -1;
    for (char ch : text) {
        if (std::isspace(static_cast<unsigned char>(ch))) {
            if (high != -1) {
                throw std::invalid_argument("Odd hex nibble before whitespace in: " + text);
            }
            continue;
        }
        const int nib = hexNibble(ch);
        if (nib < 0) {
            throw std::invalid_argument("Invalid hex character in: " + text);
        }
        if (high < 0) {
            high = nib;
        } else {
            out.push_back(static_cast<uint8_t>((high << 4) | nib));
            high = -1;
        }
    }
    if (high != -1) {
        throw std::invalid_argument("Trailing odd hex nibble in: " + text);
    }
    return out;
}

inline bool parseTwoDigits(const std::string &s, size_t pos, uint32_t *out)
{
    if (pos + 2 > s.size() || !std::isdigit(static_cast<unsigned char>(s[pos])) ||
        !std::isdigit(static_cast<unsigned char>(s[pos + 1]))) {
        return false;
    }
    *out = static_cast<uint32_t>((s[pos] - '0') * 10 + (s[pos + 1] - '0'));
    return true;
}

inline bool parseThreeDigits(const std::string &s, size_t pos, uint32_t *out)
{
    if (pos + 3 > s.size() || !std::isdigit(static_cast<unsigned char>(s[pos])) ||
        !std::isdigit(static_cast<unsigned char>(s[pos + 1])) ||
        !std::isdigit(static_cast<unsigned char>(s[pos + 2]))) {
        return false;
    }
    *out = static_cast<uint32_t>((s[pos] - '0') * 100 + (s[pos + 1] - '0') * 10 + (s[pos + 2] - '0'));
    return true;
}

inline bool parseProxyHeader(const std::string &line, uint64_t *rawMs, ReplayDir *dir, bool *isText)
{
    // Expected prefix: [HH:MM:SS.mmm] [TX... or [RX...
    if (line.size() < 18 || line[0] != '[' || line[3] != ':' || line[6] != ':' ||
        line[9] != '.' || line[13] != ']') {
        return false;
    }
    uint32_t hh = 0, mm = 0, ss = 0, ms = 0;
    if (!parseTwoDigits(line, 1, &hh) || !parseTwoDigits(line, 4, &mm) ||
        !parseTwoDigits(line, 7, &ss) || !parseThreeDigits(line, 10, &ms)) {
        return false;
    }
    if (hh > 23 || mm > 59 || ss > 59) {
        return false;
    }
    size_t pos = 14;
    while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos]))) {
        ++pos;
    }
    if (pos + 3 >= line.size() || line[pos] != '[') {
        return false;
    }
    const size_t closePos = line.find(']', pos + 1);
    if (closePos == std::string::npos) {
        return false;
    }
    const std::string tag = line.substr(pos + 1, closePos - pos - 1);
    if (tag.size() < 2) {
        return false;
    }
    const bool startsRx = (tag[0] == 'R' && tag[1] == 'X');
    const bool startsTx = (tag[0] == 'T' && tag[1] == 'X');
    if (!startsRx && !startsTx) {
        return false;
    }
    if (tag.size() > 2 && std::isalnum(static_cast<unsigned char>(tag[2]))) {
        return false;
    }
    *rawMs = static_cast<uint64_t>(((hh * 3600U) + (mm * 60U) + ss) * 1000U + ms);
    *dir = startsTx ? ReplayDir::TX : ReplayDir::RX;
    *isText = (tag.find("TEXT") != std::string::npos);
    return true;
}

inline bool extractHexPayload(const std::string &line, std::string *hexOut)
{
    size_t pos = 0;
    while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos]))) {
        ++pos;
    }
    if (line.compare(pos, 3, "HEX") != 0) {
        return false;
    }
    pos += 3;
    while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos]))) {
        ++pos;
    }
    if (pos >= line.size() || line[pos] != ':') {
        return false;
    }
    *hexOut = line.substr(pos + 1);
    return true;
}

inline ReplayLog loadProxyLog(const std::string &path, ReplayDir filter = ReplayDir::RX)
{
    std::ifstream in(path.c_str());
    if (!in.is_open()) {
        throw std::runtime_error("Cannot open proxy log: " + path);
    }

    ReplayLog log;
    log.skippedTextBlocks = 0;

    bool hasPending = false;
    uint64_t pendingMs = 0;
    ReplayDir pendingDir = ReplayDir::RX;
    bool hasPrevRaw = false;
    uint64_t prevRawMs = 0;
    uint64_t dayOffsetMs = 0;

    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        uint64_t rawMs = 0;
        ReplayDir entryDir = ReplayDir::RX;
        bool isText = false;
        if (parseProxyHeader(line, &rawMs, &entryDir, &isText)) {
            if (hasPrevRaw && rawMs < prevRawMs) {
                dayOffsetMs += 86400000ULL;
            }
            hasPrevRaw = true;
            prevRawMs = rawMs;
            if (isText) {
                ++log.skippedTextBlocks;
                hasPending = false;
            } else {
                hasPending = true;
                pendingMs = rawMs + dayOffsetMs;
                pendingDir = entryDir;
            }
            continue;
        }
        if (hasPending) {
            std::string hexText;
            if (extractHexPayload(line, &hexText)) {
                hasPending = false;
                if (filter == ReplayDir::BOTH || filter == pendingDir) {
                    ReplayChunk chunk;
                    chunk.timeMs = pendingMs;
                    chunk.dir = pendingDir;
                    chunk.bytes = parseHexBytes(hexText);
                    log.chunks.push_back(chunk);
                }
            }
        }
    }
    return log;
}

inline std::vector<uint8_t> loadBinaryFile(const std::string &path)
{
    std::ifstream in(path.c_str(), std::ios::binary);
    if (!in.is_open()) {
        throw std::runtime_error("Cannot open binary capture: " + path);
    }
    std::vector<uint8_t> data;
    char buf[4096];
    while (in.read(buf, sizeof(buf)) || in.gcount() > 0) {
        const std::streamsize got = in.gcount();
        data.insert(data.end(), reinterpret_cast<uint8_t *>(buf),
                    reinterpret_cast<uint8_t *>(buf) + got);
    }
    return data;
}

inline std::vector<uint8_t> flattenBytes(const std::vector<ReplayChunk> &chunks,
                                         ReplayDir filter = ReplayDir::BOTH)
{
    std::vector<uint8_t> flat;
    for (const auto &ch : chunks) {
        if (filter == ReplayDir::BOTH || filter == ch.dir) {
            flat.insert(flat.end(), ch.bytes.begin(), ch.bytes.end());
        }
    }
    return flat;
}

inline std::string resolveReplayLogPath(const std::string &relUnderReplayLogs)
{
    const char *prefixes[] = {
        "unit/replay_logs/",
        "src/test/unit/replay_logs/",
        "replay_logs/",
    };
    for (const char *prefix : prefixes) {
        const std::string candidate = std::string(prefix) + relUnderReplayLogs;
        std::ifstream probe(candidate.c_str());
        if (probe.is_open()) {
            return candidate;
        }
    }
    throw std::runtime_error("Replay log not found relative to cwd: " + relUnderReplayLogs);
}

class ByteFeeder {
public:
    ByteFeeder() : pos_(0) {}
    explicit ByteFeeder(const std::vector<uint8_t> &bytes) : data_(bytes), pos_(0) {}

    void reset() { pos_ = 0; }
    void clear()
    {
        data_.clear();
        pos_ = 0;
    }
    void append(const std::vector<uint8_t> &bytes)
    {
        data_.insert(data_.end(), bytes.begin(), bytes.end());
    }
    void append(const uint8_t *ptr, size_t len)
    {
        data_.insert(data_.end(), ptr, ptr + len);
    }

    size_t total() const { return data_.size(); }
    size_t consumed() const { return pos_; }
    size_t remaining() const { return data_.size() - pos_; }
    bool eof() const { return pos_ >= data_.size(); }

    uint8_t readByte()
    {
        if (eof()) {
            throw std::out_of_range("ByteFeeder::readByte() called at EOF");
        }
        return data_[pos_++];
    }

    std::vector<uint8_t> readUpTo(size_t maxBytes)
    {
        const size_t avail = remaining();
        const size_t take = (maxBytes < avail) ? maxBytes : avail;
        std::vector<uint8_t> out(data_.begin() + static_cast<std::ptrdiff_t>(pos_),
                                 data_.begin() + static_cast<std::ptrdiff_t>(pos_ + take));
        pos_ += take;
        return out;
    }

private:
    std::vector<uint8_t> data_;
    size_t pos_;
};

class ChunkFeeder {
public:
    explicit ChunkFeeder(const std::vector<ReplayChunk> &chunks) : chunks_(chunks), idx_(0) {}

    void reset() { idx_ = 0; }
    size_t total() const { return chunks_.size(); }
    size_t remaining() const { return chunks_.size() - idx_; }
    bool eof() const { return idx_ >= chunks_.size(); }

    const ReplayChunk &next()
    {
        if (eof()) {
            throw std::out_of_range("ChunkFeeder::next() called at EOF");
        }
        return chunks_[idx_++];
    }

private:
    std::vector<ReplayChunk> chunks_;
    size_t idx_;
};

} // namespace aries_replay

#endif // ARIES_REPLAY_LOADER_H
