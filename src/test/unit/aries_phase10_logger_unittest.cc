#include <algorithm>
#include <array>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "aries_phase10_logger_test.h"
#include "flight/aries_logger.h"

namespace {

constexpr uint32_t Spi3Base = 0x10200200U;
constexpr uint32_t FlashSize = 0x200000U;
constexpr uint32_t PageSize = 256;
constexpr uint32_t FrameHeaderSize = 16;
constexpr uint32_t SectorSize = 4096;
constexpr uint32_t PartitionStart = 0x080000U;
// A small fixture leaves protected bytes on both sides inside the same device.
constexpr uint32_t PartitionEnd = PartitionStart + 3 * SectorSize;
constexpr uint32_t InvalidOffset = std::numeric_limits<uint32_t>::max();

constexpr uint8_t Identify = 0x9f;
constexpr uint8_t ReleasePowerDown = 0xab;
constexpr uint8_t ReadStatus = 0x05;
constexpr uint8_t WriteEnable = 0x06;
constexpr uint8_t WriteDisable = 0x04;
constexpr uint8_t ReadData = 0x03;
constexpr uint8_t ProgramPage = 0x02;
constexpr uint8_t EraseSector = 0x20;
constexpr uint8_t ChipErase = 0x60;
constexpr uint8_t AlternateChipErase = 0xc7;

struct Command {
    uint32_t controller;
    uint8_t opcode;
    uint32_t address;
    uint32_t size;
    bool writeEnabled;
};

class FakeNor {
public:
    std::vector<uint8_t> contents = std::vector<uint8_t>(FlashSize, 0xff);
    std::vector<Command> commands;
    std::array<uint8_t, 3> jedecId = {0x1f, 0x86, 0x01};
    uint8_t failOpcode = 0;
    bool denyWriteEnable = false;
    bool keepBusy = false;
    unsigned busyPollsAfterMutation = 0;
    uint32_t corruptReadAddress = InvalidOffset;
    uint32_t cutProgramAfterBytes = InvalidOffset;
    bool powerLost = false;

    static bool transfer(void *context, uint32_t controller, const uint8_t *tx, uint8_t *rx, size_t size)
    {
        return static_cast<FakeNor *>(context)->command(controller, tx, rx, size);
    }

    size_t count(uint8_t opcode) const
    {
        return std::count_if(commands.begin(), commands.end(), [opcode](const Command &event) {
            return event.opcode == opcode;
        });
    }

    void powerCycle()
    {
        writeEnabled = false;
        busyPollsRemaining = 0;
        powerLost = false;
        cutProgramAfterBytes = InvalidOffset;
    }

private:
    bool writeEnabled = false;
    unsigned busyPollsRemaining = 0;

    bool command(uint32_t controller, const uint8_t *tx, uint8_t *rx, size_t size)
    {
        if (tx == nullptr || size == 0 || size > PageSize + 4) {
            ADD_FAILURE() << "Invalid SPI command length " << size;
            return false;
        }

        const uint8_t opcode = tx[0];
        const bool addressed = opcode == ReadData || opcode == ProgramPage || opcode == EraseSector;
        if (addressed && size < 4) {
            ADD_FAILURE() << "Truncated addressed SPI command";
            return false;
        }

        const uint32_t address = addressed ? (uint32_t(tx[1]) << 16) | (uint32_t(tx[2]) << 8) | tx[3] : 0;
        uint32_t amount = addressed ? uint32_t(size - 4) : 0;
        if (opcode == EraseSector) {
            amount = SectorSize;
        }
        commands.push_back({controller, opcode, address, amount, writeEnabled});

        // Return a bus error if a busy loop fails to yield. This keeps the
        // fixture finite even when the pending-status path is broken.
        if (commands.size() > 4096) {
            ADD_FAILURE() << "SPI operations exceeded the fixture limit";
            return false;
        }

        if (powerLost || controller != Spi3Base || opcode == failOpcode) {
            return false;
        }
        if (addressed && (address >= FlashSize || amount > FlashSize - address)) {
            return false;
        }

        switch (opcode) {
        case Identify:
            if (size < 4 || rx == nullptr) {
                return false;
            }
            std::copy(jedecId.begin(), jedecId.end(), rx + 1);
            return true;
        case ReleasePowerDown:
            return true;
        case ReadStatus:
            if (size != 2 || rx == nullptr) {
                return false;
            }
            rx[1] = (writeEnabled ? 2 : 0) | (keepBusy || busyPollsRemaining ? 1 : 0);
            if (busyPollsRemaining > 0) {
                --busyPollsRemaining;
            }
            return true;
        case WriteEnable:
            writeEnabled = !denyWriteEnable && !keepBusy && busyPollsRemaining == 0;
            return size == 1;
        case WriteDisable:
            writeEnabled = false;
            return size == 1;
        case ReadData:
            if (rx == nullptr || keepBusy || busyPollsRemaining > 0) {
                return false;
            }
            std::copy_n(contents.begin() + address, amount, rx + 4);
            if (corruptReadAddress >= address && corruptReadAddress - address < amount) {
                rx[4 + corruptReadAddress - address] ^= 1;
            }
            return true;
        case ProgramPage:
            if (!writeEnabled || keepBusy || busyPollsRemaining > 0 ||
                amount == 0 || amount > PageSize - address % PageSize) {
                return false;
            }
            writeEnabled = false;
            for (uint32_t i = 0; i < std::min(amount, cutProgramAfterBytes); ++i) {
                contents[address + i] &= tx[4 + i];
            }
            if (cutProgramAfterBytes != InvalidOffset) {
                powerLost = true;
                return false;
            }
            busyPollsRemaining = busyPollsAfterMutation;
            return true;
        case EraseSector:
            if (!writeEnabled || keepBusy || busyPollsRemaining > 0 || size != 4 || address % SectorSize != 0) {
                return false;
            }
            writeEnabled = false;
            std::fill_n(contents.begin() + address, SectorSize, 0xff);
            busyPollsRemaining = busyPollsAfterMutation;
            return true;
        default:
            ADD_FAILURE() << "Unexpected NOR opcode " << unsigned(opcode);
            return false;
        }
    }
};

class Phase10LoggerTest : public testing::Test {
protected:
    const phase10TestApi_t *api = nullptr;
    FakeNor nor;
    phase10FixtureConfig_t config{PartitionStart, PartitionEnd, 10000, 4, true};
    uint32_t nowUs = 0;
    std::vector<uint8_t> original;

    void SetUp() override
    {
        ariesLoggerSetArmed(false);
        api = ariesPhase10LoggerTestApi();
        ASSERT_NE(api, nullptr) << "Bind ariesPhase10LoggerTestApi to the production logger and SPI3 flash modules";
        ASSERT_TRUE(api->reset && api->queueFlash && api->service && api->startLog &&
            api->append && api->stopLog && api->logAt && api->readLog);
        std::fill_n(nor.contents.begin(), 250 * 1024, 0xa6);
        nor.contents[PartitionStart - 1] = 0x4b;
        nor.contents[PartitionEnd] = 0x85;
        nor.contents.back() = 0x3a;
        original = nor.contents;
    }

    phase10Result_e queue(phase10FlashOperation_e operation, uint32_t offset = 0,
        uint32_t length = 0, const uint8_t *input = nullptr, uint8_t *output = nullptr)
    {
        const phase10FlashRequest_t request{operation, offset, length, input, output};
        return api->queueFlash(&request);
    }

    phase10Result_e tick()
    {
        const size_t before = nor.commands.size();
        const phase10Result_e result = api->service(nowUs);
        EXPECT_LE(nor.commands.size() - before, config.transactionsPerService);
        nowUs += 20;
        return result;
    }

    phase10Result_e finish()
    {
        for (unsigned attempt = 0; attempt < 512; ++attempt) {
            const phase10Result_e result = tick();
            if (result != PHASE10_BUSY) {
                return result;
            }
        }
        ADD_FAILURE() << "Logger did not become idle or return an error";
        return PHASE10_BUSY;
    }

    void probe()
    {
        ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
        ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
        ASSERT_EQ(finish(), PHASE10_OK);
    }

    void expectProtected()
    {
        EXPECT_TRUE(std::equal(original.begin(), original.begin() + PartitionStart, nor.contents.begin()));
        EXPECT_TRUE(std::equal(original.begin() + PartitionEnd, original.end(), nor.contents.begin() + PartitionEnd));
        for (const Command &cmd : nor.commands) {
            EXPECT_EQ(cmd.controller, Spi3Base);
            EXPECT_NE(cmd.opcode, ChipErase);
            EXPECT_NE(cmd.opcode, AlternateChipErase);
            if (cmd.opcode == ReadData || cmd.opcode == ProgramPage || cmd.opcode == EraseSector) {
                EXPECT_GE(cmd.address, PartitionStart);
                EXPECT_LE(uint64_t(cmd.address) + cmd.size, PartitionEnd);
            }
            if (cmd.opcode == ProgramPage || cmd.opcode == EraseSector) {
                EXPECT_TRUE(cmd.writeEnabled);
            }
        }
    }

    void writeLog(const std::vector<uint8_t> &data)
    {
        ASSERT_EQ(api->startLog(), PHASE10_OK);
        ASSERT_EQ(api->append(data.data(), uint32_t(data.size())), PHASE10_OK);
        ASSERT_EQ(api->stopLog(), PHASE10_OK);
        ASSERT_EQ(finish(), PHASE10_OK);
    }

    void expectLogBytes(uint32_t id, uint32_t offset, const std::vector<uint8_t> &expected, uint32_t requested)
    {
        constexpr uint8_t sentinel = 0xde;
        std::vector<uint8_t> output(requested + 1, sentinel);
        uint32_t bytesRead = InvalidOffset;
        ASSERT_EQ(api->readLog(id, offset, output.data(), requested, &bytesRead), PHASE10_OK);
        ASSERT_EQ(finish(), PHASE10_OK);
        ASSERT_EQ(bytesRead, expected.size());
        ASSERT_LE(bytesRead, requested);
        EXPECT_TRUE(std::equal(expected.begin(), expected.end(), output.begin()));
        EXPECT_TRUE(std::all_of(output.begin() + bytesRead, output.end(), [](uint8_t byte) {
            return byte == sentinel;
        }));
    }
};

TEST_F(Phase10LoggerTest, ProbeSelectsSpi3AndUsesTheAt25sf161Id)
{
    ASSERT_NO_FATAL_FAILURE(probe());

    EXPECT_EQ(nor.count(Identify), 1U);
    EXPECT_EQ(nor.count(ProgramPage), 0U);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    expectProtected();
}

TEST_F(Phase10LoggerTest, InvalidOrIncompleteJedecIdLeavesStorageUnavailable)
{
    for (const auto &id : std::array<std::array<uint8_t, 3>, 3>{{{0, 0, 0}, {0xff, 0xff, 0xff}, {0x1f, 0x86, 0x02}}}) {
        SCOPED_TRACE(unsigned(id[2]));
        nor.jedecId = id;
        ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
        ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
        EXPECT_EQ(finish(), PHASE10_UNAVAILABLE);
        EXPECT_EQ(api->startLog(), PHASE10_UNAVAILABLE);
    }

    nor.failOpcode = Identify;
    ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
    EXPECT_EQ(finish(), PHASE10_IO_ERROR);
    EXPECT_NE(api->startLog(), PHASE10_OK);
    EXPECT_EQ(nor.count(ProgramPage), 0U);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    expectProtected();
}

TEST_F(Phase10LoggerTest, InvalidPartitionsFailBeforeAnySpiTraffic)
{
    const std::array<std::array<uint32_t, 2>, 5> bounds{{
        {0, SectorSize},
        {PartitionStart - 1, PartitionEnd},
        {PartitionEnd, PartitionEnd},
        {PartitionEnd, PartitionStart},
        {PartitionStart, FlashSize + 1},
    }};

    for (const auto &region : bounds) {
        SCOPED_TRACE(region[0]);
        config.partitionStart = region[0];
        config.partitionEnd = region[1];

        EXPECT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_INVALID);
        EXPECT_NE(api->startLog(), PHASE10_OK);
        EXPECT_TRUE(nor.commands.empty());
    }
}

TEST_F(Phase10LoggerTest, InvalidRangesAndNullBuffersCannotMutateFlash)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint32_t limit = PartitionEnd - PartitionStart;
    const std::array<uint8_t, 2> data{0x1a, 0xb4};
    std::array<uint8_t, 2> readback{0xd1, 0xd2};
    const auto before = readback;
    const size_t transfers = nor.commands.size();

    EXPECT_EQ(queue(PHASE10_PROGRAM, InvalidOffset, 1, data.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_PROGRAM, 1, InvalidOffset, data.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_PROGRAM, limit, 1, data.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_PROGRAM, limit - 1, 2, data.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_PROGRAM, 0, 1), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_READ, InvalidOffset, 1, nullptr, readback.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_READ, limit - 1, 2, nullptr, readback.data()), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_READ, 0, 1), PHASE10_INVALID);

    EXPECT_EQ(nor.commands.size(), transfers);
    EXPECT_EQ(readback, before);
    EXPECT_TRUE(nor.contents == original);
    expectProtected();
}

TEST_F(Phase10LoggerTest, EmptyRequestsIssueNoFlashCommands)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const size_t transfers = nor.commands.size();

    for (const auto operation : {PHASE10_PROGRAM, PHASE10_ERASE, PHASE10_READ}) {
        SCOPED_TRACE(operation);
        EXPECT_EQ(queue(operation), PHASE10_OK);
        EXPECT_EQ(finish(), PHASE10_OK);
    }

    EXPECT_EQ(nor.commands.size(), transfers);
    expectProtected();
}

TEST_F(Phase10LoggerTest, ProgramsSplitAtEveryPageBoundaryWithoutChangingNeighbors)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    std::array<uint8_t, PageSize + 1> data{};
    for (size_t i = 0; i < data.size(); ++i) {
        data[i] = uint8_t(i ^ 0xa7);
    }
    const uint32_t offsets[] = {0, 1, PageSize - 1};
    const uint32_t sizes[] = {1, PageSize - 1, PageSize, PageSize + 1};

    for (const uint32_t offset : offsets) {
        for (const uint32_t length : sizes) {
            SCOPED_TRACE(offset);
            SCOPED_TRACE(length);
            const uint32_t address = PartitionStart + offset;
            // Programs split at both 256 B NOR page boundaries and 128 B max SPI3 transfer size (RT1-01).
            uint32_t pageCount = 0U;
            for (uint32_t cur = address, rem = length; rem > 0U; ) {
                const uint32_t pageSpace = PageSize - (cur & (PageSize - 1U));
                const uint32_t chunk = std::min({rem, pageSpace, 128U});
                cur += chunk;
                rem -= chunk;
                pageCount++;
            }
            std::fill_n(nor.contents.begin() + PartitionStart, SectorSize, 0xff);
            const size_t initialPrograms = nor.count(ProgramPage);
            const size_t initialWriteEnables = nor.count(WriteEnable);

            ASSERT_EQ(queue(PHASE10_PROGRAM, offset, length, data.data()), PHASE10_OK);
            ASSERT_EQ(finish(), PHASE10_OK);

            EXPECT_EQ(nor.count(ProgramPage) - initialPrograms, pageCount);
            EXPECT_EQ(nor.count(WriteEnable) - initialWriteEnables, pageCount);
            EXPECT_TRUE(std::equal(data.begin(), data.begin() + length, nor.contents.begin() + address));
            if (offset > 0) {
                EXPECT_EQ(nor.contents[address - 1], 0xff);
            }
            EXPECT_EQ(nor.contents[address + length], 0xff);
        }
    }

    expectProtected();
}

TEST_F(Phase10LoggerTest, LastPartitionByteReadsAndWritesWithAdjacentBytesIntact)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint32_t offset = PartitionEnd - PartitionStart - 1;
    const uint8_t payload = 0x79;
    std::array<uint8_t, 2> output{0x31, 0x42};

    ASSERT_EQ(queue(PHASE10_PROGRAM, offset, 1, &payload), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_READ, offset, 1, nullptr, output.data()), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);

    EXPECT_EQ(output[0], payload);
    EXPECT_EQ(output[1], 0x42);
    expectProtected();
}

TEST_F(Phase10LoggerTest, SectorEraseRejectsUnalignedOrCrossPartitionRequests)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint32_t lastSector = PartitionEnd - PartitionStart - SectorSize;
    std::fill(nor.contents.begin() + PartitionStart, nor.contents.begin() + PartitionEnd, 0);

    EXPECT_EQ(queue(PHASE10_ERASE, 1, SectorSize), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_ERASE, 0, SectorSize - 1), PHASE10_INVALID);
    EXPECT_EQ(queue(PHASE10_ERASE, lastSector, 2 * SectorSize), PHASE10_INVALID);
    EXPECT_EQ(nor.count(EraseSector), 0U);

    ASSERT_EQ(queue(PHASE10_ERASE, 0, SectorSize), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_ERASE, lastSector, SectorSize), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);

    EXPECT_EQ(nor.count(EraseSector), 2U);
    EXPECT_TRUE(std::all_of(nor.contents.begin() + PartitionStart,
        nor.contents.begin() + PartitionStart + SectorSize, [](uint8_t byte) { return byte == 0xff; }));
    EXPECT_TRUE(std::all_of(nor.contents.begin() + PartitionStart + SectorSize,
        nor.contents.begin() + PartitionEnd - SectorSize, [](uint8_t byte) { return byte == 0; }));
    EXPECT_TRUE(std::all_of(nor.contents.begin() + PartitionEnd - SectorSize,
        nor.contents.begin() + PartitionEnd, [](uint8_t byte) { return byte == 0xff; }));
    expectProtected();
}

TEST_F(Phase10LoggerTest, WriteEnableDeniedPreventsBothMutatingCommands)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x52;
    nor.denyWriteEnable = true;

    ASSERT_EQ(queue(PHASE10_PROGRAM, 0, 1, &payload), PHASE10_OK);
    EXPECT_EQ(finish(), PHASE10_IO_ERROR);
    ASSERT_EQ(queue(PHASE10_ERASE, 0, SectorSize), PHASE10_OK);
    EXPECT_EQ(finish(), PHASE10_IO_ERROR);

    EXPECT_GE(nor.count(WriteEnable), 2U);
    EXPECT_EQ(nor.count(ProgramPage), 0U);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    EXPECT_EQ(nor.contents[PartitionStart], 0xff);
    expectProtected();
}

TEST_F(Phase10LoggerTest, ProgramReadbackMismatchIsReported)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x52;
    nor.corruptReadAddress = PartitionStart;

    ASSERT_EQ(queue(PHASE10_PROGRAM, 0, 1, &payload), PHASE10_OK);
    EXPECT_EQ(finish(), PHASE10_IO_ERROR);

    EXPECT_EQ(nor.count(ProgramPage), 1U);
    EXPECT_EQ(nor.contents[PartitionStart], payload);
    expectProtected();
}

TEST_F(Phase10LoggerTest, SpiFaultDuringProgramAllowsLaterRequest)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x5e;
    nor.failOpcode = ProgramPage;

    ASSERT_EQ(queue(PHASE10_PROGRAM, 5, 1, &payload), PHASE10_OK);
    EXPECT_EQ(finish(), PHASE10_IO_ERROR);
    EXPECT_EQ(nor.contents[PartitionStart + 5], 0xff);

    nor.failOpcode = 0;
    ASSERT_EQ(queue(PHASE10_PROGRAM, 5, 1, &payload), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    EXPECT_EQ(nor.contents[PartitionStart + 5], payload);
    expectProtected();
}

TEST_F(Phase10LoggerTest, BusyProgramYieldsAcrossClockWrapBeforeCompleting)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x65;
    nor.busyPollsAfterMutation = 7;
    nowUs = InvalidOffset - 15;

    ASSERT_EQ(queue(PHASE10_PROGRAM, 0, 1, &payload), PHASE10_OK);
    EXPECT_EQ(tick(), PHASE10_BUSY);
    EXPECT_EQ(queue(PHASE10_ERASE, 0, SectorSize), PHASE10_BUSY);
    ASSERT_EQ(finish(), PHASE10_OK);

    EXPECT_LT(nowUs, 500U);
    EXPECT_EQ(nor.count(ProgramPage), 1U);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    EXPECT_EQ(nor.contents[PartitionStart], payload);
    expectProtected();
}

TEST_F(Phase10LoggerTest, StuckNorTimesOutAcrossWrapAndRecoversWhenReady)
{
    config.timeoutUs = 100;
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x28;
    nowUs = InvalidOffset - 39;
    nor.keepBusy = true;

    ASSERT_EQ(queue(PHASE10_PROGRAM, 0, 1, &payload), PHASE10_OK);
    EXPECT_EQ(tick(), PHASE10_BUSY);
    EXPECT_EQ(tick(), PHASE10_BUSY);
    EXPECT_EQ(finish(), PHASE10_TIMEOUT);
    EXPECT_LT(nowUs, 200U);
    EXPECT_EQ(nor.count(ProgramPage), 0U);

    nor.keepBusy = false;
    ASSERT_EQ(queue(PHASE10_PROGRAM, 0, 1, &payload), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    EXPECT_EQ(nor.contents[PartitionStart], payload);
    expectProtected();
}

TEST_F(Phase10LoggerTest, EraseStaysPendingUntilTheNorReportsReady)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    std::fill_n(nor.contents.begin() + PartitionStart, SectorSize, 0);
    nor.busyPollsAfterMutation = 9;
    const size_t pollsBefore = nor.count(ReadStatus);

    ASSERT_EQ(queue(PHASE10_ERASE, 0, SectorSize), PHASE10_OK);
    EXPECT_EQ(tick(), PHASE10_BUSY);
    ASSERT_EQ(finish(), PHASE10_OK);

    EXPECT_EQ(nor.count(EraseSector), 1U);
    EXPECT_GE(nor.count(ReadStatus) - pollsBefore, 10U);
    EXPECT_TRUE(std::all_of(nor.contents.begin() + PartitionStart,
        nor.contents.begin() + PartitionStart + SectorSize, [](uint8_t byte) { return byte == 0xff; }));
    expectProtected();
}

TEST_F(Phase10LoggerTest, DisabledRecorderDoesNotProgramOrErase)
{
    config.recordingEnabled = false;
    ASSERT_NO_FATAL_FAILURE(probe());
    const uint8_t payload = 0x82;

    EXPECT_NE(api->startLog(), PHASE10_OK);
    EXPECT_NE(api->append(&payload, 1), PHASE10_OK);
    EXPECT_NE(api->stopLog(), PHASE10_BUSY);
    EXPECT_EQ(finish(), PHASE10_OK);

    EXPECT_EQ(nor.count(ProgramPage), 0U);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    expectProtected();
}

TEST_F(Phase10LoggerTest, BlankVolumeAndEmptyStopExposeNoPayload)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    phase10LogInfo_t info{};

    EXPECT_EQ(api->logAt(0, &info), PHASE10_UNAVAILABLE);
    const auto stopped = api->stopLog();
    EXPECT_TRUE(stopped == PHASE10_OK || stopped == PHASE10_INVALID);
    ASSERT_EQ(finish(), PHASE10_OK);
    EXPECT_EQ(api->logAt(0, &info), PHASE10_UNAVAILABLE);
    EXPECT_EQ(nor.count(ProgramPage), 0U);
    expectProtected();
}

TEST_F(Phase10LoggerTest, EnqueueOwnsBytesAndClosePublishesOneLog)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    std::array<uint8_t, 4> reusable{0xa5, 0, 0x7f, 0xff};
    const std::vector<uint8_t> expected(reusable.begin(), reusable.end());
    const size_t programs = nor.count(ProgramPage);

    ASSERT_EQ(api->startLog(), PHASE10_OK);
    EXPECT_NE(api->startLog(), PHASE10_OK);
    ASSERT_EQ(api->append(reusable.data(), reusable.size()), PHASE10_OK);
    EXPECT_EQ(nor.count(ProgramPage), programs);
    reusable.fill(0x22);

    ASSERT_EQ(api->stopLog(), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    phase10LogInfo_t info{};
    ASSERT_EQ(api->logAt(0, &info), PHASE10_OK);
    EXPECT_EQ(info.length, expected.size());
    const auto stopped = api->stopLog();
    EXPECT_TRUE(stopped == PHASE10_OK || stopped == PHASE10_INVALID);
    ASSERT_EQ(finish(), PHASE10_OK);
    phase10LogInfo_t next{};
    EXPECT_EQ(api->logAt(1, &next), PHASE10_UNAVAILABLE);
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 0, expected, expected.size()));
    expectProtected();
}

TEST_F(Phase10LoggerTest, CloseRemainsPendingUntilBusyFlashCanCommitTheLog)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> data{0xc6, 0, 0x54};
    nor.keepBusy = true;
    ASSERT_EQ(api->startLog(), PHASE10_OK);
    ASSERT_EQ(api->append(data.data(), data.size()), PHASE10_OK);
    ASSERT_EQ(api->stopLog(), PHASE10_OK);

    EXPECT_EQ(tick(), PHASE10_BUSY);
    EXPECT_EQ(tick(), PHASE10_BUSY);
    phase10LogInfo_t info{};
    EXPECT_EQ(api->logAt(0, &info), PHASE10_UNAVAILABLE);
    EXPECT_EQ(nor.count(ProgramPage), 0U);

    nor.keepBusy = false;
    ASSERT_EQ(finish(), PHASE10_OK);
    ASSERT_EQ(api->logAt(0, &info), PHASE10_OK);
    EXPECT_EQ(info.length, data.size());
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 0, data, data.size()));
    expectProtected();
}

TEST_F(Phase10LoggerTest, PartialReadsHonorCommittedLengthAndPreserveOutputCanary)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> data{0xf0, 1, 0, 3, 0xff, 5};
    ASSERT_NO_FATAL_FAILURE(writeLog(data));
    phase10LogInfo_t info{};
    ASSERT_EQ(api->logAt(0, &info), PHASE10_OK);

    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 0, data, data.size() + 3));
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 2, {0, 3}, 2));
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 5, {5}, 3));
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 6, {}, 3));

    uint8_t bytes[2] = {0x42, 0x86};
    uint32_t count = InvalidOffset;
    EXPECT_EQ(api->readLog(info.id, 7, bytes, sizeof(bytes), &count), PHASE10_INVALID);
    EXPECT_EQ(api->readLog(info.id, InvalidOffset, bytes, sizeof(bytes), &count), PHASE10_INVALID);
    EXPECT_EQ(api->readLog(info.id ^ 0x80000000U, 0, bytes, sizeof(bytes), &count), PHASE10_UNAVAILABLE);
    EXPECT_EQ(bytes[0], 0x42);
    EXPECT_EQ(bytes[1], 0x86);
    expectProtected();
}

TEST_F(Phase10LoggerTest, CompletedLogsSurviveRebootWithStableIds)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> first{0x10, 0x20, 0xff};
    const std::vector<uint8_t> second{0xa5, 0x5a};
    ASSERT_NO_FATAL_FAILURE(writeLog(first));
    ASSERT_NO_FATAL_FAILURE(writeLog(second));
    phase10LogInfo_t before[2]{};
    ASSERT_EQ(api->logAt(0, &before[0]), PHASE10_OK);
    ASSERT_EQ(api->logAt(1, &before[1]), PHASE10_OK);
    ASSERT_NE(before[0].id, before[1].id);
    ASSERT_NE(before[0].length, before[1].length);

    nor.powerCycle();
    nowUs = 0;
    ASSERT_NO_FATAL_FAILURE(probe());

    for (unsigned i = 0; i < 2; ++i) {
        phase10LogInfo_t after{};
        ASSERT_EQ(api->logAt(i, &after), PHASE10_OK);
        EXPECT_EQ(after.id, before[i].id);
        EXPECT_EQ(after.length, before[i].length);
        const auto &expected = after.length == first.size() ? first : second;
        ASSERT_NO_FATAL_FAILURE(expectLogBytes(after.id, 0, expected, expected.size()));
    }
    phase10LogInfo_t extra{};
    EXPECT_EQ(api->logAt(2, &extra), PHASE10_UNAVAILABLE);
    expectProtected();
}

TEST_F(Phase10LoggerTest, RecordsSpanningPagesExportInOrderAfterReboot)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    std::vector<uint8_t> expected;
    ASSERT_EQ(api->startLog(), PHASE10_OK);
    for (uint8_t index = 0; index < 20; ++index) {
        SCOPED_TRACE(unsigned(index));
        std::array<uint8_t, 16> record{};
        record.fill(uint8_t(index ^ 0xa5));
        record[1] = 0;
        record[2] = 0xff;
        ASSERT_EQ(api->append(record.data(), record.size()), PHASE10_OK);
        ASSERT_EQ(finish(), PHASE10_OK);
        expected.insert(expected.end(), record.begin(), record.end());
    }
    ASSERT_EQ(api->stopLog(), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);

    nor.powerCycle();
    nowUs = 0;
    ASSERT_NO_FATAL_FAILURE(probe());

    phase10LogInfo_t info{};
    ASSERT_EQ(api->logAt(0, &info), PHASE10_OK);
    EXPECT_EQ(info.length, expected.size());
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, 0, expected, expected.size()));
    const std::vector<uint8_t> crossing(expected.begin() + PageSize - 2, expected.begin() + PageSize + 2);
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(info.id, PageSize - 2, crossing, crossing.size()));
    expectProtected();
}

TEST_F(Phase10LoggerTest, TornFirstProgramOfNewSessionPreservesEarlierCommittedLog)
{
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> earlier{0x11, 0x22, 0x33};
    ASSERT_NO_FATAL_FAILURE(writeLog(earlier));
    phase10LogInfo_t saved{};
    ASSERT_EQ(api->logAt(0, &saved), PHASE10_OK);
    const auto retainedImage = nor.contents;
    const std::vector<uint8_t> interrupted(16, 0x47);

    for (const uint32_t cut : {0U, 1U}) {
        SCOPED_TRACE(cut);
        nor.contents = retainedImage;
        nor.powerCycle();
        ASSERT_NO_FATAL_FAILURE(probe());
        nor.cutProgramAfterBytes = cut;
        ASSERT_EQ(api->startLog(), PHASE10_OK);
        ASSERT_EQ(api->append(interrupted.data(), interrupted.size()), PHASE10_OK);
        ASSERT_EQ(api->stopLog(), PHASE10_OK);
        EXPECT_EQ(finish(), PHASE10_IO_ERROR);
        ASSERT_TRUE(nor.powerLost);

        nor.powerCycle();
        nowUs = 0;
        ASSERT_NO_FATAL_FAILURE(probe());
        phase10LogInfo_t recovered{};
        ASSERT_EQ(api->logAt(0, &recovered), PHASE10_OK);
        EXPECT_EQ(recovered.id, saved.id);
        EXPECT_EQ(recovered.length, earlier.size());
        ASSERT_NO_FATAL_FAILURE(expectLogBytes(recovered.id, 0, earlier, earlier.size()));

        phase10LogInfo_t incomplete{};
        if (api->logAt(1, &incomplete) == PHASE10_OK) {
            EXPECT_EQ(incomplete.length, 0U);
        }
        expectProtected();
    }
}

TEST_F(Phase10LoggerTest, AuditTel2_AnUncertainProgramCannotBeReusedByTheNextFlight)
{
    const std::vector<uint8_t> previous{0x11, 0x52, 0xe3};
    const std::vector<uint8_t> interrupted(25, 0x00);
    const std::vector<uint8_t> next(25, 0xff);
    for (const bool mismatch : {false, true}) {
        SCOPED_TRACE(mismatch ? "post-program readback mismatch" : "transport fails after writing a prefix");
        nor.contents = original;
        nor.powerCycle();
        ASSERT_NO_FATAL_FAILURE(probe());
        ASSERT_NO_FATAL_FAILURE(writeLog(previous));
        phase10LogInfo_t saved{};
        ASSERT_EQ(api->logAt(0, &saved), PHASE10_OK);
        const auto committed = nor.contents;
        const auto firstCommand = nor.commands.size();
        if (mismatch) {
            // The next program header starts immediately after the short committed log.
            nor.corruptReadAddress = PartitionStart + 2U * FrameHeaderSize + previous.size() + 4U;
        } else {
            nor.cutProgramAfterBytes = 20;
        }
        ASSERT_EQ(api->startLog(), PHASE10_OK);
        ASSERT_EQ(api->append(interrupted.data(), interrupted.size()), PHASE10_OK);
        ASSERT_EQ(api->stopLog(), PHASE10_OK);
        ASSERT_EQ(finish(), PHASE10_IO_ERROR);
        const auto attemptedProgram = std::find_if(nor.commands.begin() + firstCommand, nor.commands.end(),
            [](const Command &command) { return command.opcode == ProgramPage; });
        ASSERT_NE(attemptedProgram, nor.commands.end());
        const uint32_t dirtyAddress = attemptedProgram->address;
        const uint32_t dirtyLength = attemptedProgram->size;
        ASSERT_NE(nor.contents[dirtyAddress], 0xff);

        nor.powerCycle();  // Restore just the transport and chip. Keep logger RAM state.
        nor.corruptReadAddress = InvalidOffset;
        const auto restartCommand = nor.commands.size();
        const auto start = api->startLog();
        if (start == PHASE10_OK) {
            ASSERT_EQ(api->append(next.data(), next.size()), PHASE10_OK);
            ASSERT_EQ(api->stopLog(), PHASE10_OK);
            EXPECT_EQ(finish(), PHASE10_OK);
        } else {
            EXPECT_TRUE(start == PHASE10_BUSY || start == PHASE10_UNAVAILABLE);
        }
        for (auto cmd = nor.commands.begin() + restartCommand; cmd != nor.commands.end(); ++cmd) {
            if (cmd->opcode == ProgramPage) {
                EXPECT_GE(cmd->address, dirtyAddress + dirtyLength);
            }
        }
        EXPECT_TRUE(std::equal(committed.begin(), committed.begin() + dirtyAddress, nor.contents.begin()));

        ASSERT_NO_FATAL_FAILURE(probe());
        phase10LogInfo_t recovered{};
        ASSERT_EQ(api->logAt(0, &recovered), PHASE10_OK);
        EXPECT_EQ(recovered.id, saved.id);
        ASSERT_NO_FATAL_FAILURE(expectLogBytes(recovered.id, 0, previous, previous.size()));
        expectProtected();
    }
}

TEST_F(Phase10LoggerTest, AuditTel3_InterruptedEraseNeverAdvertisesAnErasedLog)
{
    for (const bool interruptWithArm : {false, true}) {
        SCOPED_TRACE(interruptWithArm ? "arming" : "lost SPI response");
        ariesLoggerSetArmed(false);
        nor.contents = original;
        nor.powerCycle();
        ASSERT_NO_FATAL_FAILURE(probe());
        ASSERT_NO_FATAL_FAILURE(writeLog({0x11, 0x22, 0x33}));
        phase10LogInfo_t saved{};
        ASSERT_EQ(api->logAt(0, &saved), PHASE10_OK);
        const auto eraseCount = nor.count(EraseSector);
        ASSERT_EQ(ariesLoggerEraseAllLogs(), ARIES_LOG_OK);
        ASSERT_EQ(tick(), PHASE10_BUSY);
        ASSERT_EQ(nor.count(EraseSector), eraseCount + 1);
        ASSERT_EQ(nor.contents[PartitionStart], 0xff);

        ariesLoggerSetArmed(interruptWithArm);
        if (!interruptWithArm) {
            nor.failOpcode = ReadStatus;
        }
        tick();
        phase10LogInfo_t info{};
        EXPECT_NE(api->logAt(0, &info), PHASE10_OK);
        std::array<uint8_t, 3> bytes{0xa5, 0xa5, 0xa5};
        uint32_t bytesRead = 0;
        EXPECT_NE(api->readLog(saved.id, 0, bytes.data(), bytes.size(), &bytesRead), PHASE10_OK);
        EXPECT_EQ(nor.count(EraseSector), eraseCount + 1);
        EXPECT_EQ(nor.contents[PartitionStart - 1], original[PartitionStart - 1]);
        nor.failOpcode = 0;
    }
    ariesLoggerSetArmed(false);
}

TEST_F(Phase10LoggerTest, AuditTel3_RebootAfterPartialEraseDoesNotTreatTheSuffixAsBlank)
{
    // Sectors erased so far precede programmed residue from an older session.
    const auto dirtySuffix = PartitionStart + SectorSize + PageSize + 17;
    nor.contents[dirtySuffix] = 0x36;
    ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);

    finish();

    EXPECT_FALSE(ariesLoggerIsStorageReady());
    EXPECT_NE(api->startLog(), PHASE10_OK);
    EXPECT_EQ(nor.contents[dirtySuffix], 0x36);
    EXPECT_EQ(nor.count(EraseSector), 0U);
    EXPECT_EQ(nor.count(ProgramPage), 0U);
    expectProtected();
}

// =============================================================================
// Runtime Concurrency Audit Batch 1 — RT1-01 (SPI3 Transfer Wire-Time Bound)
// =============================================================================

TEST_F(Phase10LoggerTest, AuditRt1_01_ArmedRecordingAndVerify_SingleSpiTransferFitsInGyroWindow)
{
    // Arrange: Probe empty partition, enter armed flight state, and prepare a
    // 600-byte payload spanning multiple 240-byte DATA frames and 256-byte NOR
    // page boundaries. At 12.5 MHz SPI3 clock (0.64 us/byte), an entire 125 us
    // 8 kHz gyro interval holds at most floor(125 / 0.64) = 195 wire bytes.
    constexpr size_t MaxWireBytesPer125Us = 195U;
    ASSERT_NO_FATAL_FAILURE(probe());
    std::vector<uint8_t> payload(600U);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37U + 0x5AU) & 0xFFU);
    }
    const size_t firstCmdIdx = nor.commands.size();

    // Act: Record and commit the full armed burst through the production writer.
    ariesLoggerSetArmed(true);
    ASSERT_EQ(api->startLog(), PHASE10_OK);
    ASSERT_EQ(api->append(payload.data(), static_cast<uint32_t>(payload.size())), PHASE10_OK);
    ASSERT_EQ(api->stopLog(), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);
    ariesLoggerSetArmed(false);

    // Assert: Every synchronous SPI3 command (program, verify readback, status,
    // WREN) stays within one 125 us gyro window on the wire, and reboot recovery
    // still returns the exact 600-byte payload without touching protected sectors.
    ASSERT_GT(nor.commands.size(), firstCmdIdx);
    for (size_t idx = firstCmdIdx; idx < nor.commands.size(); ++idx) {
        const Command &cmd = nor.commands[idx];
        const bool addressed = (cmd.opcode == ReadData || cmd.opcode == ProgramPage || cmd.opcode == EraseSector);
        const size_t wireBytes = addressed ? (4U + cmd.size) : cmd.size;
        EXPECT_LE(wireBytes, MaxWireBytesPer125Us)
            << "RT1-01: SPI3 cmd 0x" << std::hex << unsigned(cmd.opcode) << std::dec
            << " at idx " << idx << " transfers " << wireBytes << " bytes (~"
            << (wireBytes * 0.64) << " us @ 12.5 MHz), exceeding the 125 us gyro period";
    }

    nor.powerCycle();
    nowUs = 0;
    ASSERT_NO_FATAL_FAILURE(probe());
    phase10LogInfo_t recovered{};
    ASSERT_EQ(api->logAt(0, &recovered), PHASE10_OK);
    EXPECT_EQ(recovered.length, payload.size());
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(recovered.id, 0, payload, static_cast<uint32_t>(payload.size())));
    expectProtected();

    // Real-world flight consequence:
    // A 260-byte synchronous page program or verify readback takes 166.4 us on
    // the wire alone at 12.5 MHz, guaranteeing missed 125 us gyro releases and
    // distorting filter/PID timing whenever an armed flight logs a full frame.
}

// =============================================================================
// Runtime Concurrency Audit Batch 6 — RT6-01 (Erased Gap From Failed Program)
// =============================================================================

TEST_F(Phase10LoggerTest, AuditRt6_01_BootRecovery_RecoversCommittedLogsAcrossWriterCreatedErasedGap)
{
    // Arrange: Commit log #1, then fail session #2 before any bytes hit NOR
    // (cutProgramAfterBytes = 0). abortActiveWork() advances writeCursor past
    // the 41-byte uncertain extent, leaving an all-0xFF erased gap. Restore the
    // transport while retaining logger RAM state and commit log #3 after the gap.
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> firstPayload{0x11, 0x22, 0x33};
    ASSERT_NO_FATAL_FAILURE(writeLog(firstPayload));
    phase10LogInfo_t firstInfo{};
    ASSERT_EQ(api->logAt(0, &firstInfo), PHASE10_OK);

    const std::vector<uint8_t> failedPayload(25U, 0x47U);
    nor.cutProgramAfterBytes = 0U;
    ASSERT_EQ(api->startLog(), PHASE10_OK);
    ASSERT_EQ(api->append(failedPayload.data(), static_cast<uint32_t>(failedPayload.size())), PHASE10_OK);
    ASSERT_EQ(api->stopLog(), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_IO_ERROR);

    nor.powerCycle(); // Transport recovers; logger RAM keeps advanced writeCursor
    const std::vector<uint8_t> thirdPayload{0x91, 0x92, 0x93, 0x94};
    ASSERT_NO_FATAL_FAILURE(writeLog(thirdPayload));
    phase10LogInfo_t thirdInfo{};
    ASSERT_EQ(api->logAt(1, &thirdInfo), PHASE10_OK);
    ASSERT_EQ(ariesLoggerLogCount(), 2U);

    // Act: Simulate reboot and run full partition recovery scan.
    nor.powerCycle();
    nowUs = 0;
    ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
    const phase10Result_e probeRes = finish();

    // Assert: Boot recovery must accept a wholly erased gap followed by valid
    // committed frames instead of discarding every earlier and later flight log.
    EXPECT_EQ(probeRes, PHASE10_OK)
        << "RT6-01: Boot recovery rejected an erased gap created by its own uncertain-write cursor advance";
    EXPECT_TRUE(ariesLoggerIsStorageReady());
    EXPECT_EQ(ariesLoggerLogCount(), 2U);

    phase10LogInfo_t recovered0{}, recovered1{};
    ASSERT_EQ(api->logAt(0, &recovered0), PHASE10_OK);
    EXPECT_EQ(recovered0.id, firstInfo.id);
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(recovered0.id, 0, firstPayload, static_cast<uint32_t>(firstPayload.size())));

    ASSERT_EQ(api->logAt(1, &recovered1), PHASE10_OK);
    EXPECT_EQ(recovered1.id, thirdInfo.id);
    ASSERT_NO_FATAL_FAILURE(expectLogBytes(recovered1.id, 0, thirdPayload, static_cast<uint32_t>(thirdPayload.size())));
    expectProtected();

    // Real-world flight consequence:
    // One failed SPI page program followed by a later valid flight turns the next
    // reboot into ARIES_LOG_IO_ERROR and hides all previously committed flights.
}

TEST_F(Phase10LoggerTest, Regression_SkipTornPageFollowedByValidFrame_FailsClosed)
{
    // Arrange: Write a valid log at Page 1 (0x080100) and corrupt Page 0 (0x080000)
    // so PROBE_STEP_SCAN_HDR enters PROBE_STEP_SKIP_TORN_PAGE.
    ASSERT_NO_FATAL_FAILURE(probe());
    const std::vector<uint8_t> laterPayload{0xAA, 0xBB, 0xCC};
    ASSERT_NO_FATAL_FAILURE(writeLog(laterPayload));

    std::vector<uint8_t> image = nor.contents;
    // Move the valid log from PartitionStart to PartitionStart + PageSize * 2,
    // place torn bytes at PartitionStart, and leave PartitionStart + PageSize erased.
    for (uint32_t i = 0; i < 64U; i++) {
        image[PartitionStart + PageSize * 2U + i] = image[PartitionStart + i];
        image[PartitionStart + i] = 0xFFU;
    }
    image[PartitionStart] = 0x13U;
    image[PartitionStart + 1U] = 0x37U;
    nor.contents = image;
    nor.powerCycle();

    // Act: Reboot recovery encounters torn page -> erased page -> valid older frame.
    nowUs = 0;
    ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
    const phase10Result_e probeRes = finish();

    // Assert: Must fail closed instead of resyncing across a torn page.
    EXPECT_EQ(probeRes, PHASE10_IO_ERROR);
    EXPECT_FALSE(ariesLoggerIsStorageReady());
    EXPECT_EQ(ariesLoggerLogCount(), 0U);
}

TEST_F(Phase10LoggerTest, Regression_DisarmedBlankProbe_Uses256ByteChunks)
{
    // Arrange & Act: Probe blank partition while disarmed.
    nowUs = 0;
    ASSERT_EQ(api->reset(&config, FakeNor::transfer, &nor), PHASE10_OK);
    ASSERT_EQ(queue(PHASE10_PROBE), PHASE10_OK);
    ASSERT_EQ(finish(), PHASE10_OK);

    // Assert: Disarmed blank-tail verification uses 256-byte reads for fast boot.
    bool saw256ByteRead = false;
    for (const Command &cmd : nor.commands) {
        if (cmd.opcode == ReadData && cmd.size == PageSize) {
            saw256ByteRead = true;
            break;
        }
    }
    EXPECT_TRUE(saw256ByteRead);
}

} // namespace
