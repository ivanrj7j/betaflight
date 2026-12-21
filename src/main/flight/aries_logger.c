/*
 * This file is part of Betaflight.
 *
 * Asynchronous SPI3 NOR Flash Driver & Power-Loss-Safe Binary Flight Logger
 * for C-DAC ARIES v3.0 (AT25SF161 U5 @ 0x10200200).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "common/crc.h"
#include "common/maths.h"
#include "common/utils.h"
#include "flight/aries_logger.h"

#if defined(ARIES)
#include "drivers/time.h"
#define ARIES_LOG_DISPATCH_CLOCK_US(fallbackUs) ((void)(fallbackUs), micros())
#else
#define ARIES_LOG_DISPATCH_CLOCK_US(fallbackUs) (fallbackUs)
#endif

#define ARIES_LOG_DISPATCH_BUDGET_US          100U
#define ARIES_LOG_DISARMED_DISPATCH_BUDGET_US 500U
#define ARIES_LOG_GYRO_WINDOW_US              125U
#define ARIES_LOG_MAX_SPI_DATA_BYTES          128U // 4B cmd+addr + 128B data = 132B (84.48 us @ 12.5 MHz)

#if defined(USE_ARIES_SPI3_LOGGER) || defined(UNIT_TEST)

#define SPI3_CMD_RDID             0x9FU
#define SPI3_CMD_RDSR             0x05U
#define SPI3_CMD_WREN             0x06U
#define SPI3_CMD_READ             0x03U
#define SPI3_CMD_PAGE_PROGRAM     0x02U
#define SPI3_CMD_SECTOR_ERASE_4K  0x20U

#define SPI3_SR_WIP               0x01U
#define SPI3_SR_WEL               0x02U

#define AT25SF161_JEDEC_MFR       0x1FU
#define AT25SF161_JEDEC_DEV_HI    0x86U
#define AT25SF161_JEDEC_DEV_LO    0x01U

#define ARIES_LOG_FRAME_MAGIC     0x41524C47UL // "ARLG"
#define ARIES_LOG_TYPE_DATA       1U
#define ARIES_LOG_TYPE_COMMIT     2U
#define ARIES_LOG_HDR_SIZE        16U
#define ARIES_LOG_COMMIT_PAYLOAD  4U
#define ARIES_LOG_COMMIT_SIZE     (ARIES_LOG_HDR_SIZE + ARIES_LOG_COMMIT_PAYLOAD)
#define ARIES_LOG_MAX_CHUNK_DATA  240U
#define ARIES_LOG_MAX_FRAME_BYTES (ARIES_LOG_HDR_SIZE + ARIES_LOG_MAX_CHUNK_DATA)
#define ARIES_LOG_MAX_LOGS        32U
#define ARIES_LOG_RING_SIZE       1024U
#define ARIES_LOG_RING_MASK       (ARIES_LOG_RING_SIZE - 1U)

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t logId;
    uint16_t payloadLen;
    uint8_t  frameType;
    uint8_t  flags;
    uint16_t crc16;
    uint16_t hash16;
} ariesLogFrameHeader_t;

typedef struct {
    uint32_t id;
    uint32_t startAddr;
    uint32_t endAddr;
    uint32_t payloadBytes;
} ariesLogEntry_t;

typedef enum {
    FLASH_STEP_IDLE = 0,
    FLASH_STEP_READ_CHUNK,
    FLASH_STEP_WAIT_PRE_READY,
    FLASH_STEP_ISSUE_WREN,
    FLASH_STEP_VERIFY_WEL,
    FLASH_STEP_ISSUE_MUTATION,
    FLASH_STEP_WAIT_POST_READY,
    FLASH_STEP_VERIFY_READBACK,
} flashSubStep_e;

typedef enum {
    PROBE_STEP_NONE = 0,
    PROBE_STEP_RDID,
    PROBE_STEP_SCAN_HDR,
    PROBE_STEP_SCAN_PAYLOAD,
    PROBE_STEP_SKIP_TORN_PAGE,
    PROBE_STEP_VERIFY_ERASED_TAIL,
} probeSubStep_e;

typedef enum {
    READ_LOG_NONE = 0,
    READ_LOG_HDR,
    READ_LOG_DATA,
} readLogSubStep_e;

typedef struct {
    ariesLoggerConfig_t config;
    ariesSpiTransferFn transfer;
    void *transferContext;
    bool configValid;
    bool storageReady;
    bool storageFull;
    bool armed;
    bool probeFailed;
    bool pendingStartOnArm;

    // Low-level flash operation state (used by explicit queueFlash OR writer/erase)
    bool flashBusy;
    bool flashZeroLengthNoop;
    bool flashOwnedByUser;
    ariesFlashOperation_e flashOp;
    flashSubStep_e flashStep;
    uint32_t flashAddr;
    uint32_t flashRemaining;
    uint32_t flashChunkAddr;
    uint32_t flashChunkLen;
    const uint8_t *flashTxPtr;
    uint8_t *flashRxPtr;
    bool opStartValid;
    uint32_t opStartUs;

    // Probe and partition recovery scan state
    probeSubStep_e probeStep;
    bool probeGapStrict;
    bool probeFromTornPage;
    uint32_t scanAddr;
    uint32_t probeCandidateCursor;
    uint32_t writeCursor;
    bool pendingLogValid;
    uint32_t pendingLogId;
    uint32_t pendingStartAddr;
    uint32_t pendingPayloadBytes;
    ariesLogFrameHeader_t scanHdr;
    uint32_t scanPayloadRem;
    uint32_t scanPayloadAddr;
    uint16_t scanCrc16;
    uint32_t scanFnv;
    uint32_t scanCommitBytes;

    // Full-partition erase state (disarmed LOG_ERASE)
    bool eraseAllActive;
    uint32_t eraseAllAddr;

    // Committed log directory
    ariesLogEntry_t logs[ARIES_LOG_MAX_LOGS];
    unsigned logCount;
    uint32_t nextLogId;

    // Active recording session + staging ring buffer
    bool sessionOpen;
    bool sessionClosing;
    bool sessionFailed;
    bool writerBusy;
    bool writerCommitting;
    bool writerUncertainPending;
    uint32_t writerUncertainEnd;
    uint32_t sessionId;
    uint32_t sessionStartAddr;
    uint32_t sessionPayloadBytes;
    uint32_t writerChunkLen;
    uint32_t droppedRecords;
    uint8_t ring[ARIES_LOG_RING_SIZE];
    uint16_t ringHead;
    uint16_t ringTail;
    uint8_t frameScratch[ARIES_LOG_MAX_FRAME_BYTES];

    // Async readLog state
    bool readLogBusy;
    readLogSubStep_e readLogStep;
    uint32_t readLogEntryStart;
    uint32_t readLogEntryEnd;
    uint32_t readLogId;
    uint32_t readLogTargetOffset;
    uint32_t readLogRequested;
    uint32_t readLogDone;
    uint32_t readLogCurPayloadOffset;
    uint32_t readLogScanAddr;
    uint32_t readLogChunkEndAddr;
    uint32_t readLogChunkRemain;
    uint8_t *readLogOutput;
    uint32_t *readLogBytesOut;

    // Bounded sequential continuation cursor across contiguous readLog chunks (TEL-8)
    bool readCursorValid;
    uint32_t readCursorLogId;
    uint32_t readCursorEntryStart;
    uint32_t readCursorEntryEnd;
    uint32_t readCursorOffset;
    readLogSubStep_e readCursorStep;
    uint32_t readCursorScanAddr;
    uint32_t readCursorChunkEndAddr;
    uint32_t readCursorChunkRemain;
    uint32_t readCursorCurPayloadOffset;

    // Single command TX/RX scratch buffers (max 4B cmd + 256B data = 260B)
    uint8_t spiTx[4U + ARIES_FLASH_PAGE_SIZE];
    uint8_t spiRx[4U + ARIES_FLASH_PAGE_SIZE];

    // Service-call wall-clock dispatch budget tracking (DRV-8)
    bool dispatchBudgetActive;
    uint32_t dispatchStartUs;
} ariesLoggerState_t;

static ariesLoggerState_t s_log;

static inline bool loggerIsDisarmedProbe(void)
{
    return !s_log.armed && !s_log.sessionOpen && !s_log.sessionClosing &&
           s_log.flashBusy && s_log.flashOp == ARIES_FLASH_OP_PROBE && s_log.flashOwnedByUser;
}

static bool loggerDispatchBudgetAvailable(uint32_t txBudget)
{
    if (txBudget == 0U) {
        return false;
    }
    if (s_log.dispatchBudgetActive) {
        const uint32_t budgetUs = loggerIsDisarmedProbe()
            ? ARIES_LOG_DISARMED_DISPATCH_BUDGET_US
            : ARIES_LOG_DISPATCH_BUDGET_US;
        const uint32_t elapsedUs =
            (uint32_t)(ARIES_LOG_DISPATCH_CLOCK_US(s_log.dispatchStartUs) - s_log.dispatchStartUs);
        if (elapsedUs >= budgetUs) {
            return false;
        }
    }
    return true;
}

static bool loggerCanStartTransfer(uint32_t txBudget, size_t wireBytes)
{
    if (!loggerDispatchBudgetAvailable(txBudget)) {
        return false;
    }
    if (s_log.dispatchBudgetActive && !loggerIsDisarmedProbe()) {
        const uint32_t elapsedUs =
            (uint32_t)(ARIES_LOG_DISPATCH_CLOCK_US(s_log.dispatchStartUs) - s_log.dispatchStartUs);
        // ceil(wireBytes * 0.64 us) at 12.5 MHz SPI3 clock (integer arithmetic, zero float)
        const uint32_t estWireUs = (uint32_t)((wireBytes * 64U + 99U) / 100U);
        if ((elapsedUs + estWireUs) > ARIES_LOG_GYRO_WINDOW_US) {
            return false;
        }
    }
    return true;
}

static inline uint32_t ringUsed(void)
{
    return (uint32_t)((s_log.ringHead - s_log.ringTail) & ARIES_LOG_RING_MASK);
}

static inline uint32_t ringFree(void)
{
    return (ARIES_LOG_RING_SIZE - 1U) - ringUsed();
}

static void encodeAddressCmd(uint8_t *buf, uint8_t opcode, uint32_t physAddr)
{
    buf[0] = opcode;
    buf[1] = (uint8_t)((physAddr >> 16) & 0xFFU);
    buf[2] = (uint8_t)((physAddr >> 8) & 0xFFU);
    buf[3] = (uint8_t)(physAddr & 0xFFU);
}

static void computeFrameIntegrity(ariesLogFrameHeader_t *hdr, const uint8_t *payload, uint32_t payloadLen)
{
    uint16_t crc = crc16_ccitt_update(0xFFFFU, hdr, offsetof(ariesLogFrameHeader_t, crc16));
    uint32_t fnv = fnv_update(FNV_OFFSET_BASIS, hdr, offsetof(ariesLogFrameHeader_t, crc16));
    if (payloadLen > 0U && payload != NULL) {
        crc = crc16_ccitt_update(crc, payload, payloadLen);
        fnv = fnv_update(fnv, payload, payloadLen);
    }
    hdr->crc16 = crc;
    hdr->hash16 = (uint16_t)((fnv ^ (fnv >> 16)) & 0xFFFFU);
}

static bool bytesAllErased(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (buf[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

static void clearPendingTiming(void)
{
    s_log.opStartValid = false;
    s_log.opStartUs = 0U;
}

static void invalidateReadCursor(void)
{
    s_log.readCursorValid = false;
    s_log.readCursorLogId = 0U;
    s_log.readCursorEntryStart = 0U;
    s_log.readCursorEntryEnd = 0U;
    s_log.readCursorOffset = 0U;
    s_log.readCursorStep = READ_LOG_NONE;
    s_log.readCursorScanAddr = 0U;
    s_log.readCursorChunkEndAddr = 0U;
    s_log.readCursorChunkRemain = 0U;
    s_log.readCursorCurPayloadOffset = 0U;
}

static void finishEraseAll(void)
{
    s_log.eraseAllActive = false;
    s_log.storageReady = true;
    s_log.probeFailed = false;
    s_log.logCount = 0U;
    s_log.nextLogId = 1U;
    s_log.writeCursor = s_log.config.partitionStart;
    s_log.writerUncertainPending = false;
    s_log.writerUncertainEnd = s_log.writeCursor;
    s_log.storageFull = false;
    s_log.pendingLogValid = false;
    invalidateReadCursor();
    clearPendingTiming();
}

static void abortActiveWork(void)
{
    const bool wasProbing = (s_log.flashOp == ARIES_FLASH_OP_PROBE && s_log.flashOwnedByUser && s_log.flashBusy);
    const bool wasErasingAll = s_log.eraseAllActive;
    const bool wasReading = s_log.readLogBusy;

    s_log.flashBusy = false;
    s_log.flashZeroLengthNoop = false;
    s_log.flashOwnedByUser = false;
    s_log.flashStep = FLASH_STEP_IDLE;
    s_log.probeStep = PROBE_STEP_NONE;
    s_log.readLogBusy = false;
    s_log.readLogStep = READ_LOG_NONE;
    s_log.eraseAllActive = false;

    if (wasProbing || wasErasingAll) {
        s_log.storageReady = false;
        s_log.logCount = 0U;
        s_log.pendingLogValid = false;
        if (wasProbing) {
            s_log.probeFailed = true;
        }
        invalidateReadCursor();
    }

    if (wasReading) {
        invalidateReadCursor();
    }

    if (s_log.writerBusy || s_log.sessionClosing) {
        if (s_log.writerUncertainPending && s_log.writerUncertainEnd > s_log.writeCursor) {
            s_log.writeCursor = s_log.writerUncertainEnd;
            s_log.storageFull = (s_log.writeCursor + ARIES_LOG_COMMIT_SIZE + ARIES_LOG_HDR_SIZE >= s_log.config.partitionEnd);
        }
        s_log.writerUncertainPending = false;
        s_log.writerBusy = false;
        s_log.writerCommitting = false;
        s_log.sessionClosing = false;
        s_log.sessionOpen = false;
        s_log.sessionFailed = true;
        s_log.ringHead = 0U;
        s_log.ringTail = 0U;
    }

    clearPendingTiming();
}

static bool spiXfer(uint32_t *txBudget, const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (*txBudget == 0U || s_log.transfer == NULL) {
        return false;
    }
    (*txBudget)--;
    return s_log.transfer(s_log.transferContext, ARIES_SPI3_CONTROLLER_BASE, tx, rx, len);
}

static bool isValidPartition(const ariesLoggerConfig_t *cfg)
{
    if (cfg == NULL || cfg->timeoutUs == 0U || cfg->transactionsPerService == 0U) {
        return false;
    }
    if (cfg->partitionStart < ARIES_FLASH_PARTITION_FLOOR) {
        return false;
    }
    if (cfg->partitionEnd <= cfg->partitionStart || cfg->partitionEnd > ARIES_FLASH_TOTAL_SIZE) {
        return false;
    }
    if ((cfg->partitionStart & (ARIES_FLASH_SECTOR_SIZE - 1U)) != 0U ||
        (cfg->partitionEnd & (ARIES_FLASH_SECTOR_SIZE - 1U)) != 0U) {
        return false;
    }
    return true;
}

static ariesLogResult_e validateUserFlashRequest(const ariesFlashRequest_t *req, uint32_t partSize)
{
    if (!s_log.configValid || req == NULL) {
        return ARIES_LOG_INVALID;
    }

    if (req->operation == ARIES_FLASH_OP_PROBE) {
        return ARIES_LOG_OK;
    }

    if (req->offset > partSize || req->length > (partSize - req->offset)) {
        return ARIES_LOG_INVALID;
    }

    if (req->length == 0U) {
        return ARIES_LOG_OK;
    }

    if (req->operation == ARIES_FLASH_OP_READ && req->output == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (req->operation == ARIES_FLASH_OP_PROGRAM && req->input == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (req->operation == ARIES_FLASH_OP_ERASE) {
        if ((req->offset & (ARIES_FLASH_SECTOR_SIZE - 1U)) != 0U ||
            (req->length & (ARIES_FLASH_SECTOR_SIZE - 1U)) != 0U) {
            return ARIES_LOG_INVALID;
        }
    }

    return ARIES_LOG_OK;
}

static void startLowLevelFlashJob(ariesFlashOperation_e op, uint32_t physAddr, uint32_t length,
    const uint8_t *txData, uint8_t *rxData, bool userOwned)
{
    s_log.flashBusy = true;
    s_log.flashZeroLengthNoop = (length == 0U && op != ARIES_FLASH_OP_PROBE);
    s_log.flashOwnedByUser = userOwned;
    s_log.flashOp = op;
    s_log.flashAddr = physAddr;
    s_log.flashRemaining = length;
    s_log.flashTxPtr = txData;
    s_log.flashRxPtr = rxData;
    s_log.opStartValid = false;

    if (s_log.flashZeroLengthNoop) {
        s_log.flashStep = FLASH_STEP_IDLE;
    } else if (op == ARIES_FLASH_OP_READ) {
        s_log.flashStep = FLASH_STEP_READ_CHUNK;
    } else if (op == ARIES_FLASH_OP_PROGRAM || op == ARIES_FLASH_OP_ERASE) {
        s_log.flashStep = FLASH_STEP_WAIT_PRE_READY;
    } else {
        s_log.flashStep = FLASH_STEP_IDLE;
    }
}

ariesLogResult_e ariesLoggerReset(const ariesLoggerConfig_t *config, ariesSpiTransferFn transfer, void *context)
{
    const bool prevArmed = s_log.armed;
    memset(&s_log, 0, sizeof(s_log));
    s_log.armed = prevArmed;
    s_log.nextLogId = 1U;

    if (transfer == NULL || !isValidPartition(config)) {
        return ARIES_LOG_INVALID;
    }

    s_log.config = *config;
    s_log.transfer = transfer;
    s_log.transferContext = context;
    s_log.configValid = true;
    s_log.writeCursor = config->partitionStart;
    return ARIES_LOG_OK;
}

ariesLogResult_e ariesLoggerQueueFlash(const ariesFlashRequest_t *request)
{
    if (!s_log.configValid || request == NULL) {
        return ARIES_LOG_INVALID;
    }

    const uint32_t partSize = s_log.config.partitionEnd - s_log.config.partitionStart;
    const ariesLogResult_e valid = validateUserFlashRequest(request, partSize);
    if (valid != ARIES_LOG_OK) {
        return valid;
    }

    if (ariesLoggerIsBusy()) {
        return ARIES_LOG_BUSY;
    }

    if (request->operation != ARIES_FLASH_OP_PROBE && request->length > 0U && !s_log.storageReady) {
        return ARIES_LOG_UNAVAILABLE;
    }

    if (request->operation == ARIES_FLASH_OP_PROBE) {
        s_log.storageReady = false;
        s_log.probeFailed = false;
        s_log.storageFull = false;
        s_log.logCount = 0U;
        s_log.nextLogId = 1U;
        s_log.pendingLogValid = false;
        s_log.writerUncertainPending = false;
        invalidateReadCursor();
        s_log.flashBusy = true;
        s_log.flashOwnedByUser = true;
        s_log.flashOp = ARIES_FLASH_OP_PROBE;
        s_log.probeStep = PROBE_STEP_RDID;
        s_log.opStartValid = false;
        return ARIES_LOG_OK;
    }

    if (request->length > 0U) {
        invalidateReadCursor();
    }

    startLowLevelFlashJob(request->operation,
        s_log.config.partitionStart + request->offset,
        request->length,
        request->input,
        request->output,
        true);
    return ARIES_LOG_OK;
}

static ariesLogResult_e stepLowLevelFlash(uint32_t *txBudget)
{
    while (loggerDispatchBudgetAvailable(*txBudget)) {
        switch (s_log.flashStep) {
        case FLASH_STEP_IDLE:
            s_log.flashBusy = false;
            return ARIES_LOG_OK;

        case FLASH_STEP_READ_CHUNK: {
            const uint32_t chunk = MIN(s_log.flashRemaining, ARIES_LOG_MAX_SPI_DATA_BYTES);
            if (!loggerCanStartTransfer(*txBudget, 4U + chunk)) {
                return ARIES_LOG_BUSY;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.flashAddr);
            memset(s_log.spiTx + 4U, 0xFF, chunk);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + chunk)) {
                return ARIES_LOG_IO_ERROR;
            }
            memcpy(s_log.flashRxPtr, s_log.spiRx + 4U, chunk);
            s_log.flashAddr += chunk;
            s_log.flashRxPtr += chunk;
            s_log.flashRemaining -= chunk;
            if (s_log.flashRemaining == 0U) {
                s_log.flashBusy = false;
                s_log.flashStep = FLASH_STEP_IDLE;
                return ARIES_LOG_OK;
            }
            break;
        }

        case FLASH_STEP_WAIT_PRE_READY: {
            s_log.spiTx[0] = SPI3_CMD_RDSR;
            s_log.spiTx[1] = 0x00U;
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 2U)) {
                return ARIES_LOG_IO_ERROR;
            }
            if ((s_log.spiRx[1] & SPI3_SR_WIP) != 0U) {
                return ARIES_LOG_BUSY; // Yield so loop stays non-blocking while NOR is busy
            }
            s_log.flashStep = FLASH_STEP_ISSUE_WREN;
            break;
        }

        case FLASH_STEP_ISSUE_WREN: {
            s_log.spiTx[0] = SPI3_CMD_WREN;
            if (!spiXfer(txBudget, s_log.spiTx, NULL, 1U)) {
                return ARIES_LOG_IO_ERROR;
            }
            s_log.flashStep = FLASH_STEP_VERIFY_WEL;
            break;
        }

        case FLASH_STEP_VERIFY_WEL: {
            s_log.spiTx[0] = SPI3_CMD_RDSR;
            s_log.spiTx[1] = 0x00U;
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 2U)) {
                return ARIES_LOG_IO_ERROR;
            }
            if ((s_log.spiRx[1] & SPI3_SR_WIP) != 0U) {
                return ARIES_LOG_BUSY;
            }
            if ((s_log.spiRx[1] & SPI3_SR_WEL) == 0U) {
                return ARIES_LOG_IO_ERROR;
            }
            s_log.flashStep = FLASH_STEP_ISSUE_MUTATION;
            break;
        }

        case FLASH_STEP_ISSUE_MUTATION:
            if (s_log.flashOp == ARIES_FLASH_OP_ERASE) {
                if (s_log.armed && !s_log.flashOwnedByUser) {
                    return ARIES_LOG_IO_ERROR;
                }
                if (!loggerCanStartTransfer(*txBudget, 4U)) {
                    return ARIES_LOG_BUSY;
                }
                encodeAddressCmd(s_log.spiTx, SPI3_CMD_SECTOR_ERASE_4K, s_log.flashAddr);
                if (!spiXfer(txBudget, s_log.spiTx, NULL, 4U)) {
                    return ARIES_LOG_IO_ERROR;
                }
                s_log.flashChunkAddr = s_log.flashAddr;
                s_log.flashChunkLen = ARIES_FLASH_SECTOR_SIZE;
            } else {
                const uint32_t pageSpace = ARIES_FLASH_PAGE_SIZE - (s_log.flashAddr & (ARIES_FLASH_PAGE_SIZE - 1U));
                const uint32_t chunk = MIN(MIN(s_log.flashRemaining, pageSpace), ARIES_LOG_MAX_SPI_DATA_BYTES);
                if (!loggerCanStartTransfer(*txBudget, 4U + chunk)) {
                    return ARIES_LOG_BUSY;
                }
                if (!s_log.flashOwnedByUser) {
                    const uint32_t endAddr = s_log.flashAddr + chunk;
                    s_log.writerUncertainPending = true;
                    if (endAddr > s_log.writerUncertainEnd) {
                        s_log.writerUncertainEnd = endAddr;
                    }
                }
                s_log.flashChunkAddr = s_log.flashAddr;
                s_log.flashChunkLen = chunk;
                encodeAddressCmd(s_log.spiTx, SPI3_CMD_PAGE_PROGRAM, s_log.flashAddr);
                memcpy(s_log.spiTx + 4U, s_log.flashTxPtr, chunk);
                if (!spiXfer(txBudget, s_log.spiTx, NULL, 4U + chunk)) {
                    return ARIES_LOG_IO_ERROR;
                }
            }
            s_log.flashStep = FLASH_STEP_WAIT_POST_READY;
            break;

        case FLASH_STEP_WAIT_POST_READY: {
            s_log.spiTx[0] = SPI3_CMD_RDSR;
            s_log.spiTx[1] = 0x00U;
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 2U)) {
                return ARIES_LOG_IO_ERROR;
            }
            if ((s_log.spiRx[1] & SPI3_SR_WIP) != 0U) {
                return ARIES_LOG_BUSY;
            }
            if (s_log.flashOp == ARIES_FLASH_OP_ERASE) {
                s_log.flashAddr += ARIES_FLASH_SECTOR_SIZE;
                s_log.flashRemaining -= ARIES_FLASH_SECTOR_SIZE;
                if (s_log.flashRemaining == 0U) {
                    s_log.flashBusy = false;
                    s_log.flashStep = FLASH_STEP_IDLE;
                    return ARIES_LOG_OK;
                }
                s_log.flashStep = FLASH_STEP_WAIT_PRE_READY;
            } else {
                s_log.flashStep = FLASH_STEP_VERIFY_READBACK;
            }
            break;
        }

        case FLASH_STEP_VERIFY_READBACK: {
            if (!loggerCanStartTransfer(*txBudget, 4U + s_log.flashChunkLen)) {
                return ARIES_LOG_BUSY;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.flashChunkAddr);
            memset(s_log.spiTx + 4U, 0xFF, s_log.flashChunkLen);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + s_log.flashChunkLen)) {
                return ARIES_LOG_IO_ERROR;
            }
            if (memcmp(s_log.spiRx + 4U, s_log.flashTxPtr, s_log.flashChunkLen) != 0) {
                return ARIES_LOG_IO_ERROR;
            }
            s_log.flashAddr += s_log.flashChunkLen;
            s_log.flashTxPtr += s_log.flashChunkLen;
            s_log.flashRemaining -= s_log.flashChunkLen;
            if (s_log.flashRemaining == 0U) {
                s_log.flashBusy = false;
                s_log.flashStep = FLASH_STEP_IDLE;
                return ARIES_LOG_OK;
            }
            s_log.flashStep = FLASH_STEP_WAIT_PRE_READY;
            break;
        }
        }
    }
    return ARIES_LOG_BUSY;
}

static ariesLogResult_e finishProbeScan(uint32_t nextWriteCursor)
{
    s_log.pendingLogValid = false;
    s_log.probeFailed = false;
    s_log.probeGapStrict = false;
    s_log.probeFromTornPage = false;
    s_log.writeCursor = nextWriteCursor;
    s_log.writerUncertainPending = false;
    s_log.writerUncertainEnd = nextWriteCursor;
    s_log.storageFull = (s_log.writeCursor + ARIES_LOG_COMMIT_SIZE + ARIES_LOG_HDR_SIZE >= s_log.config.partitionEnd);
    s_log.storageReady = true;
    s_log.flashBusy = false;
    s_log.probeStep = PROBE_STEP_NONE;
    return ARIES_LOG_OK;
}

static ariesLogResult_e failProbeScan(void)
{
    s_log.storageReady = false;
    s_log.probeFailed = true;
    s_log.probeGapStrict = false;
    s_log.probeFromTornPage = false;
    s_log.logCount = 0U;
    s_log.pendingLogValid = false;
    s_log.probeStep = PROBE_STEP_NONE;
    s_log.flashBusy = false;
    return ARIES_LOG_IO_ERROR;
}

static ariesLogResult_e stepProbeAndRecover(uint32_t *txBudget)
{
    while (loggerDispatchBudgetAvailable(*txBudget)) {
        switch (s_log.probeStep) {
        case PROBE_STEP_NONE:
            return finishProbeScan(s_log.writeCursor);

        case PROBE_STEP_RDID: {
            s_log.spiTx[0] = SPI3_CMD_RDID;
            s_log.spiTx[1] = 0x00U;
            s_log.spiTx[2] = 0x00U;
            s_log.spiTx[3] = 0x00U;
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U)) {
                s_log.probeStep = PROBE_STEP_NONE;
                s_log.flashBusy = false;
                return ARIES_LOG_IO_ERROR;
            }
            if (s_log.spiRx[1] != AT25SF161_JEDEC_MFR ||
                s_log.spiRx[2] != AT25SF161_JEDEC_DEV_HI ||
                s_log.spiRx[3] != AT25SF161_JEDEC_DEV_LO) {
                s_log.storageReady = false;
                s_log.probeFailed = true;
                s_log.probeStep = PROBE_STEP_NONE;
                s_log.flashBusy = false;
                return ARIES_LOG_UNAVAILABLE;
            }
            s_log.scanAddr = s_log.config.partitionStart;
            s_log.writeCursor = s_log.config.partitionStart;
            s_log.probeGapStrict = false;
            s_log.probeFromTornPage = false;
            s_log.probeStep = PROBE_STEP_SCAN_HDR;
            break;
        }

        case PROBE_STEP_SCAN_HDR: {
            if (s_log.scanAddr + ARIES_LOG_HDR_SIZE > s_log.config.partitionEnd) {
                return finishProbeScan(s_log.writeCursor);
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.scanAddr);
            memset(s_log.spiTx + 4U, 0xFF, ARIES_LOG_HDR_SIZE);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + ARIES_LOG_HDR_SIZE)) {
                return ARIES_LOG_IO_ERROR;
            }
            if (bytesAllErased(s_log.spiRx + 4U, ARIES_LOG_HDR_SIZE)) {
                if (s_log.probeGapStrict) {
                    return failProbeScan();
                }
                // Verify the remaining partition tail; allow resync only onto a valid authenticated frame
                // after a writer-skipped erased gap while rejecting partial-erase residue.
                s_log.pendingLogValid = false;
                s_log.probeFromTornPage = false;
                s_log.probeCandidateCursor = s_log.writeCursor;
                s_log.probeStep = PROBE_STEP_VERIFY_ERASED_TAIL;
                break;
            }
            memcpy(&s_log.scanHdr, s_log.spiRx + 4U, ARIES_LOG_HDR_SIZE);

            const bool validType = (s_log.scanHdr.frameType == ARIES_LOG_TYPE_DATA) ||
                                   (s_log.scanHdr.frameType == ARIES_LOG_TYPE_COMMIT &&
                                    s_log.scanHdr.payloadLen == ARIES_LOG_COMMIT_PAYLOAD);
            const bool validLen = (s_log.scanHdr.frameType == ARIES_LOG_TYPE_DATA)
                ? (s_log.scanHdr.payloadLen > 0U && s_log.scanHdr.payloadLen <= ARIES_LOG_MAX_CHUNK_DATA)
                : (s_log.scanHdr.payloadLen == ARIES_LOG_COMMIT_PAYLOAD);

            if (s_log.scanHdr.magic != ARIES_LOG_FRAME_MAGIC ||
                s_log.scanHdr.logId == 0U ||
                !validType || !validLen ||
                s_log.scanHdr.payloadLen > (s_log.config.partitionEnd - s_log.scanAddr - ARIES_LOG_HDR_SIZE)) {
                if (s_log.probeGapStrict) {
                    return failProbeScan();
                }
                s_log.pendingLogValid = false;
                s_log.scanAddr = (s_log.scanAddr + ARIES_FLASH_PAGE_SIZE) & ~(ARIES_FLASH_PAGE_SIZE - 1U);
                s_log.probeStep = PROBE_STEP_SKIP_TORN_PAGE;
                break;
            }

            s_log.scanCrc16 = crc16_ccitt_update(0xFFFFU, &s_log.scanHdr, offsetof(ariesLogFrameHeader_t, crc16));
            s_log.scanFnv = fnv_update(FNV_OFFSET_BASIS, &s_log.scanHdr, offsetof(ariesLogFrameHeader_t, crc16));
            s_log.scanPayloadAddr = s_log.scanAddr + ARIES_LOG_HDR_SIZE;
            s_log.scanPayloadRem = s_log.scanHdr.payloadLen;
            s_log.scanCommitBytes = 0U;
            s_log.probeStep = PROBE_STEP_SCAN_PAYLOAD;
            break;
        }

        case PROBE_STEP_SCAN_PAYLOAD: {
            const uint32_t chunk = MIN(s_log.scanPayloadRem, ARIES_LOG_MAX_SPI_DATA_BYTES);
            if (!loggerCanStartTransfer(*txBudget, 4U + chunk)) {
                return ARIES_LOG_BUSY;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.scanPayloadAddr);
            memset(s_log.spiTx + 4U, 0xFF, chunk);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + chunk)) {
                return ARIES_LOG_IO_ERROR;
            }
            s_log.scanCrc16 = crc16_ccitt_update(s_log.scanCrc16, s_log.spiRx + 4U, chunk);
            s_log.scanFnv = fnv_update(s_log.scanFnv, s_log.spiRx + 4U, chunk);
            if (s_log.scanHdr.frameType == ARIES_LOG_TYPE_COMMIT && s_log.scanHdr.payloadLen == ARIES_LOG_COMMIT_PAYLOAD) {
                memcpy(&s_log.scanCommitBytes, s_log.spiRx + 4U, ARIES_LOG_COMMIT_PAYLOAD);
            }
            s_log.scanPayloadAddr += chunk;
            s_log.scanPayloadRem -= chunk;
            if (s_log.scanPayloadRem > 0U) {
                break;
            }

            const uint16_t hash16 = (uint16_t)((s_log.scanFnv ^ (s_log.scanFnv >> 16)) & 0xFFFFU);
            if (s_log.scanCrc16 != s_log.scanHdr.crc16 || hash16 != s_log.scanHdr.hash16) {
                if (s_log.probeGapStrict) {
                    return failProbeScan();
                }
                s_log.pendingLogValid = false;
                s_log.scanAddr = (s_log.scanAddr + ARIES_FLASH_PAGE_SIZE) & ~(ARIES_FLASH_PAGE_SIZE - 1U);
                s_log.probeStep = PROBE_STEP_SKIP_TORN_PAGE;
                break;
            }
            s_log.probeGapStrict = false;

            const uint32_t nextFrameAddr = s_log.scanAddr + ARIES_LOG_HDR_SIZE + s_log.scanHdr.payloadLen;
            if (s_log.scanHdr.logId >= s_log.nextLogId) {
                s_log.nextLogId = s_log.scanHdr.logId + 1U;
            }

            if (s_log.scanHdr.frameType == ARIES_LOG_TYPE_DATA) {
                if (!s_log.pendingLogValid || s_log.pendingLogId != s_log.scanHdr.logId) {
                    s_log.pendingLogValid = true;
                    s_log.pendingLogId = s_log.scanHdr.logId;
                    s_log.pendingStartAddr = s_log.scanAddr;
                    s_log.pendingPayloadBytes = s_log.scanHdr.payloadLen;
                } else {
                    s_log.pendingPayloadBytes += s_log.scanHdr.payloadLen;
                }
            } else if (s_log.pendingLogValid &&
                       s_log.pendingLogId == s_log.scanHdr.logId &&
                       s_log.scanCommitBytes == s_log.pendingPayloadBytes &&
                       s_log.pendingPayloadBytes > 0U &&
                       s_log.logCount < ARIES_LOG_MAX_LOGS) {
                s_log.logs[s_log.logCount++] = (ariesLogEntry_t){
                    .id = s_log.pendingLogId,
                    .startAddr = s_log.pendingStartAddr,
                    .endAddr = nextFrameAddr,
                    .payloadBytes = s_log.pendingPayloadBytes,
                };
                s_log.pendingLogValid = false;
            } else {
                s_log.pendingLogValid = false;
            }

            s_log.writeCursor = nextFrameAddr;
            s_log.scanAddr = nextFrameAddr;
            s_log.probeStep = PROBE_STEP_SCAN_HDR;
            break;
        }

        case PROBE_STEP_SKIP_TORN_PAGE: {
            if (s_log.scanAddr + ARIES_LOG_HDR_SIZE > s_log.config.partitionEnd) {
                return finishProbeScan(s_log.config.partitionEnd);
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.scanAddr);
            memset(s_log.spiTx + 4U, 0xFF, ARIES_LOG_HDR_SIZE);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + ARIES_LOG_HDR_SIZE)) {
                return ARIES_LOG_IO_ERROR;
            }
            if (bytesAllErased(s_log.spiRx + 4U, ARIES_LOG_HDR_SIZE)) {
                s_log.probeFromTornPage = true;
                s_log.probeCandidateCursor = s_log.scanAddr;
                s_log.probeStep = PROBE_STEP_VERIFY_ERASED_TAIL;
                break;
            }
            s_log.scanAddr += ARIES_FLASH_PAGE_SIZE;
            break;
        }

        case PROBE_STEP_VERIFY_ERASED_TAIL: {
            if (s_log.scanAddr >= s_log.config.partitionEnd) {
                return finishProbeScan(s_log.probeCandidateCursor);
            }
            const uint32_t maxChunk = loggerIsDisarmedProbe()
                ? ARIES_FLASH_PAGE_SIZE
                : ARIES_LOG_MAX_SPI_DATA_BYTES;
            const uint32_t chunk = MIN(s_log.config.partitionEnd - s_log.scanAddr, maxChunk);
            if (!loggerCanStartTransfer(*txBudget, 4U + chunk)) {
                return ARIES_LOG_BUSY;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.scanAddr);
            memset(s_log.spiTx + 4U, 0xFF, chunk);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + chunk)) {
                return ARIES_LOG_IO_ERROR;
            }
            if (!bytesAllErased(s_log.spiRx + 4U, chunk)) {
                if (s_log.probeFromTornPage) {
                    // Fail closed if non-erased data follows a torn page instead of resyncing.
                    return failProbeScan();
                }
                uint32_t firstNonErased = 0U;
                while (firstNonErased < chunk && s_log.spiRx[4U + firstNonErased] == 0xFFU) {
                    firstNonErased++;
                }
                const uint32_t foundAddr = s_log.scanAddr + firstNonErased;
                // Reject erased leading sector(s) followed by older data (interrupted eraseAllLogs)
                // and any stray residue too short to hold a frame header.
                if ((s_log.logCount == 0U && s_log.probeCandidateCursor == s_log.config.partitionStart &&
                     (foundAddr - s_log.config.partitionStart) >= ARIES_FLASH_SECTOR_SIZE) ||
                    (foundAddr + ARIES_LOG_HDR_SIZE > s_log.config.partitionEnd)) {
                    return failProbeScan();
                }
                s_log.scanAddr = foundAddr;
                s_log.probeGapStrict = true;
                s_log.probeStep = PROBE_STEP_SCAN_HDR;
                break;
            }
            s_log.scanAddr += chunk;
            if (s_log.scanAddr >= s_log.config.partitionEnd) {
                return finishProbeScan(s_log.probeCandidateCursor);
            }
            break;
        }
        }
    }
    return ARIES_LOG_BUSY;
}

static ariesLogResult_e stepReadLog(uint32_t *txBudget)
{
    while (loggerDispatchBudgetAvailable(*txBudget)) {
        if (s_log.readLogDone >= s_log.readLogRequested) {
            *s_log.readLogBytesOut = s_log.readLogDone;
            if (s_log.readLogDone > 0U) {
                s_log.readCursorValid = true;
                s_log.readCursorLogId = s_log.readLogId;
                s_log.readCursorEntryStart = s_log.readLogEntryStart;
                s_log.readCursorEntryEnd = s_log.readLogEntryEnd;
                s_log.readCursorOffset = s_log.readLogTargetOffset;
                s_log.readCursorStep = s_log.readLogStep;
                s_log.readCursorScanAddr = s_log.readLogScanAddr;
                s_log.readCursorChunkEndAddr = s_log.readLogChunkEndAddr;
                s_log.readCursorChunkRemain = s_log.readLogChunkRemain;
                s_log.readCursorCurPayloadOffset = s_log.readLogCurPayloadOffset;
            }
            s_log.readLogBusy = false;
            s_log.readLogStep = READ_LOG_NONE;
            return ARIES_LOG_OK;
        }

        if (s_log.readLogStep == READ_LOG_HDR) {
            if (s_log.readLogScanAddr + ARIES_LOG_HDR_SIZE > s_log.readLogEntryEnd) {
                return ARIES_LOG_IO_ERROR;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.readLogScanAddr);
            memset(s_log.spiTx + 4U, 0xFF, ARIES_LOG_HDR_SIZE);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + ARIES_LOG_HDR_SIZE)) {
                return ARIES_LOG_IO_ERROR;
            }

            ariesLogFrameHeader_t hdr;
            memcpy(&hdr, s_log.spiRx + 4U, ARIES_LOG_HDR_SIZE);
            if (hdr.magic != ARIES_LOG_FRAME_MAGIC || hdr.logId != s_log.readLogId ||
                hdr.frameType != ARIES_LOG_TYPE_DATA || hdr.payloadLen == 0U ||
                hdr.payloadLen > (s_log.readLogEntryEnd - s_log.readLogScanAddr - ARIES_LOG_HDR_SIZE)) {
                return ARIES_LOG_IO_ERROR;
            }

            const uint32_t chunkEndOffset = s_log.readLogCurPayloadOffset + hdr.payloadLen;
            if (chunkEndOffset <= s_log.readLogTargetOffset) {
                s_log.readLogCurPayloadOffset = chunkEndOffset;
                s_log.readLogScanAddr += ARIES_LOG_HDR_SIZE + hdr.payloadLen;
                continue;
            }

            const uint32_t skipInChunk = s_log.readLogTargetOffset - s_log.readLogCurPayloadOffset;
            s_log.readLogChunkEndAddr = s_log.readLogScanAddr + ARIES_LOG_HDR_SIZE + hdr.payloadLen;
            s_log.readLogScanAddr += ARIES_LOG_HDR_SIZE + skipInChunk;
            s_log.readLogChunkRemain = hdr.payloadLen - skipInChunk;
            s_log.readLogCurPayloadOffset = chunkEndOffset;
            s_log.readLogStep = READ_LOG_DATA;
        } else {
            const uint32_t needed = s_log.readLogRequested - s_log.readLogDone;
            const uint32_t chunk = MIN(needed, MIN(s_log.readLogChunkRemain, ARIES_LOG_MAX_SPI_DATA_BYTES));
            if (!loggerCanStartTransfer(*txBudget, 4U + chunk)) {
                return ARIES_LOG_BUSY;
            }
            encodeAddressCmd(s_log.spiTx, SPI3_CMD_READ, s_log.readLogScanAddr);
            memset(s_log.spiTx + 4U, 0xFF, chunk);
            if (!spiXfer(txBudget, s_log.spiTx, s_log.spiRx, 4U + chunk)) {
                return ARIES_LOG_IO_ERROR;
            }
            memcpy(s_log.readLogOutput + s_log.readLogDone, s_log.spiRx + 4U, chunk);
            s_log.readLogDone += chunk;
            s_log.readLogTargetOffset += chunk;
            s_log.readLogScanAddr += chunk;
            s_log.readLogChunkRemain -= chunk;
            if (s_log.readLogChunkRemain == 0U) {
                s_log.readLogScanAddr = s_log.readLogChunkEndAddr;
                s_log.readLogStep = READ_LOG_HDR;
            }
        }
    }
    return ARIES_LOG_BUSY;
}

static bool prepareNextWriterFrame(void)
{
    const uint32_t queued = ringUsed();
    if (queued > 0U) {
        if (s_log.writeCursor + ARIES_LOG_HDR_SIZE + ARIES_LOG_COMMIT_SIZE >= s_log.config.partitionEnd) {
            s_log.ringHead = 0U;
            s_log.ringTail = 0U;
            s_log.sessionClosing = false;
            s_log.storageFull = true;
            return false;
        }
        const uint32_t maxRoom = s_log.config.partitionEnd - s_log.writeCursor - ARIES_LOG_HDR_SIZE - ARIES_LOG_COMMIT_SIZE;
        const uint32_t payloadLen = MIN(queued, MIN(maxRoom, ARIES_LOG_MAX_CHUNK_DATA));
        if (payloadLen == 0U) {
            s_log.storageFull = true;
            s_log.sessionClosing = false;
            return false;
        }

        ariesLogFrameHeader_t hdr = {
            .magic = ARIES_LOG_FRAME_MAGIC,
            .logId = s_log.sessionId,
            .payloadLen = (uint16_t)payloadLen,
            .frameType = ARIES_LOG_TYPE_DATA,
            .flags = 0xFFU,
            .crc16 = 0U,
            .hash16 = 0U,
        };
        for (uint32_t i = 0; i < payloadLen; i++) {
            s_log.frameScratch[ARIES_LOG_HDR_SIZE + i] = s_log.ring[(s_log.ringTail + i) & ARIES_LOG_RING_MASK];
        }
        s_log.ringTail = (uint16_t)((s_log.ringTail + payloadLen) & ARIES_LOG_RING_MASK);

        computeFrameIntegrity(&hdr, s_log.frameScratch + ARIES_LOG_HDR_SIZE, payloadLen);
        memcpy(s_log.frameScratch, &hdr, ARIES_LOG_HDR_SIZE);

        s_log.writerBusy = true;
        s_log.writerCommitting = false;
        s_log.writerChunkLen = ARIES_LOG_HDR_SIZE + payloadLen;
        startLowLevelFlashJob(ARIES_FLASH_OP_PROGRAM, s_log.writeCursor, s_log.writerChunkLen,
            s_log.frameScratch, NULL, false);
        return true;
    }

    if (s_log.sessionClosing) {
        if (s_log.sessionPayloadBytes == 0U ||
            s_log.writeCursor + ARIES_LOG_COMMIT_SIZE > s_log.config.partitionEnd ||
            s_log.logCount >= ARIES_LOG_MAX_LOGS) {
            if (s_log.writeCursor + ARIES_LOG_COMMIT_SIZE > s_log.config.partitionEnd) {
                s_log.storageFull = true;
            }
            s_log.sessionClosing = false;
            return false;
        }

        ariesLogFrameHeader_t hdr = {
            .magic = ARIES_LOG_FRAME_MAGIC,
            .logId = s_log.sessionId,
            .payloadLen = ARIES_LOG_COMMIT_PAYLOAD,
            .frameType = ARIES_LOG_TYPE_COMMIT,
            .flags = 0xFFU,
            .crc16 = 0U,
            .hash16 = 0U,
        };
        memcpy(s_log.frameScratch + ARIES_LOG_HDR_SIZE, &s_log.sessionPayloadBytes, ARIES_LOG_COMMIT_PAYLOAD);
        computeFrameIntegrity(&hdr, s_log.frameScratch + ARIES_LOG_HDR_SIZE, ARIES_LOG_COMMIT_PAYLOAD);
        memcpy(s_log.frameScratch, &hdr, ARIES_LOG_HDR_SIZE);

        s_log.writerBusy = true;
        s_log.writerCommitting = true;
        s_log.writerChunkLen = ARIES_LOG_COMMIT_SIZE;
        startLowLevelFlashJob(ARIES_FLASH_OP_PROGRAM, s_log.writeCursor, s_log.writerChunkLen,
            s_log.frameScratch, NULL, false);
        return true;
    }

    return false;
}

ariesLogResult_e ariesLoggerService(uint32_t nowUs)
{
    if (!s_log.configValid) {
        return ARIES_LOG_INVALID;
    }

    const bool anyActive = s_log.flashBusy || s_log.readLogBusy || s_log.writerBusy ||
                           s_log.eraseAllActive || s_log.sessionClosing ||
                           (ringUsed() > 0U && s_log.storageReady && s_log.config.recordingEnabled);
    if (!anyActive) {
        clearPendingTiming();
        if (s_log.pendingStartOnArm && s_log.armed && !s_log.sessionOpen && !s_log.probeFailed && s_log.storageReady) {
            (void)ariesLoggerStartLog();
        }
        return ARIES_LOG_OK;
    }

    if (!s_log.opStartValid) {
        s_log.opStartUs = nowUs;
        s_log.opStartValid = true;
    } else if ((uint32_t)(nowUs - s_log.opStartUs) >= s_log.config.timeoutUs) {
        abortActiveWork();
        return ARIES_LOG_TIMEOUT;
    }

    uint32_t txBudget = s_log.config.transactionsPerService;
    s_log.dispatchStartUs = ARIES_LOG_DISPATCH_CLOCK_US(nowUs);
    s_log.dispatchBudgetActive = true;
    ariesLogResult_e finalRes = ARIES_LOG_BUSY;

    while (loggerDispatchBudgetAvailable(txBudget)) {
        if (s_log.flashBusy && s_log.flashOp == ARIES_FLASH_OP_PROBE && s_log.flashOwnedByUser) {
            const uint32_t prevScanAddr = s_log.scanAddr;
            const ariesLogResult_e res = stepProbeAndRecover(&txBudget);
            if (res != ARIES_LOG_BUSY) {
                if (res != ARIES_LOG_OK) {
                    abortActiveWork();
                } else {
                    clearPendingTiming();
                }
                finalRes = res;
                goto done;
            }
            if (s_log.scanAddr != prevScanAddr) {
                s_log.opStartUs = nowUs;
            }
            continue;
        }

        if (s_log.readLogBusy) {
            const uint32_t prevReadDone = s_log.readLogDone;
            const uint32_t prevReadScan = s_log.readLogScanAddr;
            const ariesLogResult_e res = stepReadLog(&txBudget);
            if (res != ARIES_LOG_BUSY) {
                if (res != ARIES_LOG_OK) {
                    abortActiveWork();
                } else {
                    clearPendingTiming();
                }
                finalRes = res;
                goto done;
            }
            if (s_log.readLogDone != prevReadDone || s_log.readLogScanAddr != prevReadScan) {
                s_log.opStartUs = nowUs;
            }
            continue;
        }

        if (s_log.eraseAllActive) {
            if (s_log.armed) {
                abortActiveWork();
                finalRes = ARIES_LOG_IO_ERROR;
                goto done;
            }
            if (!s_log.flashBusy) {
                if (s_log.eraseAllAddr >= s_log.config.partitionEnd) {
                    finishEraseAll();
                    finalRes = ARIES_LOG_OK;
                    goto done;
                }
                startLowLevelFlashJob(ARIES_FLASH_OP_ERASE, s_log.eraseAllAddr,
                    ARIES_FLASH_SECTOR_SIZE, NULL, NULL, false);
            }
            const ariesLogResult_e res = stepLowLevelFlash(&txBudget);
            if (res == ARIES_LOG_OK) {
                s_log.eraseAllAddr += ARIES_FLASH_SECTOR_SIZE;
                if (s_log.eraseAllAddr >= s_log.config.partitionEnd) {
                    finishEraseAll();
                    finalRes = ARIES_LOG_OK;
                    goto done;
                }
                s_log.opStartUs = nowUs;
                continue;
            }
            if (res != ARIES_LOG_BUSY) {
                abortActiveWork();
                finalRes = res;
                goto done;
            }
            finalRes = ARIES_LOG_BUSY;
            goto done;
        }

        if (s_log.flashBusy) {
            const ariesLogResult_e res = stepLowLevelFlash(&txBudget);
            if (res == ARIES_LOG_OK) {
                if (s_log.flashOwnedByUser) {
                    s_log.flashOwnedByUser = false;
                    clearPendingTiming();
                    finalRes = ARIES_LOG_OK;
                    goto done;
                }
                if (s_log.writerBusy) {
                    s_log.writeCursor += s_log.writerChunkLen;
                    s_log.writerBusy = false;
                    s_log.writerUncertainPending = false;
                    s_log.writerUncertainEnd = s_log.writeCursor;
                    if (s_log.writerCommitting) {
                        s_log.writerCommitting = false;
                        s_log.sessionClosing = false;
                        if (s_log.logCount < ARIES_LOG_MAX_LOGS) {
                            s_log.logs[s_log.logCount++] = (ariesLogEntry_t){
                                .id = s_log.sessionId,
                                .startAddr = s_log.sessionStartAddr,
                                .endAddr = s_log.writeCursor,
                                .payloadBytes = s_log.sessionPayloadBytes,
                            };
                        }
                        if (ringUsed() == 0U) {
                            clearPendingTiming();
                            finalRes = ARIES_LOG_OK;
                            goto done;
                        }
                    }
                    s_log.opStartUs = nowUs;
                    if (!prepareNextWriterFrame()) {
                        clearPendingTiming();
                        finalRes = ARIES_LOG_OK;
                        goto done;
                    }
                    continue;
                }
            }
            if (res != ARIES_LOG_BUSY) {
                abortActiveWork();
                finalRes = res;
                goto done;
            }
            finalRes = ARIES_LOG_BUSY;
            goto done;
        }

        if (s_log.storageReady && s_log.config.recordingEnabled && (ringUsed() > 0U || s_log.sessionClosing)) {
            if (!prepareNextWriterFrame()) {
                clearPendingTiming();
                finalRes = ARIES_LOG_OK;
                goto done;
            }
            continue;
        }

        clearPendingTiming();
        finalRes = ARIES_LOG_OK;
        goto done;
    }

done:
    s_log.dispatchBudgetActive = false;
    return finalRes;
}

ariesLogResult_e ariesLoggerStartLog(void)
{
    if (!s_log.configValid || !s_log.config.recordingEnabled || s_log.storageFull || s_log.probeFailed) {
        s_log.pendingStartOnArm = false;
        return ARIES_LOG_UNAVAILABLE;
    }
    if (!s_log.storageReady) {
        if (s_log.armed && !s_log.sessionOpen) {
            s_log.pendingStartOnArm = true;
        }
        return ARIES_LOG_UNAVAILABLE;
    }
    if (s_log.sessionOpen || s_log.sessionClosing || s_log.eraseAllActive || s_log.flashBusy || s_log.readLogBusy) {
        if (s_log.armed && !s_log.sessionOpen) {
            s_log.pendingStartOnArm = true;
        }
        return ARIES_LOG_BUSY;
    }
    if (s_log.writeCursor + ARIES_LOG_HDR_SIZE + ARIES_LOG_COMMIT_SIZE >= s_log.config.partitionEnd ||
        s_log.logCount >= ARIES_LOG_MAX_LOGS) {
        s_log.storageFull = true;
        s_log.pendingStartOnArm = false;
        return ARIES_LOG_UNAVAILABLE;
    }

    s_log.pendingStartOnArm = false;
    s_log.sessionOpen = true;
    s_log.sessionClosing = false;
    s_log.sessionFailed = false;
    s_log.sessionId = s_log.nextLogId++;
    s_log.sessionStartAddr = s_log.writeCursor;
    s_log.sessionPayloadBytes = 0U;
    s_log.ringHead = 0U;
    s_log.ringTail = 0U;
    return ARIES_LOG_OK;
}

ariesLogResult_e ariesLoggerAppend(const uint8_t *payload, uint32_t length)
{
    if (!s_log.configValid || !s_log.storageReady || !s_log.config.recordingEnabled) {
        return ARIES_LOG_UNAVAILABLE;
    }
    if (!s_log.sessionOpen || s_log.sessionClosing || s_log.sessionFailed) {
        return ARIES_LOG_INVALID;
    }
    if (length == 0U) {
        return ARIES_LOG_OK;
    }
    if (payload == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (s_log.storageFull) {
        s_log.droppedRecords++;
        return ARIES_LOG_UNAVAILABLE;
    }
    if (length > ringFree()) {
        s_log.droppedRecords++;
        return ARIES_LOG_BUSY;
    }

    // Reserve flash room for DATA headers + payload + final COMMIT frame so partition stays bounded
    const uint32_t pendingData = ringUsed() + length;
    const uint32_t chunkCount = (pendingData + ARIES_LOG_MAX_CHUNK_DATA - 1U) / ARIES_LOG_MAX_CHUNK_DATA;
    const uint32_t neededFlash = pendingData + (chunkCount * ARIES_LOG_HDR_SIZE) + ARIES_LOG_COMMIT_SIZE;
    if (neededFlash > (s_log.config.partitionEnd - s_log.writeCursor)) {
        s_log.storageFull = true;
        s_log.droppedRecords++;
        return ARIES_LOG_UNAVAILABLE;
    }

    for (uint32_t i = 0; i < length; i++) {
        s_log.ring[s_log.ringHead] = payload[i];
        s_log.ringHead = (uint16_t)((s_log.ringHead + 1U) & ARIES_LOG_RING_MASK);
    }
    s_log.sessionPayloadBytes += length;
    return ARIES_LOG_OK;
}

ariesLogResult_e ariesLoggerStopLog(void)
{
    s_log.pendingStartOnArm = false;
    if (!s_log.configValid || !s_log.storageReady || !s_log.config.recordingEnabled) {
        return ARIES_LOG_UNAVAILABLE;
    }
    if (!s_log.sessionOpen) {
        return ARIES_LOG_INVALID;
    }

    s_log.sessionOpen = false;
    if (s_log.sessionPayloadBytes == 0U && ringUsed() == 0U) {
        return ARIES_LOG_OK;
    }
    s_log.sessionClosing = true;
    return ARIES_LOG_OK;
}

unsigned ariesLoggerLogCount(void)
{
    return s_log.logCount;
}

ariesLogResult_e ariesLoggerLogAt(unsigned index, ariesLogInfo_t *info)
{
    if (info == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (!s_log.storageReady || index >= s_log.logCount) {
        return ARIES_LOG_UNAVAILABLE;
    }
    info->id = s_log.logs[index].id;
    info->length = s_log.logs[index].payloadBytes;
    return ARIES_LOG_OK;
}

ariesLogResult_e ariesLoggerReadLog(uint32_t id, uint32_t offset, uint8_t *output,
    uint32_t length, uint32_t *bytesRead)
{
    if (!s_log.configValid || bytesRead == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (!s_log.storageReady) {
        return ARIES_LOG_UNAVAILABLE;
    }

    const ariesLogEntry_t *found = NULL;
    for (unsigned i = 0; i < s_log.logCount; i++) {
        if (s_log.logs[i].id == id) {
            found = &s_log.logs[i];
            break;
        }
    }
    if (found == NULL) {
        return ARIES_LOG_UNAVAILABLE;
    }
    if (offset > found->payloadBytes) {
        return ARIES_LOG_INVALID;
    }

    const uint32_t available = found->payloadBytes - offset;
    const uint32_t actual = MIN(length, available);
    if (actual > 0U && output == NULL) {
        return ARIES_LOG_INVALID;
    }
    if (ariesLoggerIsBusy()) {
        return ARIES_LOG_BUSY;
    }

    s_log.readLogBusy = true;
    s_log.readLogId = found->id;
    s_log.readLogEntryStart = found->startAddr;
    s_log.readLogEntryEnd = found->endAddr;
    s_log.readLogTargetOffset = offset;
    s_log.readLogRequested = actual;
    s_log.readLogDone = 0U;
    s_log.readLogOutput = output;
    s_log.readLogBytesOut = bytesRead;
    s_log.opStartValid = false;

    if (actual > 0U && s_log.readCursorValid &&
        s_log.readCursorLogId == found->id &&
        s_log.readCursorEntryStart == found->startAddr &&
        s_log.readCursorEntryEnd == found->endAddr &&
        offset >= s_log.readCursorOffset) {
        const uint32_t delta = offset - s_log.readCursorOffset;
        if (s_log.readCursorStep == READ_LOG_DATA && delta < s_log.readCursorChunkRemain) {
            s_log.readLogStep = READ_LOG_DATA;
            s_log.readLogCurPayloadOffset = s_log.readCursorCurPayloadOffset;
            s_log.readLogScanAddr = s_log.readCursorScanAddr + delta;
            s_log.readLogChunkEndAddr = s_log.readCursorChunkEndAddr;
            s_log.readLogChunkRemain = s_log.readCursorChunkRemain - delta;
        } else if (s_log.readCursorStep == READ_LOG_DATA) {
            s_log.readLogStep = READ_LOG_HDR;
            s_log.readLogCurPayloadOffset = s_log.readCursorCurPayloadOffset;
            s_log.readLogScanAddr = s_log.readCursorChunkEndAddr;
            s_log.readLogChunkEndAddr = found->startAddr;
            s_log.readLogChunkRemain = 0U;
        } else {
            s_log.readLogStep = READ_LOG_HDR;
            s_log.readLogCurPayloadOffset = s_log.readCursorCurPayloadOffset;
            s_log.readLogScanAddr = s_log.readCursorScanAddr;
            s_log.readLogChunkEndAddr = found->startAddr;
            s_log.readLogChunkRemain = 0U;
        }
    } else {
        s_log.readLogStep = READ_LOG_HDR;
        s_log.readLogCurPayloadOffset = 0U;
        s_log.readLogScanAddr = found->startAddr;
        s_log.readLogChunkEndAddr = found->startAddr;
        s_log.readLogChunkRemain = 0U;
    }
    return ARIES_LOG_OK;
}

ariesLogResult_e ariesLoggerEraseAllLogs(void)
{
    if (!s_log.configValid || !s_log.storageReady) {
        return ARIES_LOG_UNAVAILABLE;
    }
    if (s_log.armed || s_log.sessionOpen || s_log.sessionClosing || ariesLoggerIsBusy()) {
        return ARIES_LOG_BUSY;
    }
    s_log.storageReady = false;
    s_log.logCount = 0U;
    s_log.pendingLogValid = false;
    invalidateReadCursor();
    s_log.eraseAllActive = true;
    s_log.eraseAllAddr = s_log.config.partitionStart;
    s_log.opStartValid = false;
    return ARIES_LOG_OK;
}

void ariesLoggerSetArmed(bool armed)
{
    s_log.armed = armed;
    if (!armed) {
        s_log.pendingStartOnArm = false;
    }
}

void ariesLoggerRetryPendingStart(void)
{
    if (s_log.armed && s_log.pendingStartOnArm && !s_log.sessionOpen &&
        !s_log.sessionClosing && !s_log.eraseAllActive && !s_log.probeFailed &&
        s_log.storageReady && !ariesLoggerIsBusy()) {
        (void)ariesLoggerStartLog();
    }
}

bool ariesLoggerIsStorageReady(void)
{
    return s_log.storageReady;
}

bool ariesLoggerIsStorageFull(void)
{
    return s_log.storageFull;
}

bool ariesLoggerIsRecording(void)
{
    return s_log.sessionOpen;
}

bool ariesLoggerIsBusy(void)
{
    return s_log.flashBusy || s_log.readLogBusy || s_log.writerBusy ||
           s_log.eraseAllActive || s_log.sessionClosing || (ringUsed() > 0U);
}

uint32_t ariesLoggerDroppedRecords(void)
{
    return s_log.droppedRecords;
}

ariesLogResult_e ariesLoggerRecordSample(const ariesLogRecord_t *record)
{
    if (record == NULL || record->recordType != ARIES_LOG_RECORD_MAGIC ||
        record->version != ARIES_LOG_SCHEMA_VERSION) {
        return ARIES_LOG_INVALID;
    }
    return ariesLoggerAppend((const uint8_t *)record, sizeof(*record));
}

ariesLogResult_e ariesLoggerFlushPendingClose(uint32_t maxWaitUs)
{
    if (!s_log.configValid || (!s_log.sessionClosing && !s_log.writerBusy && !s_log.writerCommitting)) {
        return ARIES_LOG_OK;
    }

    const uint32_t startUs = ARIES_LOG_DISPATCH_CLOCK_US(0U);
    uint32_t stepUs = startUs;
    for (uint32_t steps = 0U; steps < 4096U; steps++) {
        const uint32_t nowUs = ARIES_LOG_DISPATCH_CLOCK_US(stepUs);
        const ariesLogResult_e res = ariesLoggerService(nowUs);
        if (!s_log.sessionClosing && !s_log.writerBusy && !s_log.writerCommitting) {
            return (res == ARIES_LOG_BUSY) ? ARIES_LOG_OK : res;
        }
        if (res != ARIES_LOG_BUSY && res != ARIES_LOG_OK) {
            return res;
        }
        if ((uint32_t)(nowUs - startUs) >= maxWaitUs) {
            return ARIES_LOG_TIMEOUT;
        }
        stepUs += 100U;
    }
    return ARIES_LOG_TIMEOUT;
}

#endif // USE_ARIES_SPI3_LOGGER || UNIT_TEST
