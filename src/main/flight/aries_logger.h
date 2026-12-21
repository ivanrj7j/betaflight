/*
 * This file is part of Betaflight.
 *
 * Bounded Asynchronous SPI3 Flight Logger & AT25SF161 Partition Engine
 * for C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32I @ 100 MHz).
 *
 * Enforces:
 *   - >= 0x080000 partition floor protecting boot/firmware sectors
 *   - <= 0x200000 AT25SF161 (2 MiB, 256 B page, 4 KiB sector) ceiling
 *   - WriteEnable (0x06) + WEL verify + 256 B page split + readback verify
 *   - Wrap-safe timeouts, non-blocking yield under BUSY, stop-when-full,
 *     no sector erase while armed, and commit-framed power-loss recovery.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ARIES_SPI3_CONTROLLER_BASE    0x10200200UL
#define ARIES_FLASH_TOTAL_SIZE        0x200000UL
#define ARIES_FLASH_PARTITION_FLOOR   0x080000UL
#define ARIES_FLASH_DEFAULT_PART_START ARIES_FLASH_PARTITION_FLOOR
#define ARIES_FLASH_DEFAULT_PART_END   0x200000UL
#define ARIES_FLASH_PAGE_SIZE         256U
#define ARIES_FLASH_SECTOR_SIZE       4096U

#define ARIES_LOG_RECORD_MAGIC        0x52U
#define ARIES_LOG_SCHEMA_VERSION      1U

typedef enum {
    ARIES_LOG_OK = 0,
    ARIES_LOG_BUSY,
    ARIES_LOG_INVALID,
    ARIES_LOG_UNAVAILABLE,
    ARIES_LOG_IO_ERROR,
    ARIES_LOG_TIMEOUT,
} ariesLogResult_e;

typedef enum {
    ARIES_FLASH_OP_PROBE = 0,
    ARIES_FLASH_OP_READ,
    ARIES_FLASH_OP_PROGRAM,
    ARIES_FLASH_OP_ERASE,
} ariesFlashOperation_e;

typedef enum {
    ARIES_LOG_VALID_ATTITUDE = (1U << 0),
    ARIES_LOG_VALID_POS      = (1U << 1),
    ARIES_LOG_VALID_GPS_FIX  = (1U << 2),
    ARIES_LOG_VALID_ALT      = (1U << 3),
    ARIES_LOG_VALID_VBAT     = (1U << 4),
    ARIES_LOG_VALID_CURR     = (1U << 5),
    ARIES_LOG_VALID_MISSION  = (1U << 6),
    ARIES_LOG_VALID_FAILSAFE = (1U << 7),
} ariesLogValidFlags_e;

typedef struct {
    uint32_t partitionStart;
    uint32_t partitionEnd;
    uint32_t timeoutUs;
    uint16_t transactionsPerService;
    bool recordingEnabled;
} ariesLoggerConfig_t;

typedef struct {
    ariesFlashOperation_e operation;
    uint32_t offset;
    uint32_t length;
    const uint8_t *input;
    uint8_t *output;
} ariesFlashRequest_t;

typedef struct {
    uint32_t id;
    uint32_t length;
} ariesLogInfo_t;

typedef struct __attribute__((packed)) {
    uint8_t  recordType;
    uint8_t  version;
    uint16_t validFlags;
    uint32_t timeUs;
    int16_t  rollDeciDeg;
    int16_t  pitchDeciDeg;
    int16_t  yawDeciDeg;
    int16_t  vbatCv;
    int16_t  currCa;
    uint8_t  flightMode;
    uint8_t  armedState;
    int32_t  lat1e7;
    int32_t  lon1e7;
    int32_t  altCm;
    uint8_t  missionWp;
    uint8_t  failsafePhase;
} ariesLogRecord_t;

typedef bool (*ariesSpiTransferFn)(void *context, uint32_t controller, const uint8_t *tx,
    uint8_t *rx, size_t length);

ariesLogResult_e ariesLoggerReset(const ariesLoggerConfig_t *config, ariesSpiTransferFn transfer, void *context);
ariesLogResult_e ariesLoggerQueueFlash(const ariesFlashRequest_t *request);
ariesLogResult_e ariesLoggerService(uint32_t nowUs);

ariesLogResult_e ariesLoggerStartLog(void);
ariesLogResult_e ariesLoggerAppend(const uint8_t *payload, uint32_t length);
ariesLogResult_e ariesLoggerStopLog(void);
ariesLogResult_e ariesLoggerFlushPendingClose(uint32_t maxWaitUs);

unsigned ariesLoggerLogCount(void);
ariesLogResult_e ariesLoggerLogAt(unsigned index, ariesLogInfo_t *info);
ariesLogResult_e ariesLoggerReadLog(uint32_t id, uint32_t offset, uint8_t *output,
    uint32_t length, uint32_t *bytesRead);
ariesLogResult_e ariesLoggerEraseAllLogs(void);

void ariesLoggerSetArmed(bool armed);
void ariesLoggerRetryPendingStart(void);
bool ariesLoggerIsStorageReady(void);
bool ariesLoggerIsStorageFull(void);
bool ariesLoggerIsRecording(void);
bool ariesLoggerIsBusy(void);
uint32_t ariesLoggerDroppedRecords(void);

ariesLogResult_e ariesLoggerRecordSample(const ariesLogRecord_t *record);

#ifdef USE_ARIES_SPI3_LOGGER
void ariesLoggerPopulateFlightRecord(ariesLogRecord_t *record, uint32_t currentTimeUs);
void ariesLoggerTaskResetTiming(void);
void ariesLoggerTaskStep(uint32_t currentTimeUs);
#endif

#ifdef __cplusplus
}
#endif
