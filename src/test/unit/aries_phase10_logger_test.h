#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHASE10_OK,
    PHASE10_BUSY,
    PHASE10_INVALID,
    PHASE10_UNAVAILABLE,
    PHASE10_IO_ERROR,
    PHASE10_TIMEOUT,
} phase10Result_e;

typedef enum {
    PHASE10_PROBE,
    PHASE10_READ,
    PHASE10_PROGRAM,
    PHASE10_ERASE,
} phase10FlashOperation_e;

typedef struct {
    uint32_t partitionStart;
    uint32_t partitionEnd; // Exclusive physical address.
    uint32_t timeoutUs;
    unsigned transactionsPerService;
    bool recordingEnabled;
} phase10FixtureConfig_t;

typedef struct {
    phase10FlashOperation_e operation;
    uint32_t offset; // Relative to the fixture's partition start.
    uint32_t length;
    const uint8_t *input;
    uint8_t *output;
} phase10FlashRequest_t;

typedef struct {
    uint32_t id;
    uint32_t length; // Byte count of committed payload available to the reader.
} phase10LogInfo_t;

// One call describes one complete SPI command and its chip-select interval.
typedef bool (*phase10SpiTransferFn)(void *context, uint32_t controller, const uint8_t *tx,
    uint8_t *rx, size_t length);

// Host adapter for the real production entry points. The fixture supplies only
// the clock, Flash geometry, and SPI device. Reset discards all volatile state.
typedef struct {
    phase10Result_e (*reset)(const phase10FixtureConfig_t *config, phase10SpiTransferFn transfer, void *context);
    phase10Result_e (*queueFlash)(const phase10FlashRequest_t *request);
    phase10Result_e (*service)(uint32_t nowUs);
    phase10Result_e (*startLog)(void);
    phase10Result_e (*append)(const uint8_t *payload, uint32_t length);
    phase10Result_e (*stopLog)(void);
    phase10Result_e (*logAt)(unsigned index, phase10LogInfo_t *info);
    phase10Result_e (*readLog)(uint32_t id, uint32_t offset, uint8_t *output, uint32_t length, uint32_t *bytesRead);
} phase10TestApi_t;

const phase10TestApi_t *ariesPhase10LoggerTestApi(void);

#ifdef __cplusplus
}
#endif
