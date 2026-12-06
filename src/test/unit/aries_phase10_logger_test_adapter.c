#include <stddef.h>
#include <stdint.h>

#include "aries_phase10_logger_test.h"
#include "flight/aries_logger.h"

_Static_assert((int)PHASE10_OK == (int)ARIES_LOG_OK, "result enum mismatch: OK");
_Static_assert((int)PHASE10_BUSY == (int)ARIES_LOG_BUSY, "result enum mismatch: BUSY");
_Static_assert((int)PHASE10_INVALID == (int)ARIES_LOG_INVALID, "result enum mismatch: INVALID");
_Static_assert((int)PHASE10_UNAVAILABLE == (int)ARIES_LOG_UNAVAILABLE, "result enum mismatch: UNAVAILABLE");
_Static_assert((int)PHASE10_IO_ERROR == (int)ARIES_LOG_IO_ERROR, "result enum mismatch: IO_ERROR");
_Static_assert((int)PHASE10_TIMEOUT == (int)ARIES_LOG_TIMEOUT, "result enum mismatch: TIMEOUT");

_Static_assert((int)PHASE10_PROBE == (int)ARIES_FLASH_OP_PROBE, "flash op enum mismatch: PROBE");
_Static_assert((int)PHASE10_READ == (int)ARIES_FLASH_OP_READ, "flash op enum mismatch: READ");
_Static_assert((int)PHASE10_PROGRAM == (int)ARIES_FLASH_OP_PROGRAM, "flash op enum mismatch: PROGRAM");
_Static_assert((int)PHASE10_ERASE == (int)ARIES_FLASH_OP_ERASE, "flash op enum mismatch: ERASE");

static phase10Result_e mapResult(ariesLogResult_e res)
{
    return (phase10Result_e)res;
}

static phase10Result_e adapterReset(const phase10FixtureConfig_t *config, phase10SpiTransferFn transfer, void *context)
{
    if (config == NULL) {
        return PHASE10_INVALID;
    }

    const ariesLoggerConfig_t prodConfig = {
        .partitionStart = config->partitionStart,
        .partitionEnd = config->partitionEnd,
        .timeoutUs = config->timeoutUs,
        .transactionsPerService = (uint16_t)(config->transactionsPerService > UINT16_MAX
            ? UINT16_MAX
            : config->transactionsPerService),
        .recordingEnabled = config->recordingEnabled,
    };

    return mapResult(ariesLoggerReset(&prodConfig, (ariesSpiTransferFn)transfer, context));
}

static phase10Result_e adapterQueueFlash(const phase10FlashRequest_t *request)
{
    if (request == NULL) {
        return PHASE10_INVALID;
    }

    const ariesFlashRequest_t prodRequest = {
        .operation = (ariesFlashOperation_e)request->operation,
        .offset = request->offset,
        .length = request->length,
        .input = request->input,
        .output = request->output,
    };

    return mapResult(ariesLoggerQueueFlash(&prodRequest));
}

static phase10Result_e adapterService(uint32_t nowUs)
{
    return mapResult(ariesLoggerService(nowUs));
}

static phase10Result_e adapterStartLog(void)
{
    return mapResult(ariesLoggerStartLog());
}

static phase10Result_e adapterAppend(const uint8_t *payload, uint32_t length)
{
    return mapResult(ariesLoggerAppend(payload, length));
}

static phase10Result_e adapterStopLog(void)
{
    return mapResult(ariesLoggerStopLog());
}

static phase10Result_e adapterLogAt(unsigned index, phase10LogInfo_t *info)
{
    if (info == NULL) {
        return PHASE10_INVALID;
    }

    ariesLogInfo_t prodInfo = { 0, 0 };
    const ariesLogResult_e res = ariesLoggerLogAt(index, &prodInfo);
    if (res == ARIES_LOG_OK) {
        info->id = prodInfo.id;
        info->length = prodInfo.length;
    }
    return mapResult(res);
}

static phase10Result_e adapterReadLog(uint32_t id, uint32_t offset, uint8_t *output, uint32_t length, uint32_t *bytesRead)
{
    return mapResult(ariesLoggerReadLog(id, offset, output, length, bytesRead));
}

static const phase10TestApi_t sPhase10TestApi = {
    .reset = adapterReset,
    .queueFlash = adapterQueueFlash,
    .service = adapterService,
    .startLog = adapterStartLog,
    .append = adapterAppend,
    .stopLog = adapterStopLog,
    .logAt = adapterLogAt,
    .readLog = adapterReadLog,
};

const phase10TestApi_t *ariesPhase10LoggerTestApi(void)
{
    return &sPhase10TestApi;
}
