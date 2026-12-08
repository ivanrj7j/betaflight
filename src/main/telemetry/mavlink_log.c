/*
 * This file is part of Betaflight.
 *
 * MAVLink Log Transfer Microservice backed by the ARIES SPI3 Flash Logger.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_TELEMETRY_MAVLINK_LOG

#include "common/maths.h"
#include "common/time.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/aries_logger.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

#include "telemetry/mavlink.h"
#include "telemetry/mavlink_log.h"

#ifndef MAVLINK_SYSTEM_ID
#define MAVLINK_SYSTEM_ID    1
#endif
#ifndef MAVLINK_COMPONENT_ID
#define MAVLINK_COMPONENT_ID MAV_COMP_ID_AUTOPILOT1
#endif

#define MAV_LOG_SESSION_IDLE_MS 5000U

typedef enum {
    MAV_LOG_IDLE = 0,
    MAV_LOG_LISTING,
    MAV_LOG_SENDING,
} mavLogState_e;

static struct {
    mavLogState_e state;
    uint8_t partnerSys;
    uint8_t partnerComp;
    timeMs_t lastActivityMs;

    // LOG_REQUEST_LIST cursor
    uint16_t listStartId;
    uint16_t listEndId;
    uint16_t listTotal;
    uint16_t listLastId;
    unsigned listIndex;
    bool listSendEmpty;

    // LOG_REQUEST_DATA stream state
    uint16_t sendLogId;
    uint32_t reqStartOfs;
    uint32_t reqCount;
    uint32_t nextOfs;
    uint32_t bytesRemaining;
    bool sendEofAtEnd;
    bool needTrailingZeroEof;
    bool readInFlight;
    bool chunkReady;
    uint8_t chunkLen;
    uint8_t chunkBuf[MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN];
    uint32_t readBytes;

    // Delayed cancel/erase queued cleanly around any in-flight flash read
    bool cancelReadPending;
    bool erasePending;
    bool storageWarningPending;
    bool pendingNewDataReq;
    uint16_t pendingLogId;
    uint32_t pendingOfs;
    uint32_t pendingCount;
} s_mavLog;

static mavlink_message_t logTxMsg;
static timeMs_t s_lastUpdateMs;

static bool targetIsUs(uint8_t targetSystem, uint8_t targetComponent)
{
    if (targetSystem != 0U && targetSystem != MAVLINK_SYSTEM_ID) {
        return false;
    }
    if (targetComponent != 0U && targetComponent != MAVLINK_COMPONENT_ID) {
        return false;
    }
    return true;
}

static bool senderIsActivePartner(const mavlink_message_t *msg)
{
    return msg->sysid == s_mavLog.partnerSys && msg->compid == s_mavLog.partnerComp;
}

static void clearStreamState(void)
{
    s_mavLog.listSendEmpty = false;
    s_mavLog.sendEofAtEnd = false;
    s_mavLog.needTrailingZeroEof = false;
    s_mavLog.chunkReady = false;
    s_mavLog.chunkLen = 0U;
    s_mavLog.cancelReadPending = false;
    s_mavLog.pendingNewDataReq = false;
    s_mavLog.bytesRemaining = 0U;
}

static bool sendEmptyEofData(uint16_t id, uint32_t ofs)
{
    uint8_t zeros[MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN];
    memset(zeros, 0, sizeof(zeros));
    mavlink_msg_log_data_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
        id, ofs, 0U, zeros);
    return mavlinkTrySendMessage(&logTxMsg, true);
}

static void sendLogStatusText(uint8_t severity, const char *text)
{
    mavlink_msg_statustext_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
        severity, text, 0, 0);
    (void)mavlinkTrySendMessage(&logTxMsg, false);
}

static bool findLogInfoById(uint16_t id, ariesLogInfo_t *outInfo)
{
    const unsigned count = ariesLoggerLogCount();
    for (unsigned i = 0; i < count; i++) {
        ariesLogInfo_t info;
        if (ariesLoggerLogAt(i, &info) == ARIES_LOG_OK && info.id == id) {
            *outInfo = info;
            return true;
        }
    }
    return false;
}

static void configureDataStream(uint16_t id, uint32_t ofs, uint32_t count)
{
    clearStreamState();
    s_mavLog.state = MAV_LOG_SENDING;
    s_mavLog.sendLogId = id;
    s_mavLog.reqStartOfs = ofs;
    s_mavLog.reqCount = count;

    ariesLogInfo_t info;
    if (!ariesLoggerIsStorageReady() || !findLogInfoById(id, &info) ||
        ofs >= info.length || count == 0U) {
        s_mavLog.nextOfs = ofs;
        s_mavLog.bytesRemaining = 0U;
        s_mavLog.sendEofAtEnd = true;
        s_mavLog.needTrailingZeroEof = true;
        return;
    }

    const uint32_t available = info.length - ofs;
    const uint32_t effective = MIN(count, available);
    s_mavLog.nextOfs = ofs;
    s_mavLog.bytesRemaining = effective;
    s_mavLog.sendEofAtEnd = (ofs + effective) >= info.length;
}

static void handleLogRequestList(const mavlink_message_t *msg)
{
    mavlink_log_request_list_t req;
    mavlink_msg_log_request_list_decode(msg, &req);
    if (!targetIsUs(req.target_system, req.target_component)) {
        return;
    }
    if (s_mavLog.state != MAV_LOG_IDLE && !senderIsActivePartner(msg)) {
        return;
    }

    // Ignore exact duplicate list request already in progress from same partner
    if (s_mavLog.state == MAV_LOG_LISTING &&
        s_mavLog.listStartId == req.start && s_mavLog.listEndId == req.end) {
        return;
    }

    clearStreamState();
    s_mavLog.erasePending = false;
    s_mavLog.partnerSys = msg->sysid;
    s_mavLog.partnerComp = msg->compid;
    s_mavLog.lastActivityMs = s_lastUpdateMs;

    if (!ariesLoggerIsStorageReady()) {
        s_mavLog.storageWarningPending = true;
        s_mavLog.state = MAV_LOG_IDLE;
        return;
    }

    s_mavLog.storageWarningPending = false;
    const unsigned count = ariesLoggerLogCount();
    if (count == 0U) {
        s_mavLog.state = MAV_LOG_LISTING;
        s_mavLog.listTotal = 0U;
        s_mavLog.listLastId = 0U;
        s_mavLog.listIndex = 0U;
        s_mavLog.listSendEmpty = true;
        return;
    }

    ariesLogInfo_t lastInfo = { 0, 0 };
    (void)ariesLoggerLogAt(count - 1U, &lastInfo);

    s_mavLog.state = MAV_LOG_LISTING;
    s_mavLog.listStartId = req.start;
    s_mavLog.listEndId = req.end;
    s_mavLog.listTotal = (uint16_t)MIN(count, UINT16_MAX);
    s_mavLog.listLastId = (uint16_t)MIN(lastInfo.id, UINT16_MAX);
    s_mavLog.listIndex = 0U;
    s_mavLog.listSendEmpty = false;
}

static void handleLogRequestData(const mavlink_message_t *msg)
{
    mavlink_log_request_data_t req;
    mavlink_msg_log_request_data_decode(msg, &req);
    if (!targetIsUs(req.target_system, req.target_component)) {
        return;
    }
    if (s_mavLog.state != MAV_LOG_IDLE && !senderIsActivePartner(msg)) {
        return;
    }

    // Deduplicate identical active LOG_REQUEST_DATA retries from the active partner
    if (s_mavLog.state == MAV_LOG_SENDING &&
        s_mavLog.sendLogId == req.id &&
        s_mavLog.reqStartOfs == req.ofs &&
        s_mavLog.reqCount == req.count &&
        !s_mavLog.pendingNewDataReq) {
        s_mavLog.lastActivityMs = s_lastUpdateMs;
        return;
    }

    s_mavLog.erasePending = false;
    s_mavLog.partnerSys = msg->sysid;
    s_mavLog.partnerComp = msg->compid;
    s_mavLog.lastActivityMs = s_lastUpdateMs;

    if (s_mavLog.readInFlight) {
        // Keep existing read buffer untouched until aries_logger finishes its SPI read
        s_mavLog.state = MAV_LOG_SENDING;
        s_mavLog.cancelReadPending = true;
        s_mavLog.pendingNewDataReq = true;
        s_mavLog.pendingLogId = req.id;
        s_mavLog.pendingOfs = req.ofs;
        s_mavLog.pendingCount = req.count;
        return;
    }

    configureDataStream(req.id, req.ofs, req.count);
}

static void handleLogErase(const mavlink_message_t *msg)
{
    mavlink_log_erase_t req;
    mavlink_msg_log_erase_decode(msg, &req);
    if (!targetIsUs(req.target_system, req.target_component)) {
        return;
    }
    if (s_mavLog.state != MAV_LOG_IDLE && !senderIsActivePartner(msg)) {
        return;
    }

    if (ARMING_FLAG(ARMED) || ariesLoggerIsRecording()) {
        sendLogStatusText(MAV_SEVERITY_WARNING, "Log erase denied: armed");
        return;
    }

    s_mavLog.partnerSys = msg->sysid;
    s_mavLog.partnerComp = msg->compid;
    s_mavLog.lastActivityMs = s_lastUpdateMs;

    clearStreamState();
    s_mavLog.state = MAV_LOG_IDLE;

    if (s_mavLog.readInFlight) {
        s_mavLog.cancelReadPending = true;
        s_mavLog.erasePending = true;
        return;
    }

    if (ariesLoggerEraseAllLogs() == ARIES_LOG_BUSY) {
        s_mavLog.erasePending = true;
    }
}

static void handleLogRequestEnd(const mavlink_message_t *msg)
{
    mavlink_log_request_end_t req;
    mavlink_msg_log_request_end_decode(msg, &req);
    if (!targetIsUs(req.target_system, req.target_component)) {
        return;
    }
    if (s_mavLog.state != MAV_LOG_IDLE && !senderIsActivePartner(msg)) {
        return;
    }

    clearStreamState();
    s_mavLog.erasePending = false;
    if (s_mavLog.readInFlight) {
        s_mavLog.cancelReadPending = true;
    }
    s_mavLog.state = MAV_LOG_IDLE;
}

static void serviceListing(timeMs_t nowMs)
{
    if (s_mavLog.listSendEmpty) {
        mavlink_msg_log_entry_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
            0U, 0U, 0U, 0U, 0U);
        if (mavlinkTrySendMessage(&logTxMsg, true)) {
            s_mavLog.listSendEmpty = false;
            s_mavLog.state = MAV_LOG_IDLE;
            s_mavLog.lastActivityMs = nowMs;
        }
        return;
    }

    if (s_mavLog.listStartId > s_mavLog.listEndId) {
        s_mavLog.state = MAV_LOG_IDLE;
        return;
    }

    while (s_mavLog.listIndex < s_mavLog.listTotal) {
        ariesLogInfo_t info;
        if (ariesLoggerLogAt(s_mavLog.listIndex, &info) != ARIES_LOG_OK) {
            s_mavLog.state = MAV_LOG_IDLE;
            return;
        }
        if (info.id >= s_mavLog.listStartId && info.id <= s_mavLog.listEndId) {
            mavlink_msg_log_entry_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
                (uint16_t)MIN(info.id, UINT16_MAX),
                s_mavLog.listTotal,
                s_mavLog.listLastId,
                0U,
                info.length);
            if (!mavlinkTrySendMessage(&logTxMsg, true)) {
                return;
            }
            s_mavLog.lastActivityMs = nowMs;
        }
        s_mavLog.listIndex++;
    }

    s_mavLog.state = MAV_LOG_IDLE;
}

static bool sendReadyChunk(timeMs_t nowMs)
{
    mavlink_msg_log_data_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
        s_mavLog.sendLogId, s_mavLog.nextOfs, s_mavLog.chunkLen, s_mavLog.chunkBuf);
    if (!mavlinkTrySendMessage(&logTxMsg, true)) {
        return false;
    }

    const uint8_t sentLen = s_mavLog.chunkLen;
    s_mavLog.nextOfs += sentLen;
    s_mavLog.bytesRemaining -= sentLen;
    s_mavLog.chunkReady = false;
    s_mavLog.chunkLen = 0U;
    s_mavLog.lastActivityMs = nowMs;

    if (s_mavLog.bytesRemaining == 0U) {
        if (s_mavLog.sendEofAtEnd && sentLen == MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
            s_mavLog.needTrailingZeroEof = true;
        } else {
            s_mavLog.state = MAV_LOG_IDLE;
        }
    }
    return true;
}

static void serviceSending(timeMs_t nowMs)
{
    if (s_mavLog.chunkReady) {
        if (!sendReadyChunk(nowMs)) {
            return;
        }
        if (s_mavLog.state != MAV_LOG_SENDING) {
            return;
        }
    }

    if (s_mavLog.bytesRemaining == 0U) {
        if (s_mavLog.needTrailingZeroEof) {
            if (!sendEmptyEofData(s_mavLog.sendLogId, s_mavLog.nextOfs)) {
                return;
            }
            s_mavLog.needTrailingZeroEof = false;
            s_mavLog.lastActivityMs = nowMs;
        }
        s_mavLog.state = MAV_LOG_IDLE;
        return;
    }

    if (ariesLoggerIsBusy()) {
        return;
    }

    const uint32_t nextChunk = MIN(s_mavLog.bytesRemaining, (uint32_t)MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN);
    memset(s_mavLog.chunkBuf, 0, sizeof(s_mavLog.chunkBuf));
    s_mavLog.readBytes = UINT32_MAX;

    const ariesLogResult_e res = ariesLoggerReadLog(s_mavLog.sendLogId, s_mavLog.nextOfs,
        s_mavLog.chunkBuf, nextChunk, &s_mavLog.readBytes);
    if (res == ARIES_LOG_OK) {
        s_mavLog.readInFlight = true;
        s_mavLog.lastActivityMs = nowMs;
    } else if (res != ARIES_LOG_BUSY) {
        clearStreamState();
        s_mavLog.state = MAV_LOG_IDLE;
    }
}

void mavLogInit(void)
{
    memset(&s_mavLog, 0, sizeof(s_mavLog));
    s_lastUpdateMs = millis();
}

void mavLogReset(void)
{
    // Wait safely for any active flash read pointer before clearing buffers
    if (s_mavLog.readInFlight) {
        clearStreamState();
        s_mavLog.erasePending = false;
        s_mavLog.cancelReadPending = true;
        s_mavLog.state = MAV_LOG_IDLE;
        return;
    }
    mavLogInit();
}

bool mavLogHandleMessage(const mavlink_message_t *msg)
{
    if (msg == NULL) {
        return false;
    }

    switch (msg->msgid) {
    case MAVLINK_MSG_ID_LOG_REQUEST_LIST:
        handleLogRequestList(msg);
        return true;
    case MAVLINK_MSG_ID_LOG_REQUEST_DATA:
        handleLogRequestData(msg);
        return true;
    case MAVLINK_MSG_ID_LOG_ERASE:
        handleLogErase(msg);
        return true;
    case MAVLINK_MSG_ID_LOG_REQUEST_END:
        handleLogRequestEnd(msg);
        return true;
    default:
        return false;
    }
}

void mavLogUpdate(timeMs_t nowMs)
{
    s_lastUpdateMs = nowMs;

    if (s_mavLog.readInFlight) {
        if (ariesLoggerIsBusy()) {
            return;
        }
        s_mavLog.readInFlight = false;
        if (s_mavLog.cancelReadPending) {
            s_mavLog.cancelReadPending = false;
            if (s_mavLog.pendingNewDataReq) {
                const uint16_t id = s_mavLog.pendingLogId;
                const uint32_t ofs = s_mavLog.pendingOfs;
                const uint32_t cnt = s_mavLog.pendingCount;
                configureDataStream(id, ofs, cnt);
            } else {
                clearStreamState();
                s_mavLog.state = MAV_LOG_IDLE;
            }
        } else if (s_mavLog.readBytes == UINT32_MAX || s_mavLog.readBytes == 0U ||
                   s_mavLog.readBytes > MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
            clearStreamState();
            s_mavLog.state = MAV_LOG_IDLE;
            return;
        } else {
            s_mavLog.chunkLen = (uint8_t)s_mavLog.readBytes;
            if (s_mavLog.chunkLen < MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
                memset(s_mavLog.chunkBuf + s_mavLog.chunkLen, 0,
                    MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN - s_mavLog.chunkLen);
            }
            s_mavLog.chunkReady = true;
            s_mavLog.lastActivityMs = nowMs;
        }
    }

    if (s_mavLog.storageWarningPending) {
        mavlink_msg_statustext_pack(MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &logTxMsg,
            MAV_SEVERITY_WARNING, "Log storage unavailable", 0, 0);
        if (mavlinkTrySendMessage(&logTxMsg, false)) {
            s_mavLog.storageWarningPending = false;
        }
    }

    if (s_mavLog.erasePending) {
        if (ARMING_FLAG(ARMED) || ariesLoggerIsRecording()) {
            s_mavLog.erasePending = false;
        } else if (!ariesLoggerIsBusy()) {
            const ariesLogResult_e res = ariesLoggerEraseAllLogs();
            if (res != ARIES_LOG_BUSY) {
                s_mavLog.erasePending = false;
            }
        }
    }

    if (s_mavLog.state != MAV_LOG_IDLE &&
        (timeMs_t)(nowMs - s_mavLog.lastActivityMs) >= MAV_LOG_SESSION_IDLE_MS) {
        clearStreamState();
        s_mavLog.state = MAV_LOG_IDLE;
    }

    if (s_mavLog.state == MAV_LOG_LISTING) {
        serviceListing(nowMs);
    } else if (s_mavLog.state == MAV_LOG_SENDING) {
        serviceSending(nowMs);
    }
}

#endif // ENABLE_TELEMETRY_MAVLINK_LOG
