/*
 * This file is part of Betaflight.
 *
 * MAVLink Log Transfer Microservice (LOG_REQUEST_LIST / LOG_ENTRY /
 * LOG_REQUEST_DATA / LOG_DATA / LOG_ERASE / LOG_REQUEST_END) backed by
 * flight/aries_logger.
 */

#pragma once

#include <stdbool.h>

#include "common/time.h"

#if ENABLE_TELEMETRY_MAVLINK_LOG

#ifndef MAVLINK_MAX_PAYLOAD_LEN
typedef struct __mavlink_message mavlink_message_t;
#endif

void mavLogInit(void);
void mavLogReset(void);
bool mavLogHandleMessage(const mavlink_message_t *msg);
void mavLogUpdate(timeMs_t nowMs);

#endif // ENABLE_TELEMETRY_MAVLINK_LOG
