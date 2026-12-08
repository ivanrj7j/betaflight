/*
 * This file is part of Betaflight.
 *
 * Periodic Flight Telemetry Snapshot & Rate-Pacing Adapter for the ARIES
 * SPI3 Binary Flight Logger (pure integer schema, zero FPU operations).
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_ARIES_SPI3_LOGGER

#include "drivers/sensor.h"
#include "fc/runtime_config.h"
#include "flight/aries_logger.h"
#include "flight/failsafe.h"
#if ENABLE_FLIGHT_PLAN
#include "flight/flight_plan_nav.h"
#endif
#include "flight/imu.h"
#include "flight/position.h"
#include "io/gps.h"
#include "sensors/battery.h"
#include "sensors/sensors.h"

static uint32_t s_ariesLoggerLastSampleUs;
static bool s_ariesLoggerLastSampleValid;

static uint8_t compactAriesFlightMode(void)
{
    if (FLIGHT_MODE(FAILSAFE_MODE)) {
        return 7U;
    }
    if (FLIGHT_MODE(GPS_RESCUE_MODE)) {
        return 6U;
    }
    if (FLIGHT_MODE(AUTOPILOT_MODE)) {
        return 5U;
    }
    if (FLIGHT_MODE(POS_HOLD_MODE)) {
        return 4U;
    }
    if (FLIGHT_MODE(ALT_HOLD_MODE)) {
        return 3U;
    }
    if (FLIGHT_MODE(HORIZON_MODE)) {
        return 2U;
    }
    if (FLIGHT_MODE(ANGLE_MODE)) {
        return 1U;
    }
    return 0U;
}

void ariesLoggerPopulateFlightRecord(ariesLogRecord_t *record, uint32_t currentTimeUs)
{
    if (record == NULL) {
        return;
    }
    uint16_t validFlags = ARIES_LOG_VALID_ATTITUDE | ARIES_LOG_VALID_FAILSAFE;
    int16_t vbatCv = 0;
    int16_t currCa = 0;
    int32_t lat1e7 = 0;
    int32_t lon1e7 = 0;
    int32_t altCm = 0;
    uint8_t missionWp = 0U;

    if (isBatteryVoltageConfigured()) {
        const uint16_t vbat = getBatteryVoltage();
        vbatCv = (vbat > (uint16_t)INT16_MAX) ? INT16_MAX : (int16_t)vbat;
        validFlags |= ARIES_LOG_VALID_VBAT;
    }
    if (isAmperageConfigured()) {
        const int32_t ca = getAmperage();
        currCa = (ca < INT16_MIN) ? INT16_MIN : ((ca > INT16_MAX) ? INT16_MAX : (int16_t)ca);
        validFlags |= ARIES_LOG_VALID_CURR;
    }

#ifdef USE_GPS
    if (sensors(SENSOR_GPS)) {
        lat1e7 = gpsSol.llh.lat;
        lon1e7 = gpsSol.llh.lon;
        validFlags |= ARIES_LOG_VALID_POS;
        if (STATE(GPS_FIX)) {
            validFlags |= ARIES_LOG_VALID_GPS_FIX;
            altCm = gpsSol.llh.altCm;
            validFlags |= ARIES_LOG_VALID_ALT;
        }
    }
#endif

    if ((validFlags & ARIES_LOG_VALID_ALT) == 0U && sensors(SENSOR_BARO)) {
        altCm = getEstimatedAltitudeCm();
        validFlags |= ARIES_LOG_VALID_ALT;
    }

#if ENABLE_FLIGHT_PLAN
    if (flightPlanNavIsActive()) {
        missionWp = flightPlanNavGetCurrentIndex();
        validFlags |= ARIES_LOG_VALID_MISSION;
    }
#endif

    *record = (ariesLogRecord_t){
        .recordType = ARIES_LOG_RECORD_MAGIC,
        .version = ARIES_LOG_SCHEMA_VERSION,
        .validFlags = validFlags,
        .timeUs = currentTimeUs,
        .rollDeciDeg = attitude.values.roll,
        .pitchDeciDeg = attitude.values.pitch,
        .yawDeciDeg = attitude.values.yaw,
        .vbatCv = vbatCv,
        .currCa = currCa,
        .flightMode = compactAriesFlightMode(),
        .armedState = ARMING_FLAG(ARMED) ? 1U : 0U,
        .lat1e7 = lat1e7,
        .lon1e7 = lon1e7,
        .altCm = altCm,
        .missionWp = missionWp,
        .failsafePhase = (uint8_t)failsafePhase(),
    };
}

void ariesLoggerTaskResetTiming(void)
{
    s_ariesLoggerLastSampleValid = false;
    s_ariesLoggerLastSampleUs = 0U;
}

void ariesLoggerTaskStep(uint32_t currentTimeUs)
{
    if (ARMING_FLAG(ARMED) && !ariesLoggerIsRecording()) {
        ariesLoggerRetryPendingStart();
    }

    if (ARMING_FLAG(ARMED) && ariesLoggerIsRecording()) {
        const uint32_t samplePeriodUs = ariesLoggerIsBusy() ? 50000U : 20000U;
        if (!s_ariesLoggerLastSampleValid ||
            (uint32_t)(currentTimeUs - s_ariesLoggerLastSampleUs) >= samplePeriodUs) {
            ariesLogRecord_t rec;
            ariesLoggerPopulateFlightRecord(&rec, currentTimeUs);
            (void)ariesLoggerRecordSample(&rec);
            s_ariesLoggerLastSampleUs = currentTimeUs;
            s_ariesLoggerLastSampleValid = true;
        }
    } else {
        s_ariesLoggerLastSampleValid = false;
    }

    (void)ariesLoggerService(currentTimeUs);
    if (ARMING_FLAG(ARMED) && !ariesLoggerIsRecording()) {
        ariesLoggerRetryPendingStart();
    }
}

#endif // USE_ARIES_SPI3_LOGGER
