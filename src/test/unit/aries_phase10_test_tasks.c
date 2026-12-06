#include <stdbool.h>
#include <stdint.h>

#include "../main/platform.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "scheduler/scheduler.h"

PG_REGISTER_WITH_RESET_TEMPLATE(schedulerConfig_t, schedulerConfig, PG_SCHEDULER_CONFIG, 0);
PG_RESET_TEMPLATE(schedulerConfig_t, schedulerConfig,
    .rxRelaxDeterminism = 25,
    .osdRelaxDeterminism = 25,
);

void ariesPhase10TestSystemTask(timeUs_t currentTimeUs);
void ariesPhase10TestGyroTask(timeUs_t currentTimeUs);
void ariesPhase10TestFilterTask(timeUs_t currentTimeUs);
void ariesPhase10TestPidTask(timeUs_t currentTimeUs);
bool ariesPhase10TestRxCheck(timeUs_t currentTimeUs, timeDelta_t currentDeltaTimeUs);
void ariesPhase10TestRxTask(timeUs_t currentTimeUs);
void ariesPhase10TestTelemetryTask(timeUs_t currentTimeUs);
void ariesPhase10TestLoggerTask(timeUs_t currentTimeUs);

task_t tasks[TASK_COUNT];

task_t *getTask(unsigned taskId)
{
    return &tasks[taskId];
}

task_attribute_t task_attributes[TASK_COUNT] = {
    [TASK_SYSTEM] = {
        .taskName = "SYSTEM",
        .taskFunc = ariesPhase10TestSystemTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(10),
        .staticPriority = TASK_PRIORITY_MEDIUM_HIGH,
    },
    [TASK_GYRO] = {
        .taskName = "GYRO",
        .taskFunc = ariesPhase10TestGyroTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(1000),
        .staticPriority = TASK_PRIORITY_REALTIME,
    },
    [TASK_FILTER] = {
        .taskName = "FILTER",
        .taskFunc = ariesPhase10TestFilterTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(1000),
        .staticPriority = TASK_PRIORITY_REALTIME,
    },
    [TASK_PID] = {
        .taskName = "PID",
        .taskFunc = ariesPhase10TestPidTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(1000),
        .staticPriority = TASK_PRIORITY_REALTIME,
    },
    [TASK_RX] = {
        .taskName = "RX",
        .checkFunc = ariesPhase10TestRxCheck,
        .taskFunc = ariesPhase10TestRxTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(50),
        .staticPriority = TASK_PRIORITY_HIGH,
    },
    [TASK_TELEMETRY] = {
        .taskName = "TELEM",
        .taskFunc = ariesPhase10TestTelemetryTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(250),
        .staticPriority = TASK_PRIORITY_LOW,
    },
    [TASK_ARIES_LOGGER] = {
        .taskName = "ARIES_LOG",
        .taskFunc = ariesPhase10TestLoggerTask,
        .desiredPeriodUs = TASK_PERIOD_HZ(100),
        .staticPriority = TASK_PRIORITY_LOW,
    },
};
