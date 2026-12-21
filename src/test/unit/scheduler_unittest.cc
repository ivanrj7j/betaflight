/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>

extern "C" {
    #include "drivers/accgyro/accgyro.h"
    #include "platform.h"
    #include "scheduler/scheduler.h"
    #include "scheduler_stubs.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

const int TEST_GYRO_SAMPLE_HZ = 8000;
const int TEST_GYRO_SAMPLE_TIME = 10;
const int TEST_FILTERING_TIME = 40;
const int TEST_PID_LOOP_TIME = 58;
const int TEST_UPDATE_ACCEL_TIME = 32;
const int TEST_UPDATE_ATTITUDE_TIME = 28;
const int TEST_HANDLE_SERIAL_TIME = 30;
const int TEST_UPDATE_BATTERY_TIME = 1;
const int TEST_UPDATE_RX_CHECK_TIME = 34;
const int TEST_UPDATE_RX_MAIN_TIME = 1;
const int TEST_IMU_UPDATE_TIME = 5;
const int TEST_DISPATCH_TIME = 200;
const int TEST_UPDATE_OSD_CHECK_TIME = 5;
const int TEST_UPDATE_OSD_TIME = 30;

#define TASK_COUNT_UNITTEST (TASK_BATTERY_VOLTAGE + 1)
#define TASK_PERIOD_HZ(hz) (1000000 / (hz))

extern "C" {
    extern task_t * unittest_scheduler_selectedTask;
    extern uint8_t unittest_scheduler_selectedTaskDynPrio;
    timeDelta_t unittest_scheduler_taskRequiredTimeUs;
    bool taskGyroRan = false;
    bool taskFilterRan = false;
    bool taskPidRan = false;
    bool taskFilterReady = false;
    bool taskPidReady = false;
    uint8_t activePidLoopDenom = 1;

    int16_t debug[1];
    uint8_t debugMode = 0;

    uint32_t testRxFrameCheckCount = 0;
    timeUs_t testRxFrameCheckLastTimeUs = 0;
    uint32_t testFailsafeDataPeriodCount = 0;
    uint32_t testFailsafeUpdateStateCount = 0;

    void rxFrameCheck(timeUs_t currentTimeUs, timeDelta_t)
    {
        testRxFrameCheckCount++;
        testRxFrameCheckLastTimeUs = currentTimeUs;
    }

    // set up micros() to simulate time
    uint32_t simulatedTime = 0;
    uint32_t micros(void) { return simulatedTime; }
    uint32_t millis(void) { return simulatedTime/1000; } // Note simplistic mapping suitable only for short unit tests
    int32_t clockCyclesToMicros(int32_t x) { return x/10;}
    int32_t clockCyclesTo10thMicros(int32_t x) { return x;}
    int32_t clockCyclesTo100thMicros(int32_t x) { return x * 10;}
    uint32_t clockMicrosToCycles(uint32_t x) { return x*10;}
    uint32_t getCycleCounter(void) {return simulatedTime * 10;}

    // set up tasks to take a simulated representative time to execute
    bool gyroFilterReady(void) { return taskFilterReady; }
    gyroDev_t gyro;
    gyroDev_t *gyroActiveDev(void) { return &gyro; }
    bool pidLoopReady(void) { return taskPidReady; }
    void failsafeCheckDataFailurePeriod(void) { testFailsafeDataPeriodCount++; }
    void failsafeUpdateState(void) { testFailsafeUpdateStateCount++; }
    void taskGyroSample(timeUs_t) { simulatedTime += TEST_GYRO_SAMPLE_TIME; taskGyroRan = true; }
    void taskFiltering(timeUs_t) { simulatedTime += TEST_FILTERING_TIME; taskFilterRan = true; }
    void taskMainPidLoop(timeUs_t) { simulatedTime += TEST_PID_LOOP_TIME; taskPidRan = true; }
    void taskUpdateAccelerometer(timeUs_t) { simulatedTime += TEST_UPDATE_ACCEL_TIME; }
    void taskHandleSerial(timeUs_t) { simulatedTime += TEST_HANDLE_SERIAL_TIME; }
    void taskUpdateBatteryVoltage(timeUs_t) { simulatedTime += TEST_UPDATE_BATTERY_TIME; }
    bool rxUpdateCheck(timeUs_t, timeDelta_t) { simulatedTime += TEST_UPDATE_RX_CHECK_TIME; return false; }
    void taskUpdateRxMain(timeUs_t) { simulatedTime += TEST_UPDATE_RX_MAIN_TIME; }
    void imuUpdateAttitude(timeUs_t) { simulatedTime += TEST_IMU_UPDATE_TIME; }
    void dispatchProcess(timeUs_t) { simulatedTime += TEST_DISPATCH_TIME; }
    bool osdUpdateCheck(timeUs_t, timeDelta_t) { simulatedTime += TEST_UPDATE_OSD_CHECK_TIME; return false; }
    void osdUpdate(timeUs_t) { simulatedTime += TEST_UPDATE_OSD_TIME; }

    void resetGyroTaskTestFlags(void) {
        taskGyroRan = false;
        taskFilterRan = false;
        taskPidRan = false;
        taskFilterReady = false;
        taskPidReady = false;
    }

    extern int taskQueueSize;
    extern task_t* taskQueueArray[];

    extern void queueClear(void);
    extern bool queueContains(const task_t *task);
    extern bool queueAdd(task_t *task);
    extern bool queueRemove(task_t *task);
    extern task_t *queueFirst(void);
    extern task_t *queueNext(void);

    task_t tasks[TASK_COUNT];

    task_t *getTask(unsigned taskId)
    {
        return &tasks[taskId];
    }
}

TEST(SchedulerUnittest, SetupTasks)
{
    for (int i = 0; i < TASK_COUNT; ++i) {
        tasks[i].attribute = &task_attributes[i];
    }
}


TEST(SchedulerUnittest, TestPriorites)
{
    EXPECT_EQ(TASK_PRIORITY_MEDIUM_HIGH, tasks[TASK_SYSTEM].attribute->staticPriority);
    EXPECT_EQ(TASK_PRIORITY_REALTIME, tasks[TASK_GYRO].attribute->staticPriority);
    EXPECT_EQ(TASK_PRIORITY_MEDIUM, tasks[TASK_ACCEL].attribute->staticPriority);
    EXPECT_EQ(TASK_PRIORITY_LOW, tasks[TASK_SERIAL].attribute->staticPriority);
    EXPECT_EQ(TASK_PRIORITY_MEDIUM, tasks[TASK_BATTERY_VOLTAGE].attribute->staticPriority);
}

TEST(SchedulerUnittest, TestQueueInit)
{
    queueClear();
    EXPECT_EQ(0, taskQueueSize);
    EXPECT_EQ(0, queueFirst());
    EXPECT_EQ(0, queueNext());
    for (int ii = 0; ii <= TASK_COUNT; ++ii) {
        EXPECT_EQ(0, taskQueueArray[ii]);
    }
}

task_t *deadBeefPtr = reinterpret_cast<task_t*>(0xDEADBEEF);

TEST(SchedulerUnittest, TestQueue)
{
    queueClear();
    taskQueueArray[TASK_COUNT + 1] = deadBeefPtr;

    queueAdd(&tasks[TASK_SYSTEM]); // TASK_PRIORITY_MEDIUM_HIGH
    EXPECT_EQ(1, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_SYSTEM], queueFirst());
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);

    queueAdd(&tasks[TASK_SERIAL]); // TASK_PRIORITY_LOW
    EXPECT_EQ(2, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_SYSTEM], queueFirst());
    EXPECT_EQ(&tasks[TASK_SERIAL], queueNext());
    EXPECT_EQ(NULL, queueNext());
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);

    queueAdd(&tasks[TASK_BATTERY_VOLTAGE]); // TASK_PRIORITY_MEDIUM
    EXPECT_EQ(3, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_SYSTEM], queueFirst());
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], queueNext());
    EXPECT_EQ(&tasks[TASK_SERIAL], queueNext());
    EXPECT_EQ(NULL, queueNext());
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);

    queueAdd(&tasks[TASK_RX]); // TASK_PRIORITY_HIGH
    EXPECT_EQ(4, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_RX], queueFirst());
    EXPECT_EQ(&tasks[TASK_SYSTEM], queueNext());
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], queueNext());
    EXPECT_EQ(&tasks[TASK_SERIAL], queueNext());
    EXPECT_EQ(NULL, queueNext());
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);

    queueRemove(&tasks[TASK_SYSTEM]); // TASK_PRIORITY_HIGH
    EXPECT_EQ(3, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_RX], queueFirst());
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], queueNext());
    EXPECT_EQ(&tasks[TASK_SERIAL], queueNext());
    EXPECT_EQ(NULL, queueNext());
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);
}

TEST(SchedulerUnittest, TestQueueAddAndRemove)
{
    queueClear();
    taskQueueArray[TASK_COUNT + 1] = deadBeefPtr;

    // fill up the queue
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        const bool added = queueAdd(&tasks[taskId]);
        EXPECT_TRUE(added);
        EXPECT_EQ(taskId + 1, taskQueueSize);
        EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);
    }
    // double check end of queue
    EXPECT_EQ(TASK_COUNT, taskQueueSize);
    EXPECT_NE(static_cast<task_t*>(0), taskQueueArray[TASK_COUNT - 1]); // last item was indeed added to queue
    EXPECT_EQ(NULL, taskQueueArray[TASK_COUNT]); // null pointer at end of queue is preserved
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]); // there hasn't been an out by one error

    // and empty it again
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        const bool removed = queueRemove(&tasks[taskId]);
        EXPECT_TRUE(removed);
        EXPECT_EQ(TASK_COUNT - taskId - 1, taskQueueSize);
        EXPECT_EQ(NULL, taskQueueArray[TASK_COUNT - taskId]);
        EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]);
    }

    // double check size and end of queue
    EXPECT_EQ(0, taskQueueSize); // queue is indeed empty
    EXPECT_EQ(NULL, taskQueueArray[0]); // there is a null pointer at the end of the queueu
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT + 1]); // no accidental overwrites past end of queue
}

TEST(SchedulerUnittest, TestQueueArray)
{
    // test there are no "out by one" errors or buffer overruns when items are added and removed
    queueClear();
    taskQueueArray[TASK_COUNT_UNITTEST + 1] = deadBeefPtr; // note, must set deadBeefPtr after queueClear

    unsigned enqueuedTasks = 0;
    EXPECT_EQ(enqueuedTasks, taskQueueSize);

    for (int taskId = 0; taskId < TASK_COUNT_UNITTEST - 1; ++taskId) {
        if (tasks[taskId].attribute->taskFunc) {
            setTaskEnabled(static_cast<taskId_e>(taskId), true);
            enqueuedTasks++;
            EXPECT_EQ(enqueuedTasks, taskQueueSize);
            EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);
        }
    }

    EXPECT_NE(static_cast<task_t*>(0), taskQueueArray[enqueuedTasks - 1]);
    const task_t *lastTaskPrev = taskQueueArray[enqueuedTasks - 1];
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    setTaskEnabled(TASK_SYSTEM, false);
    EXPECT_EQ(enqueuedTasks - 1, taskQueueSize);
    EXPECT_EQ(lastTaskPrev, taskQueueArray[enqueuedTasks - 2]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks - 1]); // NULL at end of queue
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    taskQueueArray[enqueuedTasks - 1] = 0;
    setTaskEnabled(TASK_SYSTEM, true);
    EXPECT_EQ(enqueuedTasks, taskQueueSize);
    EXPECT_EQ(lastTaskPrev, taskQueueArray[enqueuedTasks - 1]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    taskInfo_t taskInfo;
    getTaskInfo(static_cast<taskId_e>(enqueuedTasks + 1), &taskInfo);
    EXPECT_FALSE(taskInfo.isEnabled);
    setTaskEnabled(static_cast<taskId_e>(enqueuedTasks), true);
    EXPECT_EQ(enqueuedTasks, taskQueueSize);
    EXPECT_EQ(lastTaskPrev, taskQueueArray[enqueuedTasks - 1]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]); // check no buffer overrun
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    setTaskEnabled(TASK_SYSTEM, false);
    EXPECT_EQ(enqueuedTasks - 1, taskQueueSize);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    setTaskEnabled(TASK_ACCEL, false);
    EXPECT_EQ(enqueuedTasks - 2, taskQueueSize);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks - 1]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);

    setTaskEnabled(TASK_BATTERY_VOLTAGE, false);
    EXPECT_EQ(enqueuedTasks - 2, taskQueueSize);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks - 2]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks - 1]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks]);
    EXPECT_EQ(NULL, taskQueueArray[enqueuedTasks + 1]);
    EXPECT_EQ(deadBeefPtr, taskQueueArray[TASK_COUNT_UNITTEST + 1]);
}

TEST(SchedulerUnittest, TestSchedulerInit)
{
    schedulerInit();
    EXPECT_EQ(1, taskQueueSize);
    EXPECT_EQ(&tasks[TASK_SYSTEM], queueFirst());
}

TEST(SchedulerUnittest, TestScheduleEmptyQueue)
{
    queueClear();
    simulatedTime = 4000;
    // run the with an empty queue
    scheduler();
    EXPECT_EQ(NULL, unittest_scheduler_selectedTask);
}

TEST(SchedulerUnittest, TestSingleTask)
{
    schedulerInit();
    // disable all tasks except TASK_ACCEL
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    setTaskEnabled(TASK_ACCEL, true);
    tasks[TASK_ACCEL].lastExecutedAtUs = 1000;
    tasks[TASK_ACCEL].lastStatsAtUs = 1000;
    simulatedTime = 2050;
    // run the scheduler and check the task has executed
    scheduler();
    EXPECT_NE(unittest_scheduler_selectedTask, static_cast<task_t*>(0));
    EXPECT_EQ(unittest_scheduler_selectedTask, &tasks[TASK_ACCEL]);
    EXPECT_EQ(1050, tasks[TASK_ACCEL].taskLatestDeltaTimeUs);
    EXPECT_EQ(2050, tasks[TASK_ACCEL].lastExecutedAtUs);
    EXPECT_EQ(TEST_UPDATE_ACCEL_TIME, tasks[TASK_ACCEL].totalExecutionTimeUs);
    // task has run, so its dynamic priority should have been set to zero
    EXPECT_EQ(0, tasks[TASK_GYRO].dynamicPriority);
}

TEST(SchedulerUnittest, TestTwoTasks)
{
    // disable all tasks except TASK_ACCEL and TASK_ATTITUDE
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    setTaskEnabled(TASK_ACCEL, true);
    setTaskEnabled(TASK_ATTITUDE, true);

    // set it up so that TASK_ACCEL ran just before TASK_ATTITUDE
    static const uint32_t startTime = 4000;
    simulatedTime = startTime;
    tasks[TASK_ACCEL].lastExecutedAtUs = simulatedTime;
    tasks[TASK_ATTITUDE].lastExecutedAtUs = tasks[TASK_ACCEL].lastExecutedAtUs - TEST_UPDATE_ATTITUDE_TIME;
    EXPECT_EQ(0, tasks[TASK_ATTITUDE].taskAgePeriods);
    // run the scheduler
    scheduler();
    // no tasks should have run, since neither task's desired time has elapsed
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    // NOTE:
    // TASK_ACCEL    desiredPeriodUs is 1000 microseconds
    // TASK_ATTITUDE desiredPeriodUs is 10000 microseconds
    // 500 microseconds later
    simulatedTime += 500;
    // no tasks should run, since neither task's desired time has elapsed
    scheduler();
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    // 500 microseconds later, TASK_ACCEL desiredPeriodUs has elapsed
    simulatedTime += 500;
    // TASK_ACCEL should now run
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(5000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    scheduler();
    // TASK_ACCEL should run again
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);

    scheduler();
    // No task should have run
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    simulatedTime = startTime + 10500; // TASK_ACCEL and TASK_ATTITUDE desiredPeriodUss have elapsed
    // of the two TASK_ACCEL should run first
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    // and finally TASK_ATTITUDE should now run
    scheduler();
    EXPECT_EQ(&tasks[TASK_ATTITUDE], unittest_scheduler_selectedTask);
}

TEST(SchedulerUnittest, TestPriorityBump)
{
    // disable all tasks except TASK_ACCEL and TASK_ATTITUDE
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    setTaskEnabled(TASK_ACCEL, true);
    setTaskEnabled(TASK_DISPATCH, true);

    // Both tasks have an update rate of 1kHz, but TASK_DISPATCH has TASK_PRIORITY_HIGH whereas TASK_ACCEL has TASK_PRIORITY_MEDIUM
    static const uint32_t startTime = 4000;
    simulatedTime = startTime;
    tasks[TASK_ACCEL].lastExecutedAtUs = simulatedTime;
    tasks[TASK_DISPATCH].lastExecutedAtUs = tasks[TASK_ACCEL].lastExecutedAtUs;
    EXPECT_EQ(0, tasks[TASK_DISPATCH].taskAgePeriods);

    // Set expectation for execution time of TEST_DISPATCH_TIME us
    tasks[TASK_DISPATCH].anticipatedExecutionTime = TEST_DISPATCH_TIME << TASK_EXEC_TIME_SHIFT;

    // run the scheduler
    scheduler();
    // no tasks should have run, since neither task's desired time has elapsed
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    // NOTE:
    // TASK_ACCEL    desiredPeriodUs is 1000 microseconds
    // TASK_DISPATCH desiredPeriodUs is 1000 microseconds
    // 500 microseconds later
    simulatedTime += 500;
    // no tasks should run, since neither task's desired time has elapsed
    scheduler();
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    // 500 microseconds later, 1000 desiredPeriodUs has elapsed
    simulatedTime += 500;
    // TASK_ACCEL should now run as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(5000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    // TASK_ACCEL should now run as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(6000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    // TASK_ACCEL should now run as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(7000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    // TASK_ACCEL should now run as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(8000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    // TASK_ACCEL should now run as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(9000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);

    // TASK_DISPATCH has aged whilst not being run
    EXPECT_EQ(5, tasks[TASK_DISPATCH].taskAgePeriods);
    simulatedTime += 1000 - TEST_UPDATE_ACCEL_TIME;
    // TASK_TASK_DISPATCH should now run as the scheduler is on its eighth loop. Note that this is affected by prior test count.
    scheduler();
    EXPECT_EQ(&tasks[TASK_DISPATCH], unittest_scheduler_selectedTask);
    EXPECT_EQ(10000 + TEST_DISPATCH_TIME, simulatedTime);
    // TASK_DISPATCH still hasn't been executed
    EXPECT_EQ(6, tasks[TASK_DISPATCH].taskAgePeriods);

    simulatedTime += 1000 - TEST_DISPATCH_TIME;
    // TASK_ACCEL should now run again as there is not enough time to run the higher priority TASK_DISPATCH
    scheduler();
    EXPECT_EQ(&tasks[TASK_ACCEL], unittest_scheduler_selectedTask);
    EXPECT_EQ(11000 + TEST_UPDATE_ACCEL_TIME, simulatedTime);
}

TEST(SchedulerUnittest, TestGyroTask)
{
    static const uint32_t startTime = 4000;

    // enable the gyro
    schedulerEnableGyro();

    // disable all tasks except TASK_GYRO, TASK_FILTER and TASK_PID
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    setTaskEnabled(TASK_GYRO, true);
    setTaskEnabled(TASK_FILTER, true);
    setTaskEnabled(TASK_PID, true);

    // First set it up so TASK_GYRO just ran
    simulatedTime = startTime;
    tasks[TASK_GYRO].lastExecutedAtUs = simulatedTime;
    // reset the flags
    resetGyroTaskTestFlags();

    // run the scheduler
    scheduler();
    // no tasks should have run
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);
    // also the gyro, filter and PID task indicators should be false
    EXPECT_FALSE(taskGyroRan);
    EXPECT_FALSE(taskFilterRan);
    EXPECT_FALSE(taskPidRan);

    /* Test the gyro task running but not triggering the filtering or PID */
    // set the TASK_GYRO last executed time to be one period earlier
    simulatedTime = startTime;
    tasks[TASK_GYRO].lastExecutedAtUs = simulatedTime - TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ);

    // reset the flags
    resetGyroTaskTestFlags();

    // run the scheduler
    scheduler();

    // the gyro task indicator should be true and the TASK_FILTER and TASK_PID indicators should be false
    EXPECT_TRUE(taskGyroRan);
    EXPECT_FALSE(taskFilterRan);
    EXPECT_FALSE(taskPidRan);
    // expect that no other tasks other than TASK_GYRO should have run
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    /* Test the gyro task running and triggering the filtering task */
    // set the TASK_GYRO last executed time to be one period earlier
    simulatedTime = startTime;
    tasks[TASK_GYRO].lastExecutedAtUs = simulatedTime - TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ);

    // reset the flags
    resetGyroTaskTestFlags();
    taskFilterReady = true;

    // run the scheduler
    scheduler();
    // the gyro and filter task indicators should be true and TASK_PID indicator should be false
    EXPECT_TRUE(taskGyroRan);
    EXPECT_TRUE(taskFilterRan);
    EXPECT_FALSE(taskPidRan);
    // expect that no other tasks other tasks should have run
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);

    /* Test the gyro task running and triggering the PID task */
    // set the TASK_GYRO last executed time to be one period earlier
    simulatedTime = startTime;
    tasks[TASK_GYRO].lastExecutedAtUs = simulatedTime - TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ);

    // reset the flags
    resetGyroTaskTestFlags();
    taskPidReady = true;

    // run the scheduler
    scheduler();
    // the gyro and PID task indicators should be true and TASK_FILTER indicator should be false
    EXPECT_TRUE(taskGyroRan);
    EXPECT_FALSE(taskFilterRan);
    EXPECT_TRUE(taskPidRan);
    // expect that no other tasks other tasks should have run
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);
}

TEST(SchedulerUnittest, TestNoGyroRxFrameAndFailsafeCadence)
{
    schedulerInit();

    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    setTaskEnabled(TASK_SYSTEM, true);
    setTaskEnabled(TASK_RX, true);

    simulatedTime = 10000;
    tasks[TASK_SYSTEM].lastExecutedAtUs = simulatedTime;
    tasks[TASK_RX].lastExecutedAtUs = simulatedTime;

    testRxFrameCheckCount = 0;
    testRxFrameCheckLastTimeUs = 0;
    testFailsafeDataPeriodCount = 0;
    testFailsafeUpdateStateCount = 0;

    // Step across 25 ms in 100 us main-loop iterations with gyro disabled.
    // The scheduler must service rxFrameCheck() on a bounded cadence near the
    // 4 ms RC period (without tight-loop spinning every 100 us) and run
    // periodic failsafe checks at > PERIOD_RXDATA_FAILURE (10 ms).
    for (int step = 0; step < 250; ++step) {
        simulatedTime += 100;
        scheduler();
    }

    EXPECT_GE(testRxFrameCheckCount, 6u);
    EXPECT_LE(testRxFrameCheckCount, 26u);
    EXPECT_GE(testFailsafeDataPeriodCount, 2u);
    EXPECT_EQ(testFailsafeDataPeriodCount, testFailsafeUpdateStateCount);

    // Disabling TASK_RX stops no-gyro rxFrameCheck polling cleanly.
    setTaskEnabled(TASK_RX, false);
    testRxFrameCheckCount = 0;
    for (int step = 0; step < 200; ++step) {
        simulatedTime += 100;
        scheduler();
    }
    EXPECT_EQ(0u, testRxFrameCheckCount);
}

// =============================================================================
// Runtime Concurrency Audit Batch 1 — RT1-04 (Post-Realtime Deadline Comparison)
// =============================================================================

namespace {

void prepareRt104GyroAndBattery(uint32_t gyroLastUs, uint32_t nowUs)
{
    schedulerInit();
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    rescheduleTask(TASK_GYRO, TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ)); // 125 us = 1250 cycles
    schedulerEnableGyro();
    gyro.gyroModeSPI = GYRO_EXTI_NO_INT;
    resetGyroTaskTestFlags();

    tasks[TASK_GYRO].lastExecutedAtUs = gyroLastUs;
    tasks[TASK_GYRO].lastStatsAtUs = gyroLastUs;

    tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs = static_cast<uint32_t>(nowUs - 30000U);
    tasks[TASK_BATTERY_VOLTAGE].lastStatsAtUs = static_cast<uint32_t>(nowUs - 30000U);
    tasks[TASK_BATTERY_VOLTAGE].dynamicPriority = 0;
    tasks[TASK_BATTERY_VOLTAGE].taskAgePeriods = 0;
    tasks[TASK_BATTERY_VOLTAGE].anticipatedExecutionTime = 1 << TASK_EXEC_TIME_SHIFT;

    setTaskEnabled(TASK_GYRO, true);
    setTaskEnabled(TASK_FILTER, true);
    setTaskEnabled(TASK_PID, true);
    setTaskEnabled(TASK_BATTERY_VOLTAGE, true);

    simulatedTime = nowUs;
}

} // namespace

TEST(SchedulerUnittest, AuditRt1_04_BackgroundTaskRunsOnFirstOpportunityAfterGyroWithBudget)
{
    // Arrange: Gyro is due at 4125 us (125 us after 4000 us). Running TASK_GYRO
    // takes 10 us -> 4135 us, leaving 115 us before the next release at 4250 us.
    // Overdue TASK_BATTERY_VOLTAGE needs ~1 us (well inside 115 us).
    prepareRt104GyroAndBattery(4000, 4125);

    // Act: Single scheduler invocation services TASK_GYRO and then checks background admission.
    scheduler();

    // Assert: Must compare remaining time against the NEXT gyro release (4250 us),
    // not the already-serviced 4125 us release, so TASK_BATTERY_VOLTAGE runs now.
    EXPECT_TRUE(taskGyroRan);
    EXPECT_FALSE(taskFilterRan);
    EXPECT_FALSE(taskPidRan);
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], unittest_scheduler_selectedTask)
        << "RT1-04: Background task skipped because scheduler compared against the elapsed gyro deadline";
    EXPECT_EQ(4135u, tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs);
}

TEST(SchedulerUnittest, AuditRt1_04_AfterGyroAndFilter_StillDispatchesDueBackgroundTask)
{
    // Arrange: TASK_GYRO (10 us) + TASK_FILTER (40 us) finish at 4175 us,
    // leaving 75 us before the next gyro release at 4250 us.
    prepareRt104GyroAndBattery(4000, 4125);
    taskFilterReady = true;

    // Act
    scheduler();

    // Assert: Due TASK_BATTERY_VOLTAGE fits easily in the remaining 75 us window.
    EXPECT_TRUE(taskGyroRan);
    EXPECT_TRUE(taskFilterRan);
    EXPECT_FALSE(taskPidRan);
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], unittest_scheduler_selectedTask);
    EXPECT_EQ(4175u, tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs);
}

TEST(SchedulerUnittest, AuditRt1_04_OverrunPastNextGyroDeadline_SkipsBackgroundScan)
{
    // Arrange (safety control): Gyro starts 95 us late at 4220 us (within the
    // single-period recovery bound for 4125 us), and TASK_GYRO + TASK_FILTER
    // take 50 us -> 4270 us, already 20 us past the next gyro release at 4250 us.
    prepareRt104GyroAndBattery(4000, 4220);
    taskFilterReady = true;

    // Act
    scheduler();

    // Assert: With no margin left before 4250 us, background work must NOT run.
    EXPECT_TRUE(taskGyroRan);
    EXPECT_TRUE(taskFilterRan);
    EXPECT_EQ(static_cast<task_t*>(0), unittest_scheduler_selectedTask);
    EXPECT_EQ(static_cast<uint32_t>(4220U - 30000U), tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs);

    // Real-world flight consequence:
    // Comparing against the already-serviced deadline drops the first scheduling
    // opportunity on every gyro pass and makes firstSchedulingOpportunity unreachable,
    // adding avoidable background jitter; conversely, skipping the guard during a real
    // overrun would push the next gyro release even further behind.
}

// =============================================================================
// Runtime Concurrency Audit Batch 2 — RT2-03 (Rejected Task Head-of-Line Block)
// =============================================================================

TEST(SchedulerUnittest, AuditRt2_03_RejectedOversizedSerial_DoesNotBlockSmallerRunnableTask)
{
    // Arrange: 85 us remaining before the next 125 us gyro deadline (40000 + 125 = 40125).
    // Aged TASK_SERIAL (prio 9, 160 us) beats due TASK_BATTERY_VOLTAGE (prio 7, 1 us)
    // in the first scan via the TASK_SERIAL bypass, then fails the final fit check.
    schedulerInit();
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    rescheduleTask(TASK_GYRO, TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ));
    schedulerEnableGyro();
    gyro.gyroModeSPI = GYRO_EXTI_NO_INT;
    resetGyroTaskTestFlags();

    tasks[TASK_GYRO].lastExecutedAtUs = 40000;
    tasks[TASK_GYRO].lastStatsAtUs = 40000;
    tasks[TASK_SERIAL].lastExecutedAtUs = 0;
    tasks[TASK_SERIAL].dynamicPriority = 0;
    tasks[TASK_SERIAL].taskAgePeriods = 0;
    tasks[TASK_SERIAL].anticipatedExecutionTime = 160 << TASK_EXEC_TIME_SHIFT;
    tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs = 0;
    tasks[TASK_BATTERY_VOLTAGE].dynamicPriority = 0;
    tasks[TASK_BATTERY_VOLTAGE].taskAgePeriods = 0;
    tasks[TASK_BATTERY_VOLTAGE].anticipatedExecutionTime = 1 << TASK_EXEC_TIME_SHIFT;

    setTaskEnabled(TASK_GYRO, true);
    setTaskEnabled(TASK_SERIAL, true);
    setTaskEnabled(TASK_BATTERY_VOLTAGE, true);
    simulatedTime = 40040;

    // Act
    scheduler();

    // Assert: When oversized TASK_SERIAL cannot fit, the scheduler must still run
    // the smaller runnable TASK_BATTERY_VOLTAGE rather than wasting the 85 us slot.
    EXPECT_EQ(&tasks[TASK_BATTERY_VOLTAGE], unittest_scheduler_selectedTask)
        << "RT2-03: Rejected oversized TASK_SERIAL blocked smaller fitting TASK_BATTERY_VOLTAGE";
    EXPECT_EQ(40040u, tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs);
}

TEST(SchedulerUnittest, AuditRt2_03_EighthPassOversizedHighTask_DoesNotStarveFittingTask)
{
    // Arrange: On every 8th scheduler pass ((scheduleCount & 0x07) == 0), the
    // defer-mask bypass lets oversized TASK_DISPATCH (prio 11, 200 us) beat due
    // TASK_BATTERY_VOLTAGE (prio 7, 1 us) in an 85 us window before failing fit check.
    schedulerInit();
    for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
        setTaskEnabled(static_cast<taskId_e>(taskId), false);
    }
    rescheduleTask(TASK_GYRO, TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ));
    schedulerEnableGyro();
    gyro.gyroModeSPI = GYRO_EXTI_NO_INT;
    resetGyroTaskTestFlags();
    setTaskEnabled(TASK_GYRO, true);
    setTaskEnabled(TASK_DISPATCH, true);
    setTaskEnabled(TASK_BATTERY_VOLTAGE, true);

    unsigned missedPasses = 0;
    for (int pass = 0; pass < 8; ++pass) {
        tasks[TASK_GYRO].lastExecutedAtUs = 40000;
        tasks[TASK_GYRO].lastStatsAtUs = 40000;
        tasks[TASK_DISPATCH].lastExecutedAtUs = 38000;
        tasks[TASK_DISPATCH].dynamicPriority = 0;
        tasks[TASK_DISPATCH].taskAgePeriods = 0;
        tasks[TASK_DISPATCH].anticipatedExecutionTime = 200 << TASK_EXEC_TIME_SHIFT;
        tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs = 0;
        tasks[TASK_BATTERY_VOLTAGE].dynamicPriority = 0;
        tasks[TASK_BATTERY_VOLTAGE].taskAgePeriods = 0;
        tasks[TASK_BATTERY_VOLTAGE].anticipatedExecutionTime = 1 << TASK_EXEC_TIME_SHIFT;
        simulatedTime = 40040;

        scheduler();

        if (tasks[TASK_BATTERY_VOLTAGE].lastExecutedAtUs != 40040u) {
            missedPasses++;
        }
    }

    EXPECT_EQ(0u, missedPasses)
        << "RT2-03: Oversized TASK_DISPATCH won selection on the 8th-pass bypass, failed fit, and dropped fitting TASK_BATTERY_VOLTAGE";

    // Real-world flight consequence:
    // Late rejection without fallback discards usable scheduling slots ahead of the
    // next gyro release and delays smaller time-critical tasks under contention.
}

// =============================================================================
// Runtime Concurrency Audit Batch 3 — RT3-04 (Gyro EXTI Counter Wrap)
// =============================================================================
#include <sys/wait.h>
#include <unistd.h>

TEST(SchedulerUnittest, AuditRt3_04_GyroExtiCounterWrap_DoesNotDivideByZeroOrCorruptPeriod)
{
    // Arrange: Run in a forked child for two reasons:
    //   1) Fresh static terminalGyroRateCount == 0 inside scheduler().
    //   2) Today's unsigned >= wrap fires immediately on call 1 with sampleCycles = 0,
    //      producing desiredPeriodCycles = 0 and crashing with SIGFPE (% 0).
    const pid_t pid = fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
        schedulerInit();
        for (int taskId = 0; taskId < TASK_COUNT; ++taskId) {
            setTaskEnabled(static_cast<taskId_e>(taskId), false);
        }
        rescheduleTask(TASK_GYRO, TASK_PERIOD_HZ(TEST_GYRO_SAMPLE_HZ));
        schedulerEnableGyro();
        resetGyroTaskTestFlags();

        gyro.gyroModeSPI = GYRO_EXTI_INT;
        gyro.detectedEXTI = UINT32_MAX - 10000U;
        gyro.gyroSyncEXTI = 10000U * 10U;
        setTaskEnabled(TASK_GYRO, true);

        // Act: Call 1 seeds terminalGyroRateCount = UINT32_MAX - 10000 + 25000 = 14999 (wrapped).
        simulatedTime = 10000U;
        tasks[TASK_GYRO].lastExecutedAtUs = 9875U;
        scheduler();

        // Call 2 (still before 25,000 events) and Call 3 (25,000 events later across wrap).
        simulatedTime += 125U;
        gyro.detectedEXTI += 1U;
        gyro.gyroSyncEXTI = simulatedTime * 10U;
        scheduler();

        simulatedTime += 125U;
        gyro.detectedEXTI += 24999U; // Wraps past UINT32_MAX to 14999
        gyro.gyroSyncEXTI = simulatedTime * 10U;
        scheduler();
        _exit(0);
    }

    int status = 0;
    ASSERT_EQ(waitpid(pid, &status, 0), pid);

    // Assert: Must exit cleanly with zero SIGFPE divide-by-zero across counter wrap.
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0)
        << "RT3-04: Gyro EXTI counter wrap triggered abnormal exit (status=0x"
        << std::hex << status << ", signaled=" << WIFSIGNALED(status)
        << ", sig=" << std::dec << (WIFSIGNALED(status) ? WTERMSIG(status) : 0) << ")";

    // Real-world flight consequence:
    // After ~6 days 5 hours at 8 kHz, direct unsigned >= comparison wraps early,
    // computes desiredPeriodCycles = 0, and triggers divide-by-zero / invalid deadlines.
}

// =============================================================================
// Runtime Concurrency Audit Batch 4 — RT4-01 (Coherent Gyro EXTI Snapshot)
// =============================================================================
#include <stdio.h>
#include <string>

TEST(SchedulerUnittest, AuditRt4_01_GyroExtiTiming_TakesCoherentSnapshotBeforeRateAndSkewMath)
{
    // Arrange: Read scheduler.c's gyro EXTI synchronization block.
    // detectedEXTI, gyroSyncEXTI, and gyroLastEXTI are updated by the gyro EXTI
    // ISR. Reading gyro->detectedEXTI and gyro->gyroSyncEXTI separately across
    // rate, skew, and lock steps lets an ISR mix an old count with a new timestamp.
    static const char *const prefixes[] = { "../../", "../", "./" };
    std::string src;
    for (const char *prefix : prefixes) {
        std::string path = std::string(prefix) + "src/main/scheduler/scheduler.c";
        FILE *f = fopen(path.c_str(), "rb");
        if (f) {
            fseek(f, 0, SEEK_END);
            const long sz = ftell(f);
            rewind(f);
            if (sz > 0) {
                src.assign(static_cast<size_t>(sz), '\0');
                const size_t n = fread(&src[0], 1, static_cast<size_t>(sz), f);
                src.resize(n);
            }
            fclose(f);
            break;
        }
    }
    ASSERT_FALSE(src.empty()) << "Failed to locate src/main/scheduler/scheduler.c";

    const size_t blockStart = src.find("if (gyro->gyroModeSPI != GYRO_EXTI_NO_INT)");
    ASSERT_NE(blockStart, std::string::npos);
    const size_t blockEnd = src.find("lastTargetCycles -=", blockStart);
    ASSERT_NE(blockEnd, std::string::npos);
    const std::string extiBlock = src.substr(blockStart, blockEnd - blockStart);

    // Assert: Block must capture a coherent snapshot (ATOMIC_BLOCK, seqlock/retry,
    // or single local read of detectedEXTI and gyroSyncEXTI), rather than issuing
    // repeated unguarded direct reads across rate, skew, and lock calculations.
    unsigned detectedReads = 0U;
    for (size_t pos = extiBlock.find("gyro->detectedEXTI"); pos != std::string::npos;
         pos = extiBlock.find("gyro->detectedEXTI", pos + 18U)) {
        detectedReads++;
    }
    unsigned syncReads = 0U;
    for (size_t pos = extiBlock.find("gyro->gyroSyncEXTI"); pos != std::string::npos;
         pos = extiBlock.find("gyro->gyroSyncEXTI", pos + 18U)) {
        syncReads++;
    }
    const bool hasAtomicGuard = (extiBlock.find("ATOMIC_BLOCK") != std::string::npos) ||
                                (extiBlock.find("thejas32_atomic_enter") != std::string::npos);
    const bool hasSingleSnapshot = (detectedReads <= 1U && syncReads <= 1U);
    EXPECT_TRUE(hasAtomicGuard || hasSingleSnapshot)
        << "RT4-01: Gyro EXTI sync block reads gyro->detectedEXTI " << detectedReads
        << " times and gyro->gyroSyncEXTI " << syncReads
        << " times without an atomic snapshot guard";

    // Real-world flight consequence:
    // An EXTI edge arriving between rate, skew, and lock reads mixes timestamps
    // and event counts from different gyro epochs, distorting phase-lock adjustment.
}

