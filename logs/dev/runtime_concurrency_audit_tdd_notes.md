# Runtime Concurrency Audit — TDD Step 1 Implementation Notes

This file collects every implementation note, test-alignment note, and host-harness limitation discovered while writing TDD Step 1 post-fix regression tests for [`knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md). Update this file after each batch.

---

## Batch 1 — Interrupts & Timing (`RT1-01..RT1-04`)
Report: [`01_INTERRUPTS_AND_TIMING.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/01_INTERRUPTS_AND_TIMING.md)
Baseline run: `97 passed`, `11 failed` (`11/11` new defect regressions failing; `1` new safety control passing).

- **`RT1-01` (`spi3_flash_aries.c` per-byte `4096`-iteration guard):** Not directly testable in host mode without a clock-advancing MMIO hook because `THEJAS32_MEMORY_FENCE()` does not invoke `thejas32_host_fence_observer` in `UNIT_TEST` builds (`src/platform/ARIES/include/platform/bsp_thejas32.h`). Add a wall-clock timeout test once the Step 3 fix defines its clock-based timeout API/hook.
- **`RT1-01` (`aries_logger.c` wire-time & budget):** Tests enforce `<= 195` wire bytes (`< 125 us` @ 12.5 MHz) per SPI3 command and `<= 125 us` total elapsed time per `ariesLoggerTaskStep()` call (both fixed `40 us`/tx across 32-bit `micros()` wrap and realistic `ceil(len * 0.64 us)` wire time).
- **`RT1-02` (pre-existing test to align during Step 3):** `Test_RealPwmMotorAriesC_InitSortScheduleAndTimer1Isr` in `src/test/unit/aries_pwm_motor_unittest.cc` does not advance `mcycle` between Timer 1 ISRs and assumes raw planned deltas (`40000`, `30000`). Align it when implementing frame-start latency compensation in `pwm_motor_aries.c`.
- **`RT1-03` (pre-existing test to align during Step 3):** `Test_06_Timer2Deadman_TriggersOnceAt1500MsStallAndTogglesLed` in `src/test/unit/aries_thin_probe_unittest.cc` calls `ariesProbeDeadmanEval()` directly and asserts immediate raw `[T2FRZ ...]` early-UART output. Align it once `[T2FRZ]` is deferred out of the Timer 2 ISR.
- **`RT1-04` (`scheduler.c`):** Keep `AuditRt1_04_OverrunPastNextGyroDeadline_SkipsBackgroundScan` green — do not bypass `CHECK_GUARD_MARGIN_US` when realtime work genuinely overruns past the *next* gyro release.
- **`NAV-8` (previously reported, excluded from the 36 numbered findings):** Left untouched.

---

## Batch 2 — Progress & Resource Contention (`RT2-01..RT2-05`)
Report: [`02_PROGRESS_AND_CONTENTION.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/02_PROGRESS_AND_CONTENTION.md)
Baseline run: `89 passed`, `12 failed` (`8/8` new Batch 2 defect regressions failing; `4` carried Batch 1 failures).

- **`RT2-02` (`serialWriteBufBlocking`):** `AuditRt2_02_SerialWriteBufBlocking_BoundsStuckTransmitter` uses `fork()` with a `300 ms` watchdog. If the Step 3 fix uses strictly `micros()` without `delay(1)` or an iteration cap, the test harness will need a clock-advancing UART poll hook (since `thejas32_host_mcycle` stays frozen inside `uartPollTx()`).
- **`RT2-02` (`schedulerIgnoreTaskExecTime()` hiding stalls):** Not asserted separately yet — add an assertion once the chosen bounding policy (timeout vs. return/drop) is finalized in Step 3.
- **`RT2-01` (`serialPassthrough`):** Test verifies reverse `"+++"` escape still runs when destination TX stays full; also confirm `USE_UART_POLLED_DRAIN` polling behavior on ARIES builds during Step 3.
- **`RT2-04` (`bus_i2c_aries.c` + `ina219_aries.c`):** Loop step must stay `< 2,500 us` (`THEJAS32_I2C_STEP_TIMEOUT_US`), currently `1,000 us x 300 cycles = 300 ms` (`> 250 ms` INA219 stale window).
- **`RT2-05` (`mavlink.c`):** `AuditRt2_05_UrgentCommandAck_BypassesBlockedBulkLogDataFrame` uses `60 B` free room (`< ~109 B` `LOG_DATA`, `>= ~22 B` `COMMAND_ACK`) and `AuditRt2_05_HeartbeatStillRuns_WhileBulkLogDataIsBackpressured` holds `60 B` free for `1.5 s`.

---

## Batch 3 — Shared State & Atomicity (`RT3-01..RT3-05`)
Report: [`03_SHARED_STATE_AND_ATOMICITY.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/03_SHARED_STATE_AND_ATOMICITY.md)
Baseline run: `84 passed`, `10 failed` (`5/5` new Batch 3 defect regressions failing; `5` carried Batch 1–2 failures).

- **`RT3-01` / `RT3-02` (`serial_uart.c`):** The two-thread stress tests (`__atomic_store_n` producer/drainer) require a **single local snapshot** (`const uint32_t head = ...; const uint32_t tail = ...;`), which works on both single-core RV32I and host SMP; an MMIO `INTR_EN`-only lock would not stop a second host thread.
- **`RT3-03` (`serial_uart_aries.c`):** Checked at the source-contract level because host `THEJAS32_UART(ch).UART_LSR` does not auto-clear on raw reads outside `thejas32_uart_read_lsr()`. Prefer reusing cached `lsr` rather than issuing any trailing hardware `UART_LSR` read.
- **`RT3-04` (`scheduler.c`):** `AuditRt3_04_GyroExtiCounterWrap_DoesNotDivideByZeroOrCorruptPeriod` runs in a `fork()` child (fresh static `terminalGyroRateCount == 0`, traps `SIGFPE`). Use wrap-safe signed subtraction `(int32_t)(detectedEXTI - terminalGyroRateCount) >= 0` (and guard `desiredPeriodCycles > 0`).
- **`RT3-05` (`bus_i2c_aries.c`):** Preserve `err == true` for unknown/never-issued sequences (`0xDEADBEEF`) while keeping unclaimed valid completions past `16` sibling transactions (e.g., per-client slot/token or larger/sticky unclaimed record).

---

## Batch 4 — Ordering & Visibility (`RT4-01..RT4-04`)
Report: [`04_ORDERING_AND_VISIBILITY.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/04_ORDERING_AND_VISIBILITY.md)
Baseline run: `72 passed`, `12 failed` (`4/4` new Batch 4 defect regressions failing; `8` carried Batch 1–3 failures).

- **`RT4-01` (`scheduler.c`) & `RT4-02` (`crsf.c`):** Checked at the source-contract level because the race sits between single-core ISR preemption and foreground multi-field reads (`gyro->detectedEXTI`/`gyroSyncEXTI` in `scheduler.c`; `lastLinkStatisticsFrameUs` + RSSI/LQ/SNR clears in `crsfCheckRssi()`).
- **`RT4-03` (`gps.c` + `serial_uart_aries.c`):** `AuditRt4_03_BaudSwitch_DiscardsPartialOldUbxMonVerFrame` verifies partial old `MON-VER` bytes cannot confirm the new baud rate. During Step 3, `gpsSetBaudRate()` should also reset the UBX parser state and flush stale buffered RX bytes on ARIES (where `serialSetBaudRate()` retains the software RX ring).
- **`RT4-04` (`bus_i2c_aries.c`):** `ariesI2cAbort()` must hold `busy == true` (and reject new `i2cReadBuffer()`/`i2cWriteBuffer()`) until `STPS == 1` (or an explicit bounded STOP-wait timeout path with hardware verification).

---

## Batch 5 — GPIO, Bus Transactions & DMA (`RT5-01..RT5-03`)
Report: [`05_GPIO_BUS_AND_DMA.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/05_GPIO_BUS_AND_DMA.md)
Baseline run: `59 passed`, `4 failed` (`4/4` new Batch 5 defect regressions failing as expected).

- **`RT5-01` (`io_aries.c`):** Source-contract check + `PA22` sequential toggle sanity check; guard `IOToggle()` read-modify-write atomically against Timer 2 ISR preemption.
- **`RT5-02` (`compass_ist8310.c` + `sensors/compass.c` — pre-existing test to align during Step 3):** Existing `DRDYTimeoutRetriggersMeasurement` in `src/test/unit/compass_ist8310_unittest.cc` explicitly asserts `EXPECT_TRUE(result)` after a timed-out DRDY re-trigger! Update that expectation during Step 3 when fixing `ist8310Read()`. Also note `AuditRt5_02_ReadData_ChecksBusCompletionErrorBeforePublishing` accepts either `compassUpdate()` passing a non-`NULL` error pointer to `busBusy()` OR `ist8310Read()` checking completion error directly.
- **`RT5-03` (`accgyro_spi_icm426xx.c`):** `icm426xxGyroInit()` currently calls void `spiWriteReg()` throughout bank-select, power-on/off, filter, INT, ODR, and FSR writes; switch to checked `spiWriteRegRB()` (or check `bus->transferFailed`) and propagate init failure back to `gyro_init.c`.
- **DMA:** Excluded from finding count (audited ARIESV3 paths use zero active DMA handoff).

---

## Batch 6 — Power-Up & Reset (`RT6-01..RT6-03`)
Report: [`06_POWER_UP_AND_RESET.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/06_POWER_UP_AND_RESET.md)
Baseline run: `53 passed`, `8 failed` (`3/3` new Batch 6 defect regressions failing; `5` carried Batch 1–2 failures).

- **`RT6-01` (`aries_logger.c`):** Must distinguish a writer-created wholly erased gap followed by valid `ARLG` committed frames from a partial-erase dirty suffix (`AuditTel3_RebootAfterPartialEraseDoesNotTreatTheSuffixAsBlank` must continue to reject unframed residue).
- **`RT6-02` (`msp.c` + `aries_logger.c`):** Checked at the source-contract level in `mspRebootFn()` (any bounded `ariesLogger*` flush/commit call prior to `systemReset()` passes). Also consider `systemResetToBootloader()` and CLI reboot paths during Step 3.
- **`RT6-03` (`system.c` + `bus_i2c_aries.c`):** `thejas32_disarm_peripherals_for_reset()` must disable `IER`, clear `START`, and issue `STOP` (plus wait/drain safely with a bounded timeout on silicon) for both `I2C0` and `I2C2`. Also check `i2cInit()` idle/RX FIFO cleanup on boot.

---

## Batch 7 — Stack Use, False Sharing & Thrashing (`RT7-01..RT7-05`)
Report: [`07_STACK_FALSE_SHARING_AND_THRASHING.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/07_STACK_FALSE_SHARING_AND_THRASHING.md)
Baseline run: `44 passed`, `8 failed` (`5/5` new Batch 7 defect regressions failing; `3` carried Batch 1/5 failures).

- **`RT7-01` (`stack_check.c`):** `STACK_LOW_MARGIN_BYTES` must exceed `304 B` (measured `trap_entry + handle_trap + uart1_isr + uartIrqHandler + crsfDataReceive` stack chain in archived ELF).
- **`RT7-02` (`aries_probe.c`):** Source check accepts either watermark scanning of `_sstack` or sampling `minSpSeen` from `ariesProbeTimer2Isr()` (beyond `ariesProbeTickMain()` alone).
- **`RT7-03` (`stack_check.c`):** Eliminate uncached `for (p = stackLowMem; p < scanLimit; ++p)` byte-wise rescan (monotonic cursor, word-wide scan, or bounded incremental chunking).
- **`RT7-04` (`bus_spi_aries.c` — pre-existing test to align during Step 3):** Existing `RealGyroSpiReadRejectsTimedOutDataAndRecoversOnCompleteTransfer` in `src/test/unit/aries_spi_hw_unittest.cc` runs 2 back-to-back stuck `mpuGyroReadSPI()` calls expecting `errorCount` to increment on *each* call; advance `thejas32_host_mcycle` past the backoff window between its attempts during Step 3.
- **`RT7-05` (`sensors/gyro.c`):** Check `gyroUpdateSensor()` return value in `gyroUpdate()` so failed reads do not increment `active`/`sampleCount` or feed stale `gyroADC` into `sampleSum` / downsampling filter.
- **False sharing:** None found on single-core RV32I without active DMA ownership.

---

## Batch 8 — Receiver Latency & Failsafe (`RX8-01..RX8-07`)
Report: [`08_RECEIVER_LATENCY_AND_FAILSAFE.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/08_RECEIVER_LATENCY_AND_FAILSAFE.md)
Baseline run: `97 passed`, `13 failed` (`9/9` new Batch 8 defect regressions failing; `4` carried Batch 2–4 failures).

- **`arming_prevention_unittest` build flag:** Pass `'CXX=g++ -D_Static_assert=static_assert'` (same shared `src/main/pg/flight_plan.h:33` C `_Static_assert` as the generic failsafe suites).
- **`aries_rx_no_gyro_scheduler_unittest` fixture note:** `GyroEnabledMode_PreservesSingleConsumerPerGyroCycle` leaves `SENSOR_GYRO` set across tests, so `AuditRx8_03` and `AuditRx8_04` explicitly call `sensorsClear(SENSOR_GYRO)` (and `AuditRx8_03` drains `rxState` back to `RX_STATE_CHECK` at teardown).

- **`RX8-01` (pre-existing test to align if threshold changes):** Existing `Test_UART1_PollRx_SingleLsrReadNoiseTrackingWithoutDoubleClear` in `src/test/unit/aries_uart_rx_unittest.cc` assumes 4 clean polls followed by 1 FE-only poll must not rearm on pass 5. If Step 3 lowers `UART_IDLE_REARM_TICKS` (instead of keeping `5` and moving `uartPollRx()` to a faster caller), align that test; if Step 3 instead moves the caller to a faster task (`TASK_RX`/`scheduler()`), update `AuditRx8_01_Uart1NoiseRecovery_RearmsWithin5MsWithoutWaitingFiveSerialTicks` to drive that faster caller.
- **`RX8-02` (`crsf.c`):** `AuditRx8_02_CrsfFrameDecode_SnapshotsAtomicallyAgainstIsrOverwrite` checks for interrupt exclusion or private `memcpy()` snapshot inside `crsfFrameStatus()`; `AuditRx8_02_CrsfLastRcFrameTimeUs_PairedWithConsumedFrame` verifies `rxRuntimeState.lastRcFrameTimeUs` stays pinned to consumed Frame A until Frame B is decoded.
- **`RX8-03` (`tasks.c` + `rx.c`):** `AuditRx8_03_RxStateMachine_PublishesCommandWithoutMultiDispatchOrBlockingRxLoss` uses `s_updateRcCommandsCalls` in `aries_rx_no_gyro_scheduler_unittest.cc` to check `rcCommand` publication isn't deferred past `rcData` update and that `taskUpdateRxMainInProgress()` never blocks `rxFrameCheck()` past the `150 ms` `RXLOSS` deadline.
- **`RX8-04` (`rx.c` + `failsafe.c`):** `AuditRx8_04_LateConsumedCrsfFrame_DoesNotExtendRxLossOrStage2FromArrivalTime` defers consumption by `20 ms` after the final valid CRSF frame finishes arriving in UART1 ISR and checks both `150 ms` `RXLOSS` and `500 ms` Stage 2 against the ISR arrival timestamp `tArriveUs`.
- **`RX8-05` (`core.c`):** `AuditRx8_05_ProcessRxModes_UpdatesModesBeforeEvaluatingArmSwitchDisarmTicks` expects disarm on sample `N+3` (4th consecutive OFF sample) instead of `N+4`.
- **`RX8-06` (`rc_controls.c`):** `AuditRx8_06_StickHoldDwellTimer_PreservesFractionalMilliseconds` tests both alternating `3.5/4.5 ms` (`504 ms` elapsed) and `500 us` (`501 ms` elapsed) intervals. Keep microsecond remainder / accumulator in `processRcStickPositions()` without losing fractional ms (and check `int16_t` overflow clamp).
- **`RX8-07` (`crsf.c` + `rx.c`):** `AuditRx8_07_CrsfSubsetFrame_PreservesScaleAndDoesNotCorruptRetainedChannels` checks retained legacy `0x16` channel `0` still reads `~1501 us` after a `10`-bit `0x17` AUX subset update. `AuditRx8_07_CrsfAuxOnlySubset_DoesNotRefreshStaleFlightChannels` checks `crsfFrameStatus()` does not return `RX_FRAME_COMPLETE` for an AUX-only `0x17` frame (if Step 3 instead keeps `RX_FRAME_COMPLETE` and introduces per-channel freshness masks in `rx.c`, update this test to validate that mask).



