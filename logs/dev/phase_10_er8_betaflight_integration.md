# Phase 10 Development & Verification Log: Replaceable CRSF Serial Receiver Integration (ER8 on UART1 + M10 GPS on UART2)

## 1. Header & Traceability

- **Phase / Deliverable**: Phase 10 — Replaceable Serial Receiver Integration (`ER8` CRSF on `UART1` alongside `UART0` MSP and `UART2` M10 GPS)
- **Timestamp**: `2026-12-15T19:10:00+05:30`
- **Active Branch**: `optimization/m10-gps-betaflight-test` (Base commit `d7f8c1a1b`)
- **Target Silicon**: C-DAC ARIES v3.0 (`THEJAS32` / VEGA ET1031, RV32IM-only, 100 MHz system clock, in-SRAM execution at `0x00202000`, `<= 242 KiB` / `247,808 B` safe SRAM ceiling)
- **Associated Documents & Reference Inputs**:
  - [Phase 10 ER8 Receiver-Only Scheduler Handoff](phase_10_er8_receiver_only_scheduler_handoff.md)
  - [Evaluation Node 22: Receiver Processing Without a Gyro](../../knowledgebase/codebase_evaluations/22_EVAL_RECEIVER_WITHOUT_GYRO.md)
  - [Physical Receiver-Only Bench Log (`com9_20261215_183707_proxy.log`)](../../tempfiles/com9_20261215_183707_proxy.log)
  - [Phase 10 ER8 Integration Unit Test Plan](phase_10_er8_betaflight_integration_unit_test_plan.md)
  - [Phase 10 ER8 Integration & Bench Guide](phase_10_er8_betaflight_integration_guide.md)
  - [Phase 10 ER8 UART1 Raw Bench Record](phase_10_er8_uart1_bench.md)
  - [Phase 10 M10 Size & Configuration Integrity Log](phase_10_m10_size_integrity.md)
  - [Evaluation Node 21: CRSF Receiver Restart Analysis](../../knowledgebase/codebase_evaluations/21_EVAL_CRSF_RECEIVER_RESTART.md)
  - [VEGA SDK UART Reference Driver](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c)
  - [STM32 Reference UART Driver](../../src/platform/STM32/serial_uart_ll.c)
  - [ESP32 Reference UART Driver](../../src/platform/ESP32/serial_uart_esp32.c)
- **Modified Firmware Files**:
  - [`src/main/rx/crsf.h`](../../src/main/rx/crsf.h), [`src/main/rx/crsf.c`](../../src/main/rx/crsf.c)
  - [`src/main/rx/rx.h`](../../src/main/rx/rx.h), [`src/main/rx/rx.c`](../../src/main/rx/rx.c)
  - [`src/main/io/serial.c`](../../src/main/io/serial.c)
  - [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c)
  - [`src/main/flight/failsafe.h`](../../src/main/flight/failsafe.h), [`src/main/flight/failsafe.c`](../../src/main/flight/failsafe.c)
  - [`src/main/msp/msp.c`](../../src/main/msp/msp.c)
  - [`src/main/fc/rc_modes.c`](../../src/main/fc/rc_modes.c)
  - [`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c)
  - [`src/platform/ARIES/include/platform/aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h), [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c)

---

## 2. High-Level Executive Overview & Silicon Context

The preceding [ER8 UART1 raw bench](phase_10_er8_uart1_bench.md) proved physical silicon reception of RadioMaster ER8 CRSF frames at 420,000 baud on `UART1` (`J2_15`). However, transitioning from a standalone UART capture into Betaflight's full flight-control runtime exposed six coupled defects documented in the baseline unit test suite and [Evaluation Node 21](../../knowledgebase/codebase_evaluations/21_EVAL_CRSF_RECEIVER_RESTART.md):

1. **CRSF Restart State Retention**: `crsfRxInit()` left file-scope `crsfFrameDone`, `crsfChannelData[]`, `crsfFrameErrorCnt`, `eventDrivenTelemetry`, and block-local `crsfFramePosition` un-cleared, allowing stale queued frames or mid-packet fragments from a prior session to decode immediately when re-initialized.
2. **Stale Serial Port Teardown on `UART1`**: `closeSerialPort()` did not clear `rxCallback`, `rxCallbackData`, or call `setMode(0)`, and `uartReconfigure()` on ARIES 16550 hardware lacked a sibling-safe `mode == 0U` quiesce path to mask the closed UART interrupt, drain stray FIFO/RBR bytes, and stop stale RX bytes from feeding a torn-down receiver without touching `UART0` (MSP) or `UART2` (GPS).
3. **No Safe Runtime Serial RX Handover**: There was no `rxApplySerialReceiverConfig()` helper enforcing disarmed-only provider handover, pre-teardown config/port validation, healthy-unchanged no-op preservation, explicit stale-channel/metric/mode invalidation, and failure-safe `RX_PROVIDER_NONE` fallback.
4. **Uncapped AUX Range Evaluation on Shorter Providers**: `isRangeActive()` in `src/main/fc/rc_modes.c` evaluated channels past `rxRuntimeState.channelCount` when switching to an alternate serial RX provider with fewer channels (e.g., 8 channels).
5. **Missing Explicit Failsafe Handover Reset**: Switching serial receivers needed `failsafeOnRxHandover()` to reset failsafe lifecycle timers cleanly and require fresh valid frames via `ARMING_DISABLED_RX_FAILSAFE`.
6. **MSP Live Apply Hook**: `MSP_SET_RX_CONFIG` mutated saved PG state without invoking `rxApplySerialReceiverConfig(&candidate)` when `FEATURE_RX_SERIAL` was active and the receiver configuration required live re-binding while disarmed.

Concurrent `UART` reality on THEJAS32 (`100 MHz` APB, `FCR = 0x00` per Erratum 1):
- `UART0` (`115200` baud): MSP / Configurator via host proxy (`scripts/com_proxy.py`).
- `UART1` (`420000` baud, divisor `15`): ER8 CRSF serial receiver.
- `UART2` (`230400` baud, divisor `27`): Opt-in M10 GNSS (`ARIES_M10_GPS_BENCH=1`) with IST8310 compass on `I2C0`.

---

## 3. Unit Test Design Rationales (Living Documentation)

Following the 4-step TDD protocol, the user authored the ER8 integration baseline test cases before firmware changes. After our final edit (`rxChannelIsAvailable()`), all 22 host C++ test targets (255 cases) and 3 Python suites (24 cases) passed cleanly.

### 3.1 Real UART1 CRSF Integration, Restart & Replaceable Handover (`src/test/unit/aries_rx_crsf_unittest.cc`)

Total in suite: **41 / 41 PASS** (`31` `AriesRxCrsfTest`, `5` `AriesReceiverIntegrationTest`, `5` `AriesReceiverHandoverTest`).

1. **`AriesReceiverIntegrationTest.TargetDefaults_StartGenericCrsfOnUart1`**
   - *Condition*: Default ARIESV3 target RX/serial PG configuration (`SERIALRX_CRSF` on `UART1`, `AETR`).
   - *AAA*: Arrange target defaults -> Act initialize serial/RX -> Assert generic CRSF starts cleanly on `UART1` without device-specific probing assumptions.
   - *Flight Consequence*: Guarantees ER8 or any generic CRSF receiver binds cleanly out-of-the-box without board-specific hardcoding.
2. **`AriesReceiverIntegrationTest.Er8Replay_ActualUartUpdatesMappedAxesInOrder`**
   - *Condition*: Recorded ER8 CRSF wire stream replayed byte-by-byte through real ARIES `UART1` 16550 MMIO/ring path.
   - *AAA*: Arrange real UART1 RX path + mapped order -> Act replay captured ER8 bytes -> Assert RC axes update in expected Betaflight order.
   - *Flight Consequence*: Catches axis scrambling, CRSF unpacking shifts, or UART1 divisor/LSR regressions before hardware flight.
3. **`AriesReceiverIntegrationTest.CompatibleCrsfAfterSilence_UsesSavedOrderAndAuxWithoutIdentification`**
   - *Condition*: Link silence followed by compatible CRSF packets without extra handshake/telemetry identification.
   - *AAA*: Arrange quiet interval -> Act inject valid RC frames -> Assert saved channel order and AUX channels decode cleanly.
   - *Flight Consequence*: Ensures mid-bench TX power cycles recover control immediately on valid RF reconnect.
4. **`AriesReceiverIntegrationTest.LinkStatsAndDamagedFrames_CannotRefreshStickDeadline`**
   - *Condition*: `0x14` Link Statistics frames and corrupted CRC frames arriving while stick RC frames stop.
   - *AAA*: Arrange active link -> Act feed `0x14` + damaged frames past failsafe delay -> Assert stick validity expires and failsafe activates.
   - *Flight Consequence*: Prevents a powered receiver broadcasting link telemetry (with radio TX off or RF lost) from infinitely refreshing failsafe deadlines.
5. **`AriesReceiverIntegrationTest.OutOfRangeThrottle_HoldsThenFallsBackWhileFramesStillArrive`**
   - *Condition*: Sustained out-of-range throttle values while CRSF transport frames keep arriving.
   - *AAA*: Arrange valid frames -> Act push invalid throttle -> Assert hold period then fallback without freezing RX task.
   - *Flight Consequence*: Prevents stuck high throttle from malformed channel values during a valid CRSF link.
6. **`AriesRxCrsfTest.CrsfProviderReinitialization_DiscardsPendingFrameBeforeFreshData` & `CrsfProviderReinitialization_DiscardsIncompleteFrame`** *(Baseline Red -> Now Green)*
   - *Condition*: Either a complete `crsfFrameDone` packet or a partial byte sequence (`crsfFramePosition > 0`) remains in CRSF static state across `crsfRxInit()` re-initialization.
   - *AAA*: Arrange stale pending/partial frame in first CRSF session -> Act call `crsfRxDeinit()` / re-init `crsfRxInit()` and send truncated tail or fresh packet -> Assert old queued packet never fires and residual partial bytes do not merge into a valid frame.
   - *Flight Consequence*: Eliminates ghost stick deflections or arm spikes caused by leftover CRSF bytes when hot-swapping receiver config.
7. **`AriesReceiverHandoverTest` (5 cases: `AlternateProviderBoot_UsesSharedChannelMappingAndValidation`, `ReplaceProvider_ClearsOldStateAndUsesNewChannelContract`, `ArmedOrInvalidRequest_LeavesActivePortAndFramesInPlace`, `FailedReplacement_StaysUnavailableUntilExplicitRetry`, `UnchangedProvider_DoesNotDiscardHealthyInput`)** *(4 Baseline Missing-API Red -> Now Green)*
   - *Condition*: Booting or runtime switching to alternate serial provider (e.g., 8-channel provider), attempting switch while armed or conflicting with `UART0`/GPS port, failing port reopen, or applying identical healthy config.
   - *AAA*: Arrange active ER8/alternate provider -> Act call `rxApplySerialReceiverConfig(&candidate)` -> Assert: disarmed valid swap closes prior UART cleanly and enforces new channel count (`isRangeActive()` rejects out-of-count AUX channels); armed/conflicting requests fail pre-teardown without disturbing live RX; failed replacement forces `RX_PROVIDER_NONE` while preserving saved config for retry; unchanged healthy config is a non-destructive no-op.
   - *Flight Consequence*: Guarantees an operator cannot brick active RX mid-flight (`ARMED`), accidentally hijack `UART0` MSP or `UART2` GPS, or inherit high AUX switch states (`AUX3+`) when fitting an 8-channel receiver.

### 3.2 Failsafe Handover & Recovery (`src/test/unit/aries_rx_link_failsafe_edge_unittest.cc`)

Total in suite: **14 / 14 PASS**. Includes `DisarmedCrsfRecovery_OnlyFreshValidFramesClearArmGuardAfterDelay` verifying that after receiver initialization or handover (`failsafeOnRxHandover()`), `ARMING_DISABLED_RX_FAILSAFE` clears only once fresh valid frames arrive past the recovery delay.

### 3.3 MSP Live Config, Readback & GPS Coexistence (`src/test/unit/aries_msp_cli_full_protocol_unittest.cc` & `aries_m10_gps_msp_unittest.cc`)

Totals: **10 / 10 PASS** and **13 / 13 PASS**. Tests `ReceiverReadback_AdvertisesConfiguredProviderAndChannelMap`, `ReceiverReadback_UsesActiveChannelCountWithoutPreviousChannels`, and `M10Bench_ReceiverReadbackLeavesGpsAndMspAvailable` validate `MSP_RX_CONFIG`/`MSP_SET_RX_CONFIG` readback accuracy, truncated channel count reporting without stale leftover channels, and continuous `UART0` MSP + `UART2` GPS availability alongside `UART1` receiver reconfiguration.

### 3.4 Receiver-Only (`!gyroEnabled`) Scheduler & Real-Path Regression (`scheduler_unittest.cc`, `aries_rx_no_gyro_scheduler_unittest.cc`, `aries_m10_gps_probe_unittest.cc`)

Reproduces and verifies the receiver-only silicon blocker recorded in [phase_10_er8_receiver_only_scheduler_handoff.md](phase_10_er8_receiver_only_scheduler_handoff.md) and [`com9_20261215_183707_proxy.log`](../../tempfiles/com9_20261215_183707_proxy.log) (`1,145` static `MSP_RC` replies):

1. **`SchedulerUnittest.TestNoGyroRxFrameAndFailsafeCadence`** ([`src/test/unit/scheduler_unittest.cc`](../../src/test/unit/scheduler_unittest.cc)):
   - *Condition*: `schedulerInit()` without `schedulerEnableGyro()`, `TASK_SYSTEM` + `TASK_RX` enabled, stepping across `25 ms` in `100 us` main-loop steps; followed by `setTaskEnabled(TASK_RX, false)`.
   - *Pre-Fix RED*: `testRxFrameCheckCount == 0` vs `>= 6`, `testFailsafeDataPeriodCount == 0` vs `>= 2`.
   - *Post-Fix GREEN*: `13 / 13 PASS`; invokes `rxFrameCheck()` on bounded `2000 us` (`2 ms`) cadence (never tight-loop spinning) and runs `failsafeCheckDataFailurePeriod()`/`failsafeUpdateState()` at `> 10 ms`.
2. **`AriesRxNoGyroSchedulerTest` (`4 / 4 PASS`)** ([`src/test/unit/aries_rx_no_gyro_scheduler_unittest.cc`](../../src/test/unit/aries_rx_no_gyro_scheduler_unittest.cc)):
   - Links real `scheduler.c`, `tasks.c` (`tasksInitData()` / `tasksInit()` / `static taskUpdateRxMain()`), `fc/core.c` (`processRx()` / `processRxModes()`), `rx/rx.c`, `rx/crsf.c`, `flight/failsafe.c`, `io/serial.c`, `serial_uart_aries.c`, `msp.c`, and `msp_serial.c` without calling `rxFrameCheck()`, `taskUpdateRxMain()`, `processRx()`, or `calculateRxChannelsAndUpdateFailsafe()` directly.
   - *Pre-Fix RED (`1 passed, 3 FAILED`)*: `NoGyroBoot_ReplayCaptureUpdatesMspRcThroughRealScheduler`, `NoGyroLinkLossAndRecovery_FailsafeTriggersAndRecoversViaSchedulerOnly`, and `NoGyroAuxSwitchAndPartialFrameIsolation_UpdateCleanly` stayed frozen at startup `1500/1500/1500/885` across all 5 captured `17:35:42..17:36:03` frames.
   - *Post-Fix GREEN (`4 / 4 PASS`)*: Verified all 5 captured `17:35:42..17:36:03` axis values (`1501/990`, `2011` throttle, `2012` yaw / `1317` throttle, `2012` pitch, `2012` roll / `1403` pitch ±1 us) over real `UART0` `MSP_RC`, disarmed RX-loss / link-stats-rejection / recovery (`rxSignalReceived`, `failsafeIsReceivingRxData()`, `ARMING_DISABLED_RX_FAILSAFE`, `rx_min_usec`), synthetic AUX switch + partial frame isolation, `ARMING_DISABLED_NO_GYRO` enforcement, and `GyroEnabledMode_PreservesSingleConsumerPerGyroCycle`.
3. **Thin-Probe RX Stage Counters (`2 / 2 PASS`)** ([`src/test/unit/aries_m10_gps_probe_unittest.cc`](../../src/test/unit/aries_m10_gps_probe_unittest.cc)):
   - Verifies `[RX1 rx=... crsf=... task=...]` emits atomically alongside `[HBHEX]` and `[M10]` when `UART0` HW+SW TX ring are both idle.

### 3.5 Additional Upstream & ARIES Regression Coverage

All additional upstream and ARIES C++ suites (`aries_scheduler_integration_unittest`, `aries_thin_probe_unittest`, `aries_uart_rx_unittest`, `aries_uart_hw_unittest`, `aries_uart_tx_drain_unittest`, `aries_phase4_opt_unittest`, `aries_phase5_opt_unittest`, `aries_msp_cli_protocol_edge_unittest`, `rx_rx_unittest`, `rx_ranges_unittest`, `rx_crsf_unittest`, `link_quality_unittest`, `rc_controls_unittest`, `io_serial_unittest`, `msp_reboot_unittest`) and all 3 Python suites (`aries_com_proxy_unittest.py`, `aries_build_verify_script_unittest.py`, `aries_er8_capture_unittest.py`: **24 / 24 PASS**) passed after the final edit.

---

## 4. Code Implementation Rationales

### 4.1 Triple-Reference Cross-Check Summary

Before writing driver/teardown changes, we cross-checked all three mandated references:
- **VEGA SDK ([`uart.c`](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c))**: Confirmed `UART_IE = 0` masking and `DLAB = 0` (`UART_LCR & ~0x80`) register sequencing on THEJAS32 16550 UARTs (`0x10000100` `UART0`, `0x10000200` `UART1`, `0x10000300` `UART2`).
- **STM32 ([`serial_uart_ll.c`](../../src/platform/STM32/serial_uart_ll.c))**: Confirmed `uartReconfigure()` clears prior RX/TX enable state, flushes/drains RX state, and exits early without leaving dangling callbacks when `mode == 0`.
- **ESP32 ([`serial_uart_esp32.c`](../../src/platform/ESP32/serial_uart_esp32.c))**: Confirmed explicit ISR/port detach semantics when disabling a UART port on non-STM32 targets while leaving unrelated UART controllers untouched.

### 4.2 Per-File Implementation Decisions

| Module / File | Change & Rationale | Silicon / Flight Invariant Enforced |
| :--- | :--- | :--- |
| [`src/main/rx/crsf.h`](../../src/main/rx/crsf.h) & [`src/main/rx/crsf.c`](../../src/main/rx/crsf.c) | Added `crsfRxDeinit()` and shared `crsfResetSessionState(const rxConfig_t *)`; promoted `crsfFramePosition`, `crsfFrameErrorCnt`, and `eventDrivenTelemetry` to file scope; cleared parser cursor, `crsfFrameDone`, frame buffers, link metrics, and `serialPort = NULL` on deinit and re-init; claimed `rssiSource`/`linkQualitySource` only when `serialPort != NULL`. | Zero residual CRSF bytes/telemetry or stale channel/link state across restarts or provider switches. |
| [`src/main/io/serial.c`](../../src/main/io/serial.c) | Extended `closeSerialPort()` to clear `rxCallback`/`rxCallbackData`, invoke `serialPort->vTable->setMode(serialPort, 0)` when implemented, and reset `rxBufferHead`/`rxBufferTail`/`txBufferHead`/`txBufferTail` to `0`. | Deterministic hardware+ring quiesce whenever Betaflight releases a serial port, matching STM32/ESP32 resource lifecycle. |
| [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) | Extracted `thejas32_uart_mask_irq()` and bounded `thejas32_uart_drain_rx()` (`<= 32` RBR reads); handled `mode == 0U` in `uartReconfigure()` by masking only that UART's IRQ in `THEJAS32_INTR_CTRL.INTR_EN`, clearing `DLAB`, zeroing `UART_IE`, draining stray RBR bytes, clearing callback & rings without touching sibling UART0/UART2; cleared RX ring on `!MODE_RX`; gated `thejas32_uart_poll_rx()`, `uartPlatformPollRx()`, and `uartIrqHandler()` RX ingestion on `(s->port.mode & MODE_RX)`. | Preserves H19 MMIO interrupt masking (`INTR_EN`), `FCR = 0x00` (Erratum 1), and isolates `UART0` MSP + `UART2` GPS from `UART1` teardowns. |
| [`src/main/flight/failsafe.h`](../../src/main/flight/failsafe.h) & [`src/main/flight/failsafe.c`](../../src/main/flight/failsafe.c) | Added `failsafeOnRxHandover()` calling `failsafeReset()` and `setArmingDisabled(ARMING_DISABLED_RX_FAILSAFE)`. | Prevents stale failsafe phase timers from persisting across handover and blocks arming until valid fresh RC frames arrive. |
| [`src/main/rx/rx.h`](../../src/main/rx/rx.h) & [`src/main/rx/rx.c`](../../src/main/rx/rx.c) | Implemented `rxApplySerialReceiverConfig(const rxConfig_t *candidate)`: rejects NULL/armed/CLI/MSP-busy/non-serial/uncompiled provider/`SERIAL_PORT_NONE`/port-conflict pre-teardown; skips teardown on unchanged healthy serial RX; tears down active serial port + calls `crsfRxDeinit()` + clears shared `rxRuntimeState`, `rxChannel[]`, RSSI/LQ/SNR, RC stats, `rcModeActivationMask`, and calls `failsafeOnRxHandover()`; re-initializes with candidate config and falls back cleanly to `RX_PROVIDER_NONE` if initialization fails while leaving saved config intact for retry. Also exported `rxChannelIsAvailable(uint8_t channel)`. Extracted shared helpers (`rxResetRuntimeChannels()`, `rxResetLinkMetrics()`, `rxFinalizeProviderSetup()`, `serialRxProviderIsSupported()`). Kept `#if defined(UNIT_TEST)` `__attribute__((weak))` link stubs only under `UNIT_TEST`. | Enforces armed safety, zero cross-port collision, bounded channel count validity, and zero weak symbols in production `ARIESV3` ELF. |
| [`src/main/msp/msp.c`](../../src/main/msp/msp.c) | Wired `MSP_SET_RX_CONFIG` (when `FEATURE_RX_SERIAL` is active and provider changed or `channelCount == 0`) to `rxApplySerialReceiverConfig(&candidate)`, returning `MSP_RESULT_ERROR` if handover is rejected/fails; guarded `#ifdef UNIT_TEST` weak fallback so tests compiling `msp.c` without `rx.c` link cleanly. | Lets Configurator Receiver tab / MSP apply disarmed serial receiver switches safely in live RAM. |
| [`src/main/fc/rc_modes.c`](../../src/main/fc/rc_modes.c) | Guarded `isRangeActive()` via `!rxChannelIsAvailable(auxChannelIndex + NON_AUX_CHANNEL_COUNT)` with `#if defined(UNIT_TEST)` weak fallback (`true` when `rx.c` is absent from standalone mode/control tests). | Prevents inactive upper AUX slots on fewer-channel receivers from firing modes while keeping standalone host tests (`aries_phase4_opt`, `rc_controls`) linking cleanly. |
| [`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c) | Extracted `schedulerServiceRxAndFailsafe(currentTimeUs)` (`rxFrameCheck()` + `PERIOD_RXDATA_FAILURE` 10 ms periodic failsafe checks), reset `gyroEnabled` / failsafe / no-gyro check state inside `schedulerInit()`, and called `schedulerServiceRxAndFailsafe()` before task priority selection when `!gyroEnabled && queueContains(getTask(TASK_RX))` on a bounded **`2000 us` (`2 ms`)** cadence. | Preserves existing `gyroEnabled` behavior and `rxUpdateCheck()` flag contract while bounding no-gyro CRSF pickup latency to `<= 2 ms` (Nyquist `2x` vs 4 ms ER8 RC interval, avoiding single-buffer `crsfChannelDataFrame` beat drops at `< 0.5%` idle CPU) and keeping `ARMING_DISABLED_NO_GYRO` active. |
| [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h), [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`crsf.c`](../../src/main/rx/crsf.c), [`rx.c`](../../src/main/rx/rx.c) | Under `ARIES_PROBE_DEBUG > 0` only (`0 B` in Clean Release): added `u1RxBytes`, `crsfRcFrames`, and `rxConsumedFrames` counters emitted every 2 s in `ARIES_M10_GPS_BENCH` as `[RX1 rx=... crsf=... task=...]\r\n` only when `UART0` HW+SW TX ring are both idle (zero ISR prints). | Enables single-capture stage fault localization (`UART1` ingress vs `CRSF 0x16/0x17` CRC decode vs `TASK_RX` publish) without altering `[HBHEX]` fields or release footprint. |

#### Cadence Benchmark Summary (`!gyroEnabled` `rxFrameCheck()` Poll Interval)

| Candidate Cadence | Theoretical Max Pickup Latency vs 4 ms ER8 | Single-Buffer Overwrite Risk (`crsfChannelDataFrame`) | Idle Poll CPU Cost (`< 10 us` check on 100 MHz RV32IM) | Verdict |
| :--- | :---: | :--- | :---: | :--- |
| `4000 us` (`250 Hz`) | `~4.0 ms` (up to `~8 ms` if phase jitter slips `3.95 ms < 4 ms`) | Beat-drift overlap possible when ER8 interval jitters `< 4 ms` | `~0.25%` | Deferred (`4 ms` beat hazard) |
| **`2000 us` (`500 Hz`) — Chosen** | **`<= 2.0 ms` (~1 ms mean)** | **Eliminated (`>= 2x` Nyquist margin per 4 ms frame)** | **`< 0.5%`** | **Selected (`SCHEDULER_NO_GYRO_RX_FRAME_CHECK_PERIOD_US`)** |
| `1000 us` (`1000 Hz`) | `<= 1.0 ms` | Eliminated (matches 1 kHz gyro branch rate) | `~1.0%` | Viable fallback if faster CRSF rates used |

---

## 5. Expected vs. Actual Outputs

### 5.1 Host Verification Summary (After Final Edit)

- **Handover Baseline (8 ER8/M10 targets)**: `98 passed, 6 failed` -> **104 / 104 PASS**.
- **No-Gyro Scheduler Pre-Fix RED Baseline**:
  - `SchedulerUnittest`: `12 passed, 1 FAILED` (`TestNoGyroRxFrameAndFailsafeCadence`: `rxFrameCheck = 0`, `failsafe = 0`).
  - `AriesRxNoGyroSchedulerTest`: `1 passed, 3 FAILED` (`MSP_RC` stayed frozen at `1500/1500/1500/885` across all captured frames).
- **Post-Fix C++ Run (`make -C src/test -j4 OBJECT_DIR=/tmp/betaflight-er8-verification ...`)**: **26 / 26 targets PASS (`287 / 287` assertions)**:
  - New/Scheduler suites (`35 / 35`): `scheduler_unittest` (`13/13`), `aries_rx_no_gyro_scheduler_unittest` (`4/4`), `aries_scheduler_integration_unittest` (`16/16`), `aries_m10_gps_probe_unittest` (`2/2`), plus `aries_thin_probe_unittest` (`9/9`).
  - ER8/M10 8 targets (`104 / 104`): `aries_rx_crsf_unittest` (`41/41`), `aries_msp_cli_full_protocol_unittest` (`10/10`), `aries_m10_gps_msp_unittest` (`13/13`), `aries_rx_link_failsafe_edge_unittest` (`14/14`), `aries_m10_gps_startup_unittest` (`2/2`), `aries_m10_gps_bench_unittest` (`5/5`), `aries_target_config_unittest` (`14/14`), `aries_er8_uart1_bench_unittest` (`5/5`).
  - Regression 13 additional targets (`139 / 139`): `aries_uart_rx_unittest` (`26/26`), `aries_uart_hw_unittest` (`21/21`), `aries_uart_tx_drain_unittest` (`29/29`), `aries_phase4_opt_unittest` (`6/6`), `aries_phase5_opt_unittest` (`6/6`), `aries_msp_cli_protocol_edge_unittest` (`13/13`), `rx_rx_unittest` (`0/0` link+run pass), `rx_ranges_unittest` (`1/1`), `rx_crsf_unittest` (`12/12`), `link_quality_unittest` (`5/5`), `rc_controls_unittest` (`12/12`), `io_serial_unittest` (`3/3`), `msp_reboot_unittest` (`5/5`).
- **Post-Fix Python Run (`python3 -m unittest src/test/unit/aries_com_proxy_unittest.py src/test/unit/aries_build_verify_script_unittest.py src/test/unit/aries_er8_capture_unittest.py -v`)**: **24 / 24 PASS** (`5.812 s`).

### 5.2 Cross-Compiled `TARGET=ARIESV3` Deliverables & Footprint Analysis

Both integration variants were rebuilt cleanly under `ARIES_M10_GPS_BENCH=1` (M10 UBX on `UART2`, IST8310 compass on `I2C0`, ER8 CRSF on `UART1`, MSP on `UART0`, `EEPROM_SIZE=8192`, 8 KiB `.stack`):

| Artifact / Variant | Build Flags | `.text` | `.data` | `.bss` | Total Linked SRAM (`dec`) | Headroom vs `247,808 B` | `.bin` Size | `_end` | SHA-256 (`.bin`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| Clean Release ([`betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) / [`betaflight_ARIESV3_er8_m10_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_er8_m10_bench.bin)) | `ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0` | `184,586 B` | `712 B` | `33,544 B` | `218,842 B` | `28,966 B` | `185,300 B` | `0x002376e0` | `ebef856a04c93cea018db447063fc654dfff4a77fb152b6cb61e2366d9fd56f4` |
| Thin-Probe Bench ([`betaflight_ARIESV3_er8_m10_bench_probe.bin`](../../tempfiles/betaflight_ARIESV3_er8_m10_bench_probe.bin)) | `ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0` | `185,626 B` | `712 B` | `33,588 B` | `219,926 B` | `27,882 B` | `186,340 B` | `0x00237b20` | `9b939d85cfe248db905348a03015125b4312d314ed336681e4bc42159f14c363` |

- **Linker & Disassembly Verification**: Linker map verified `ariesProbeRecordUart1RxByte`, `ariesProbeRecordCrsfRcFrame`, and `ariesProbeRecordRxConsumed` in Thin-Probe, and `riscv32-esp-elf-objdump` confirmed **`0x0020cc88 <schedulerServiceRxAndFailsafe>`** (`jal 209a4c <rxFrameCheck>` + `PERIOD_RXDATA_FAILURE` check + `jal 20c9c4 <failsafeUpdateState>`) is called from **both** `gyroEnabled` (`0x203724`) and `!gyroEnabled` (`0x203890`) branches cleanly (whereas the superseded Dec 15 `18:26:27` ELF skipped `rxFrameCheck` at `0x00203608`).
- **ELF Invariants (`aries_elf_invariants_unittest.py`)**: **12 / 12 PASS** for Clean (`ARIES_EXPECT_M10_MAG=1`, `0.600 s`) and **12 / 12 PASS** for Thin-Probe (`ARIES_EXPECT_M10_PROBE=1 ARIES_EXPECT_M10_MAG=1`, `0.537 s`).
- **Physical Verification Status**: **VERIFIED ON SILICON IN NO-GYRO / GYRO-DISABLED BENCH MODE** ([`com9_20261215_191402_proxy.log`](../../tempfiles/com9_20261215_191402_proxy.log): **`1,659`** live `MSP_RC` replies across `16` channels, `76,557` CRSF frames / `76,399` RX-task consumptions, `u1Err=0`, `0` `[BAD CRC]`/`[T2FRZ]`/`[TRAP]`). Physical attached-IMU 1 kHz `gyroEnabled` soak, TX-off failsafe, and outdoor M10 GNSS coexistence remain separate open follow-ups. Flashable `.bin` files are staged under [`tempfiles/`](../../tempfiles/) and [`tempfiles/phase_10/`](../../tempfiles/phase_10/).

---

## 6. 10-Point Silicon Invariant Audit Results (`./src/test/unit/aries/build_verify.sh`)

| Audit Check | Expected Invariant | Clean (`PROBE=0`) Result | Thin-Probe (`PROBE=1`) Result | Status |
| :--- | :--- | :--- | :--- | :---: |
| 1. Git Branch | Permitted branch (`!master`) | `optimization/m10-gps-betaflight-test` | `optimization/m10-gps-betaflight-test` | **PASS** |
| 2. Target ELF Existence | `obj/main/betaflight_ARIESV3.elf` present | Present (`320,936 B`) | Present (`322,220 B`) | **PASS** |
| 3. Total SRAM Footprint | `<= 247,808 B` (`242 KiB`) | `218,842 B` (`28,966 B` free) | `219,926 B` (`27,882 B` free) | **PASS** |
| 4. Execution Origin | `0x00202000` SRAM base | `0x00202000` | `0x00202000` | **PASS** |
| 5. Opcode Audit | `0` RVC (`c.*`), M-ext, or FPU ops | Strictly `0` | Strictly `0` | **PASS** |
| 6. Float Precision | Zero soft double-float helpers | Zero found | Zero found | **PASS** |
| 7. Trap Vector Alignment | 64-byte aligned | `0x00202140` | `0x00202140` | **PASS** |
| 8. PG Registry Bounds | Valid non-overflowing `.pg_registry` | `1,148 B` | `1,148 B` | **PASS** |
| 9. SRAM Upper Ceiling | `_end <= 0x0023E800` | `0x002376e0` | `0x00237b20` | **PASS** |
| 10. Binary Pair Integrity | `.bin` matches paired `.elf` | `185,300 B` verified | `186,340 B` verified | **PASS** |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

### 7.1 Decision & Action Scoring Rubric

| Decision / Action | Score (0-10) | Technical Rationale |
| :--- | :---: | :--- |
| **CRSF Session Reset (`crsfResetSessionState` + `crsfRxDeinit`)** | **10/10** | Eliminates both queued complete frames (`crsfFrameDone`) and residual partial byte cursors (`crsfFramePosition`), resets `serialPort`, and avoids touching non-CRSF ports. Verified across real UART1 replay and restart tests. |
| **Sibling-Safe 16550 UART Quiesce (`mode == 0U` in `uartReconfigure`)** | **10/10** | Masks only the closed UART's `INTR_EN` bit (preserving H19 MMIO atomics and Erratum 1 `FCR=0x00`), clears `DLAB`, zeroes `UART_IE`, drains up to 32 RBR bytes, and gates both polled and IRQ RX paths on `MODE_RX`, keeping `UART0` MSP and `UART2` GPS uninterrupted. |
| **Pre-Teardown Validation & Disarmed Handover (`rxApplySerialReceiverConfig`)** | **9.5/10** | Rejects armed/CLI/MSP-busy/conflicting requests before mutating any live UART/RX state, treats unchanged healthy configs as no-ops, clears all stale channel/RSSI/mode/failsafe state before re-init, and falls back to `RX_PROVIDER_NONE` cleanly on open failure. Minor half-point deduction pending live silicon UI exercise. |
| **`rxChannelIsAvailable()` & Host Test Link Isolation** | **9.5/10** | Directly checking `rxRuntimeState` inside `fc/rc_modes.c` broke standalone tests (`aries_phase4_opt_unittest`) that omit `rx.c`. Exporting `rxChannelIsAvailable()` in `rx.c` with a `#if defined(UNIT_TEST)` weak fallback in `rc_modes.c` enforces exact channel bounds in firmware and tests with `rx.c`, while leaving zero weak symbols in production ELF. |
| **SRAM Footprint Discipline (`+812 B` over M10 Baseline)** | **9.5/10** | Clean integration + no-gyro scheduler binary grew by only `+812 B` RAM total (`218,030 B -> 218,842 B`, `28,966 B` headroom); thin probe (`219,926 B`, `27,882 B` headroom) remains comfortably under the `247,808 B` bootloader-safe ceiling. |
| **Bounded No-Gyro `rxFrameCheck` & Failsafe (`schedulerServiceRxAndFailsafe` @ `2 ms`)** | **10/10** | Eliminated the `1,145`-reply frozen `MSP_RC` defect on physical silicon ([`com9_20261215_191402_proxy.log`](../../tempfiles/com9_20261215_191402_proxy.log): `76,557` CRSF frames / `76,399` task consumptions, `1,659` live `MSP_RC` replies across 5+ minutes with `ARMING_DISABLED_NO_GYRO` intact) while keeping `gyroEnabled` single-consumer when IMU is attached. |
| **Stage-Separated Thin Probe (`[RX1 rx=... crsf=... task=...]`)** | **10/10** | Compiles to `0 B` in release builds (`PROBE=0`) while giving direct `UART1` byte, CRC-valid `0x16` frame, and `TASK_RX` consumption visibility on silicon (`PROBE=1`), confirming near-1:1 pipeline throughput (`rx=2,034,036`, `crsf=76,557`, `task=76,399`, `u1Err=0`). |

### 7.2 Deep-Dive Critique

#### What Went Wrong Previously
- Prior `crsf.c` kept `crsfFramePosition` and `eventDrivenTelemetry` block-local and left `crsfFrameDone`/`crsfChannelData[]`/`crsfFrameErrorCnt` uncleared across `crsfRxInit()`, causing re-initialized sessions to fire stale RC packets or fuse truncated fragments.
- `scheduler()` only called `rxFrameCheck()` and periodic `failsafeCheckDataFailurePeriod()`/`failsafeUpdateState()` inside `if (gyroEnabled)`. Because the integration host suite called `rxFrameCheck()` directly (`aries_rx_crsf_unittest.cc`), a gyro-less bench boot left `rxDataProcessingRequired == false` permanently (`com9_20261215_183707_proxy.log`).
- Initial `rc_modes.c` change referenced `rxRuntimeState` directly, breaking host unit test binaries (`aries_phase4_opt_unittest`) that compile mode evaluation independently of `rx.c`.

#### What Could Have Been Done Better
- `rx.c` and `msp.c` (and `rc_modes.c`) rely on `#if defined(UNIT_TEST)` weak fallbacks so standalone C++ suites compiling subsets of objects link cleanly; long term, explicit test doubles in `Makefile` targets or clearer dependency boundaries would avoid weak stubs even in `UNIT_TEST`.
- Physical Receiver tab response alongside live outdoor M10 GNSS + IST8310 cannot be observed from the VM; confirming no UART IRQ latency starvation across simultaneous `UART0` (`115.2k`), `UART1` (`420k`), and `UART2` (`230.4k`) streams requires the host COM9 proxy capture below.

#### What Were the Good Engineering Insights
- Putting `rxApplySerialReceiverConfig()` validation *before* `closeSerialPort()` + `crsfRxDeinit()` guarantees that an accidental armed switch or conflicting port request (`UART0` MSP / `UART2` GPS) leaves live stick control completely intact.
- Preserving `rv32i_zicsr` + H19 MMIO `INTR_EN` masking during `thejas32_uart_mask_irq()` guarantees UART reconfiguration obeys Erratum 15 (`0` runtime CSR toggles) and Erratum 1 (`FCR=0x00`) under LTO (`-flto-partition=one`).

---

## 8. Physical Hardware Verification (`com9_20261215_191402_proxy.log`) & Gyro-Disabled Bench Disclosure

> [!IMPORTANT]
> **Disclosure for Future Agents (Gyro Setting / State on This Bench):**
> This physical ER8 hardware capture ran with **the gyro inactive / disabled on the bench (`sensors = 0x0000`, `cycleTime = 0`, `ARMING_DISABLED_NO_GYRO = 0x01` across all `1,355` `MSP_STATUS`/`MSP_STATUS_EX` replies)** so that the receiver-only `!gyroEnabled` path (`schedulerServiceRxAndFailsafe()` at `2 ms`) could be isolated and proven end-to-end. **`USE_GYRO` and `DEFAULT_PID_PROCESS_DENOM 8` (1 kHz PID scheduling via `if (gyroEnabled)`) remain enabled in `target.h` and `scheduler.c` when a physical gyro is connected.** Do NOT interpret this no-gyro bench capture as a 1 kHz IMU + PID flight test.

| Bench Metric | Observed Value in [`com9_20261215_191402_proxy.log`](../../tempfiles/com9_20261215_191402_proxy.log) | Interpretation |
| :--- | :--- | :--- |
| **Flashed Firmware Identity (`MSP_BUILD_INFO`)** | `Dec 15 2026 19:09:11`, Board `ARV3` | Exact match to [`betaflight_ARIESV3_er8_m10_bench_probe.bin`](../../tempfiles/betaflight_ARIESV3_er8_m10_bench_probe.bin). |
| **Post-Reboot Capture Span** | `ms=2012` (`19:14:14.223`) -> `ms=314811` (`19:19:27.021`), `5m12.8s` continuous (`117` `[HBHEX]` lines) | Zero traps, zero `[T2FRZ]` freezes, zero `[BAD CRC]`, zero proxy stalls; `minSp=0x00237A40`, `ok=1`, `u1Err=0`, `u2Err=0`, `i2c0Err=2` (boot NACK only), `spi3=0`. |
| **`[RX1]` Stage Pipeline (`151` records)** | Start: `rx=8906 crsf=335 task=336` -> End: **`rx=2034036 crsf=76557 task=76399`** | Sustained `2.03 MB` UART1 CRSF ingress, `76,557` CRC-valid RC frames, `76,399` `TASK_RX` consumptions (~1:1 pipeline), `u1Err=0`. |
| **Configurator `MSP_RC` (`1,659` replies, `16` channels)** | Roll (`CH1`): `995..2012` (`57` vals)<br>Pitch (`CH2`): `997..2012` (`66` vals)<br>Yaw (`CH3`): `989..1994` (`50` vals)<br>Throttle (`CH4`): `989..2010` (`73` vals)<br>AUX1 (`CH5`): `1000/2000`; AUX2 (`CH6`): `1165..2000` (`16` vals); AUX3 (`CH7`): `1000/1503/2000`; AUX4 (`CH8`): `1000/2000` | Every stick axis and 4 AUX controls moved live in Betaflight Configurator (`198` `>= 40 us` step transitions); `CH9..CH16` `[2000, 1503, 1500..1500]`. |
| **`MSP_STATUS` / `MSP_STATUS_EX` (`1,355` replies)** | `sensorMask = 0x0000`, `cycleTime = 0`, `armDisableFlags` in `{0x81, 0x10001, 0x10081}` | `ARMING_DISABLED_NO_GYRO` (`0x01`) persistently enforced; Configurator feature mask `0x10400088` (`RX_SERIAL`, `GPS`, `AIRMODE`, `ANTI_GRAVITY`). |
| **CLI Probe / Indoor Notes (`[M10]`)** | `11` `[STRAY 0x02]` CLI queries (`get rx_uart`, `peripherals`, etc.) -> `maxLoopUs` latched `65535`, `i2c2Err` `0->9`; `[M10 rx=0 nav=0 fix=0]` | Known Configurator CLI probe loop spike (`65535 us`) and indoor GNSS absence (`[M10 rx=0]`). |
| **Remaining Physical Follow-Ups** | Attached-IMU `1 kHz` `gyroEnabled` run, TX-off RX loss / failsafe recovery timing, and outdoor M10 GNSS + ER8 coexistence | TX stayed powered on across this capture (`ARMING_DISABLED_RX_FAILSAFE` bit `0x04` never needed). |
