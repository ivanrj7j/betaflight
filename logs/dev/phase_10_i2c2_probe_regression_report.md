# ARIESV3 I²C2 regression after the Batch 2 timeout change

2026-12-08 · `optimization/nidar-v2-2-footprint-and-nav` · remediation worktree based on `15214a0fd` · D4 capture verdict and test-first follow-up

The next capture confirmed the ready-phase fix and exposed 17 total-deadline aborts. The probe output was moved to the UART queue for the next bench comparison. [Follow-up verdict, tests and firmware](phase_10_i2c2_probe_uart_queue.md)

## 1. Finding

`ariesI2cPoll()` discarded transfers because **software arrived after the 2,500 µs phase limit**, even when the expected ready bit was already asserted and the controller reported no NACK. The new pre-step phase check made the interval between scheduler visits part of the hardware timeout. The ADS1015 worker widens that interval by applying its 1,500 µs sampling gate before servicing a pending transaction. The probe confirms the abort mechanism. Its counters cannot timestamp when a ready bit first became asserted or identify which task delayed a specific poll. [Probe capture](../../tempfiles/i2c_betaflight.log#L250-L273) · [Pre-step abort](../../src/platform/ARIES/bus_i2c_aries.c#L342-L413) · [ADC service gate](../../src/platform/ARIES/adc_aries.c#L172-L218)

## 2. Capture reconstruction and chronology

Reconstructed `[HBHEX]` and `[I2C2D]` from serial RX in `i2c_betaflight.log`, joining split TEXT lines and bytes from RX `HEX` dumps. All 33 I²C diagnostics were complete and matched the adjacent heartbeat's I²C2 error count. In every row `stepRdy == i2c2Err`; `stepHung`, `txnRdy`, `txnHung`, `nack` and `rxFfe` were zero. Phase 3 and phase 5 were the only last-abort phases observed. Counters reset between the first row and the next boot. [Probe field order](../../src/platform/ARIES/aries_probe.c#L182-L202) · [Example split RX packets](../../tempfiles/i2c_betaflight.log#L7843-L7857)

| Boot-relative time | I²C2 ready-phase aborts | Max poll gap / phase age / transaction age | Last phase and registers |
| --- | ---: | --- | --- |
| Before restart, 15.011 s | 25 | 9,938 / 9,932 / 11,648 µs | `3`, `0x19`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L6-L9) |
| After restart, 5.011 s | 64 | 2,757 / 2,751 / 4,928 µs | `3`, `0x19`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L250-L255) |
| 10.012 s | 109 | 2,850 / 2,844 / 5,336 µs | `3`, `0x19`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L256-L261) |
| 20.013 s | 209 | 10,279 / 10,273 / 11,691 µs | `5`, `0xBA`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L268-L273) |
| 40.014 s | 215 | 10,291 / 10,285 / 11,691 µs | `3`, `0x19`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L292-L297) |
| 80.016 s, Configurator connected | 261 | 49,445 / 49,439 / 49,471 µs | `3`, `0x19`, `0x00`. [Capture](../../tempfiles/i2c_betaflight.log#L1544-L1547) |
| 160.547 s, after disconnect | 344 | 49,445 / 49,439 / 49,471 µs | `3`, `0x19`, `0x00`, with 45,206 successful transactions in this boot. [Capture](../../tempfiles/i2c_betaflight.log#L12383-L12392) |

Phase 3 is `ARIES_I2C_WR_WAIT_TXC`, which waits for a register-address or data write to finish. Phase 5 is `ARIES_I2C_RD_WAIT_ADDR_TXC`, which waits for the read address to finish. `SR0=0x19` and `SR0=0xBA` both assert `TxC` (`0x10`). The latter also asserts `RxC` (`0x80`). `SR1=0` in both cases. These are ready observations of the current phase. A ready phase can still need more steps before the transaction finishes. [State enum](../../src/platform/ARIES/bus_i2c_aries.c#L66-L75) · [Write phase](../../src/platform/ARIES/bus_i2c_aries.c#L217-L248) · [Read phase](../../src/platform/ARIES/bus_i2c_aries.c#L261-L318) · [Register bits](../../src/platform/ARIES/include/platform/i2c_aries.h#L25-L39)

The boot at `22:15:11` was followed by 209 errors in 20 seconds and six over the following 20 seconds. Configurator connected at `22:16:27` and identified the `Dec 8 2026 22:10:54` firmware, by which time 258 errors had occurred. The preceding `audit2` image without the extra `[I2C2D]` line had already reached 222 errors at 20 seconds, compared with one I²C2 error in the recorded pre-remediation `p10` run. The boot burst therefore predates the diagnostic build and reproduces without a Configurator session. I²C0 stayed at two in the probe heartbeats. The staged diagnostic BIN matched the SHA-256 recorded at D3. [Configurator and build](../../tempfiles/i2c_betaflight.log#L12396-L12418) · [Earlier audit2 capture](../../tempfiles/betaflight_audit2.log#L1445) · [D3 artifact record](../../knowledgebase/code_audit/19_PHASE10_AUDIT2_I2C2_SILICON_REGRESSION_DEBUG.md)

## 3. Hypothesis verdicts and remaining questions

| Hypothesis | Verdict | Evidence and limit |
| --- | --- | --- |
| `H1` · The pre-step timeout aborts a ready phase after a late poll. | **Confirmed.** | Matching ready-phase timeout and heartbeat counts across all 33 records. At 5 and 10 seconds the maximum transaction age is below 10 ms, which isolates the phase check early in the run. |
| `H2` · The TX FIFO readiness change leaves the controller hung. | **Refuted as the recorded abort mechanism.** | Every decoded I²C2 abort had the awaited `TxC` observation and no NACK. The log has no wire capture or before/after read of each status register to characterize all TXCLR or stale-bit behavior. Treat those questions independently if evidence changes. |
| `H3` · U9 NACK or RX FIFO underflow produces the recorded errors. | **Refuted as the recorded abort mechanism.** | `nack=0`, `rxFfe=0` and `stepHung=0` for the entire capture, with many successful transactions. This does not establish analog calibration or electrical margins. |
| Which work delayed each poll | **Inconclusive.** | ADC's 1.5 ms gate skips the nominal next 1 ms system tick. The early burst overlaps the expected SPI3 erased-tail scan window, but the capture contains no scan-state marker or per-task event timing. The synchronous UART probe can also add jitter. |

The probe classifies a timeout as a phase timeout first when both thresholds are exceeded. A zero `txnRdy` or `txnHung` count therefore cannot prove that `10,000 µs` was never exceeded. `gap`, `pDt`, and `tDt` are cumulative maxima. Their displayed values cannot identify the duration or task at the last abort. The early 4,928 and 5,336 µs maximum transaction ages are the clean evidence for phase-only failures. [Probe classifier](../../src/platform/ARIES/bus_i2c_aries.c#L367-L403)

`TASK_MAIN` is nominally 1 kHz, so an unconditional 1.5 ms gate creates about 2 ms between ADC visits at steady cadence. A 500 µs SPI3 service dispatch plus other work can push a visit beyond the 2.5 ms phase threshold. The roughly 100–110 bytes emitted for two probe lines require about 9 ms of UART wire time at 115,200 baud in 8N1. The transmit routine waits for THRE, so the extra diagnostic can perturb loop timing even when it starts on an idle port. The 49 ms outlier is unassigned. The earlier non-diagnostic audit2 run shows the regression without this extra diagnostic. BMP388 and LIS3MDL use the same polled controller logic on I²C0, but their attached-hardware behavior is outside this capture. [System task](../../src/main/fc/tasks.c#L158-L173) · [Task frequencies](../../src/main/fc/tasks.c#L436-L438) · [SPI3 tail scan](../../src/main/flight/aries_logger.c#L815-L841) · [UART transmit](../../src/platform/ARIES/system.c#L251-L268) · [Hardware confirmations](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)

## 4. Remediation guide for the implementation pass

1. **Split the phase wait limit from the whole-transaction deadline.** A poll within the total budget should accept valid phase progress even when the phase age has reached 2,500 µs. Use the existing state handler to validate TxC, STPS, NACK and FIFO conditions. Apply the phase timeout only when the current phase still cannot progress. Retain the inclusive 10,000 µs transaction limit and existing bounded recovery for this pass. The capture cannot justify widening it. Track the cause of any remaining total-deadline abort separately from the phase wait. [I²C FSM](../../src/platform/ARIES/bus_i2c_aries.c#L187-L338) · [Blocking wait](../../src/platform/ARIES/bus_i2c_aries.c#L419-L434)
2. **Separate active transfer service from conversion admission.** Have each normal system visit advance pending I²C2 work while the ADC FSM is waiting on a write or read. Keep new conversion admission, conversion dwell and error backoff governed by their existing timing. Avoid an extra command or an extra publication when completion and the sampling tick coincide. If bus service is centralized, consume the original request's recorded outcome. ADC currently calls `i2cBusy()` on the bus, while the shared sensor wrappers have sequence-owned outcomes. Account for both before adding other callers. Review active I²C0 service cadence using representative sensor task gaps. [ADC update](../../src/platform/ARIES/adc_aries.c#L172-L235) · [Sequence APIs](../../src/platform/ARIES/bus_i2c_aries.c#L623-L657) · [Per-device wrappers](../../src/main/drivers/bus_i2c_busdev.c)
3. **Keep the existing error and safety controls.** NACK, inconsistent RX/FIFO state, still-waiting phases and the total deadline must complete the owning transaction once with an error, release the controller, and avoid refreshing ADC validity on failure. Check the ADC's 250 ms data-age behavior and that stale samples stop affecting consumption. Keep SPI3 tail verification and established recovery logic while testing contention. Verify phase observations against VEGA Wire8 and the SDK. STM32 and ESP32 help compare driver contracts and use different completion machinery. [ADC validity](../../src/platform/ARIES/adc_aries.c#L144-L163) · [VEGA board Wire8](../../lib/vega-bsp/cores/arduino/Wire8.cpp) · [VEGA SDK I²C](../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c) · [STM32 I²C](../../src/platform/STM32/bus_i2c_ll.c) · [ESP32 I²C](../../src/platform/ESP32/bus_i2c_esp32.c)
4. **Verify on target after the approved implementation.** Run the updated host suite and all existing driver, scheduler and logger controls. Compare a normal clean build with the diagnostic under matching cold boot and warm reboot. Capture at least 30 seconds before Configurator attaches and another minute during polling and after disconnect. The recurring ready-phase abort count should disappear, successful transactions and ADC freshness should remain steady, and deliberately hung phases must still terminate. Separate total-deadline events from phase events when both deadlines expire. Correlate SPI3 scan start and end with poll gaps using low-overhead capture so the probe does not create the same timing perturbation. Keep the release profile's existing wire protocol and build constraints. [Build and bench procedure](opt_phase_10_audit_batches_2_4_implementation_guide.md#verification-and-handoff)

## 5. Updated unit tests and baseline results

| Test | Arrangement and expected behavior | Actual on the audited firmware |
| --- | --- | --- |
| `AuditDrv7_PhaseTimeoutRequiresStopToStillBePending` | Exercise one tick before, at and after the 2.5 ms phase boundary across wrap. A ready STOP succeeds while a still-pending STOP times out once; the next transaction succeeds. | Rejects ready STOP at and after the limit. Still-pending boundary and recovery controls pass. [Test](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L498) |
| `AuditI2c2Probe_ReadyTransmitSurvivesLatePollAndPreservesErrors` | Recreate phases 3 and 5 using `0x19` and `0xBA` with a 2,757 µs deferred poll. Verify read bytes and the original request's result even after a later successful request. Inject a true NACK in both phases and check that it stays a failure. | Both ready successes abort. Healthy read bytes stay at their canaries. Both NACK and retry controls pass. [Test](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L545) |
| `AuditI2c2Probe_AdcServicesLiveTransferOnNextMainTick` | Simulate 1 ms and 2.757 ms system visits after an ADS1015 write. Check service on the first visit, no duplicate conversion, a valid sample at the fixture's expected ADC scale and no new bus error. | The 1 ms visit leaves the operation pending, the next visit records a timeout, and no fresh ADC value is published in the test interval. [Test](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L607) |
| `AuditDrv7_ProgressCannotExtendTheTransactionDeadline` | Allow each phase to progress inside its phase budget until the independent 10 ms deadline. Reject completion on that deadline. | Passes, alongside the existing NACK, ADC staleness, barometer, compass and recovery tests. [Test](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L648) |

```sh
aries_i2c_objects=$(mktemp -d /tmp/aries-i2c2-audit.XXXXXX)
make -C src/test -k -j6 OBJECT_DIR="$aries_i2c_objects" USE_COVERAGE= \
  CXX='g++ -D_Static_assert=static_assert' \
  test_aries_phase6_i2c_sensors_unittest test_aries_adc_i2c_battery_unittest \
  test_aries_phase10_integration_unittest test_aries_phase10_logger_unittest
```

Four focused suites compiled and ran **62 cases**. **59 passed**, with **three expected failures** from the current timeout order and ADC service gate. The results apply to the remediated working tree with the diagnostic sources already present. This follow-up changes only tests and documentation, with no new firmware artifact or physical bench run.

## 6. Evidence scores

| Decision or observation | Score | Basis |
| --- | --- | --- |
| Ready-phase abort mechanism | 10/10 | Every captured diagnostic reconciles with the heartbeat and reports the expected ready bit with no hardware error flag. |
| Scheduler contribution | 7/10 | The ADC gate demonstrably skips the next nominal visit. Per-task origin of the long gaps and exact SPI3 scan interval remain open. |
| Regression coverage | 9/10 | Covers both observed phases, inclusive boundaries, counter wrap, NACK, owned outcomes, ADC cadence and the unchanged whole-transaction guard. |
| Physical closure | 5/10 | The diagnostic capture isolates the failure. Corrected timing and actual peripheral behavior require post-implementation verification. |
