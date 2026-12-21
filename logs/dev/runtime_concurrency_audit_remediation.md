# ARIES Runtime Concurrency Audit Remediation (Batches 1–8)

- **Date:** 2026-12-21
- **Branch:** `optimization/m10-gps-betaflight-test` (baseline `2f1c0919d`)
- **Target Silicon:** C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32I @ 100 MHz, 248 KB SRAM, 0 RVC)
- **Audit Scope:** [`knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md`](../../knowledgebase/code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md) (`4+5+5+4+3+3+5+7 = 36` findings; `NAV-8` excluded as previously reported)
- **TDD Notes:** [`logs/dev/runtime_concurrency_audit_tdd_notes.md`](runtime_concurrency_audit_tdd_notes.md)

---

## 1. Executive Summary

All 36 findings across the 8 batches of the ARIES runtime concurrency audit were remediated via strict TDD: Step 1 regression tests were written and verified failing (`49` defect regressions + `1` passing safety control = `50` new tests), followed by minimal, triple-referenced production fixes applied one batch at a time across Batches 1–8. Every affected host unit test suite, Python verifier, ELF invariant check, and the 10-point `build_verify.sh` silicon audit passes.

---

## 2. Summary of Fixes by Batch

| Batch | Findings | Files Modified | Key Changes |
| :---: | :--- | :--- | :--- |
| **1** | `RT1-01..RT1-04` | [`aries_logger.c`](../../src/main/flight/aries_logger.c), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c), [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h), [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`scheduler.c`](../../src/main/scheduler/scheduler.c) | Capped SPI3 logger chunks to `128 B` (`132 B` wire = `84.48 us` @ `12.5 MHz`) and dispatch budget to `100 us`; anchored Timer 1 PWM reloads to `aries_frame_start_cycles`; moved `[T2FRZ]` printing out of Timer 2 ISR into `ariesProbeTickMain()`; recomputed `nextTargetCycles` after realtime gyro PLL lock. |
| **2** | `RT2-01..RT2-05` | [`io/serial.c`](../../src/main/io/serial.c), [`drivers/serial.c`](../../src/main/drivers/serial.c), [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`i2c_aries.h`](../../src/platform/ARIES/include/platform/i2c_aries.h), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c), [`ina219_aries.c`](../../src/platform/ARIES/ina219_aries.c), [`mavlink.c`](../../src/main/telemetry/mavlink.c) | Bounded `waitForSerialPortToFinishTransmitting()` (`250 ms`) and `serialWriteBufBlocking()` (`100 ms` / `50,000` polls, preserving `schedulerIgnoreTaskExecTime()`); added `bestFittingTask` fallback when deferred tasks miss fit check; added single-waiter `ariesI2cRequestTurn()` fairness (`20 ms` expiry); allowed urgent/heartbeat MAVLink bypass past backpressured bulk queue head. |
| **3** | `RT3-01..RT3-05` | [`serial_uart.c`](../../src/main/drivers/serial_uart.c), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c) | Snapshotted UART head/tail once per query with capacity clamp; reused cached `lsr` for trailing TX check in `uartIrqHandler()`; switched gyro EXTI deadline comparisons to signed wrap-safe diffs with `> 0` modulo guards; added 8-slot per-client `addr7` I²C completion tracking. |
| **4** | `RT4-01..RT4-04` | [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`crsf.c`](../../src/main/rx/crsf.c), [`gps.c`](../../src/main/io/gps.c), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c) | Snapshotted `gyro->detectedEXTI`/`gyroSyncEXTI` coherently; guarded `crsfCheckRssi()` expiry clears atomically; added `gpsResetUbxParser()` + bounded `512 B` RX flush on baud change; added `ARIES_I2C_ABORT_WAIT_STPS` so `abort` holds `busy = true` until `STPS == 1` or `2,500 us`. |
| **5** | `RT5-01..RT5-03` | [`io_aries.c`](../../src/platform/ARIES/io_aries.c), [`compass_ist8310.c`](../../src/main/drivers/compass/compass_ist8310.c), [`accgyro_spi_icm426xx.c`](../../src/main/drivers/accgyro/accgyro_spi_icm426xx.c) | Wrapped `IOToggle()` read-modify-write in re-entrant `thejas32_atomic_enter()`/`exit()`; added `busBusy(dev, &busError)` and `pendingSample` gating in `ist8310Read()` (no false freshness on DRDY timeout); replaced unchecked `spiWriteReg()` calls in `icm426xxGyroInit()` with checked `spiWriteRegRB()` early abort. |
| **6** | `RT6-01..RT6-03` | [`aries_logger.h`](../../src/main/flight/aries_logger.h), [`aries_logger.c`](../../src/main/flight/aries_logger.c), [`msp.c`](../../src/main/msp/msp.c), [`system.c`](../../src/platform/ARIES/system.c) | Added `probeGapStrict` / `failProbeScan()` so boot recovery accepts writer-skipped erased gaps onto valid authenticated frames while failing closed on partial-erase residue (`AuditTel3` preserved); added bounded `ariesLoggerFlushPendingClose(200000U)` in `mspRebootFn()`; added `thejas32_quiesce_i2c_for_reset()` for `I2C0` and `I2C2` before warm jump. |
| **7** | `RT7-01..RT7-05` | [`stack_check.c`](../../src/main/drivers/stack_check.c), [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c), [`gyro.c`](../../src/main/sensors/gyro.c) | Raised `STACK_LOW_MARGIN_BYTES` `256 -> 512U` (`> 304 B` UART1+CRSF IRQ chain); converted `taskStackCheck()` to monotonic `lowWaterPtr` + rotating `512 B`/tick word scan; tracked `minSpSeen` inside `ariesProbeTimer2Isr()`; added `1–20 ms` exponential backoff on SPI timeouts; skipped failed reads in `gyroUpdate()` so stale rates never increment `sampleCount`. |
| **8** | `RX8-01..RX8-07` | [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`crsf.c`](../../src/main/rx/crsf.c), [`tasks.c`](../../src/main/fc/tasks.c), [`rx.c`](../../src/main/rx/rx.c), [`failsafe.h`](../../src/main/flight/failsafe.h), [`failsafe.c`](../../src/main/flight/failsafe.c), [`core.c`](../../src/main/fc/core.c), [`rc_controls.c`](../../src/main/fc/rc_controls.c) | Added `2 ms` clean-idle UART1 IRQ rearm alongside 5-visit rule; atomically snapshotted CRSF frame + paired `crsfChannelDataFrameTimeUs`; replaced global CRSF scale with per-channel scale/offset and returned `RX_FRAME_PENDING` for AUX-only `0x17` subsets; published modes and `rcCommand` in one `RX_STATE_CHECK` dispatch without blocking `RXLOSS`; anchored `RXLOSS` and `failsafeOnValidDataReceivedAt()` to ISR arrival time; moved `updateActivatedModes()` ahead of `processRcStickPositions()`; preserved microsecond remainder in stick dwell timer. |

*Residual note:* The per-byte `4096`-iter spin guard in `spi3_flash_aries.c` was left untouched pending a clock-advancing host MMIO hook.

---

## 3. Verification Outputs

- **Batch 5 suites (sandboxed):** `166 passed, 2 failed` (both unfixed Batch 6/7 tests at the time).
- **Batch 6 + `msp.c`-linking suites (sandboxed):** `219 passed, 2 failed` (both unfixed Batch 8 tests at the time; `AuditRt6_01..03` and `AuditTel3` ×2 PASS).
- **Batch 7 suites (sandboxed):** `144 passed, 0 failed` (`AuditRt7_01..05` PASS).
- **Batch 8 suites (sandboxed):** `192 passed, 0 failed` across 14 suites (`AuditRx8_01..07` PASS; `arming_prevention`, `flight_failsafe`, `flight_failsafe_rescue` built with `'CXX=g++ -D_Static_assert=static_assert'`).
- **Python host suites (sandboxed):** `20/20 passed` (`aries_com_proxy_unittest.py`, `aries_build_verify_script_unittest.py`).
- **RISC-V cross-build (`make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4`):**
  - `text = 170,790`, `data = 668`, `bss = 32,948`, `dec = 204,406` (`43,402 B` headroom below `247,808 B` / `242 KB`).
  - Raw binary: `171,460 B` copied to [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) and [`tempfiles/runtime_audit_fixes/betaflight_ARIESV3.bin`](../../tempfiles/runtime_audit_fixes/betaflight_ARIESV3.bin).
- **ELF invariants (`aries_elf_invariants_unittest.py -v`):** `11 passed, 1 skipped` (opt-in IST8310 build check skipped on default build).

### 10-Point Silicon Invariant Audit (`build_verify.sh`)

| Check | Result | Value |
| :--- | :---: | :--- |
| 1. Git Branch | PASS | `optimization/m10-gps-betaflight-test` |
| 2. Target ELF Exists | PASS | `obj/main/betaflight_ARIESV3.elf` |
| 3. Total Footprint | PASS | `204,406 / 247,808 B` (`43,402 B` headroom) |
| 4. Execution Origin | PASS | `0x00202000` |
| 5. Compressed/M/FPU Opcodes | PASS | `0` |
| 6. Double-Precision Float Helpers | PASS | `0` |
| 7. Trap Vector Alignment | PASS | `0x00202140` (64-byte aligned) |
| 8. PG Registry Bounds | PASS | `1,120 B` |
| 9. SRAM Upper Bound Ceiling | PASS | `_end 0x00233e80 <= 0x0023E800` |
| 10. Binary Output Match | PASS | `171,460 B` matched against ELF |

---

## 4. Retrospective & 0–10 Decision Scoring

| Decision | Score | Rationale |
| :--- | :---: | :--- |
| Per-batch TDD Step 1 -> Step 3 execution | 9.5/10 | Caught subtle interactions (Batch 2 `schedulerIgnoreTaskExecTime` mock hook, Batch 6 `AuditTel3` fail-closed gap rules, Batch 8 `PERIOD_RXDATA_FAILURE` `11 ms` cadence and AUX-only `0x17` contract) immediately. |
| Preserving existing safety guards during fixes | 9.5/10 | Kept `AuditTel3` partial-erase fail-closed rejection, `TriggerWriteFailureRetries` deferred-sample acknowledgment, and `Test_UART1_PollRx_SingleLsrReadNoiseTrackingWithoutDoubleClear` intact without weakening checks. |
| Leaving `spi3_flash_aries.c` per-byte guard deferred | 7.5/10 | Avoids speculative changes without a clock-advancing host MMIO hook; tracked explicitly as residual work. |
| Physical silicon verification status | Pending | Host, RV32IM ELF, and `build_verify.sh` checks are all green; user host flash and live bench confirmation remain pending. |

---

## 5. Post-Commit Regression Fixes & Default Full Combined Build (2026-12-21)

After auditing commit `42bd093fc` and reviewing `tempfiles/com10_20261218_200444_proxy.log`, four code regressions/edge cases were fixed and the default build mandate was updated across agent documentation:

1. **[`src/main/rx/rx.c`](../../src/main/rx/rx.c):** Added `hasLastValidRxFrameTimeUs` and computed wrap-safe `cmpTimeUs(micros(), lastValidRxFrameTimeUs)` age anchored to monotonic `millis()` before calling `failsafeOnValidDataReceivedAt(...)` (prevents 71.6-min `micros()` rollover false failsafe and handles `t == 0`).
2. **[`src/main/flight/aries_logger.c`](../../src/main/flight/aries_logger.c):** Added `loggerIsDisarmedProbe()` (`500 us` dispatch budget, gyro-window bypass, `256 B` blank-tail scan chunks while disarmed) and `probeFromTornPage` (fail closed immediately on any non-`0xFF` byte after a torn page).
3. **[`src/main/rx/crsf.c`](../../src/main/rx/crsf.c):** Paired `crsfChannelDataFrameTimeValid` atomically with `crsfChannelDataFrameTimeUs` and tracked `crsfSubsetFlightMask` so `0x17` subset frames report `RX_FRAME_COMPLETE` only after all four primary flight channels update.
4. **[`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c):** Included `checkCycles` in the `bestFittingTask` fallback `fitCycles` calculation to match `fitsNow`.
5. **Test updates:** Added `Regression_SkipTornPageFollowedByValidFrame_FailsClosed`, `Regression_DisarmedBlankProbe_Uses256ByteChunks`, `Regression_CrsfPartialFlightSubset_WaitsUntilAllPrimaryFlightChannelsUpdated`, and `Regression_FailsafeTimestamp_PreservesMonotonicityAcrossMicrosWrap` (calling `failsafeStartMonitoring()`), plus the missing `timeMs_t millis(void)` stub in [`src/test/unit/aries_phase8_mavlink_boot_unittest.cc`](../../src/test/unit/aries_phase8_mavlink_boot_unittest.cc) (needed by `io/serial.c:705` from Batch 2).
6. **Default build mandate docs:** Updated `AGENTS.md`, [`DEVELOPMENT_GUIDE.md`](../../DEVELOPMENT_GUIDE.md), and [`.agents/skills/knowledge-update/SKILL.md`](../../.agents/skills/knowledge-update/SKILL.md) to ship the full combined profile (`ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0`) by default while keeping bare `ARIES.mk` defaults intact for legacy target-config tests.

- **Host tests (sandboxed):** All 17 affected unit test suites PASS.
- **Full combined RISC-V build:** `text = 174,178`, `data = 1,052`, `bss = 37,884`, `dec = 213,114 / 247,808 B` (`34,694 B` headroom), `_end = 0x00236080 <= 0x0023E800`, PG registry `1,176 B`, trap vector `0x00202140`, `0` RVC/M/FPU/double-float.
- **Binary artifact:** `175,232 B` (`SHA-256: 7b173acdfcd84000feba4d313405174f7f1d8bc5f467979145928353b4f15163`) copied to [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) and [`tempfiles/runtime_audit_fixes/betaflight_ARIESV3.bin`](../../tempfiles/runtime_audit_fixes/betaflight_ARIESV3.bin).
- **ELF invariants & `build_verify.sh`:** `12/12` passed (`ARIES_EXPECT_M10_MAG=1 ARIES_EXPECT_M10_PROBE=1`), `10/10` `build_verify.sh` passed.
