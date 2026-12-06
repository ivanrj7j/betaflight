# Evaluation node 18 — ARIESV3 flight and runtime audit

## 1. Executive summary and traceability

Source baseline `792c06633` on `optimization/nidar-v2-2-footprint-and-nav`. Batch 3 followed inputs into flight decisions and actuator outputs. Batch 1 followed the same build through linker layout, startup, interrupt masking, scheduling, reset, and release verification. The reports include the triggering conditions, affected profiles, source locations, and suggested regression cases. [Flight audit](../../logs/dev/phase_10_audit_batch_3_navigation_flight_control_failsafe.md) · [Runtime audit](../../logs/dev/phase_10_audit_batch_1_memory_runtime_build.md)

## 2. Decision scoring

| Decision | Score | Evidence |
| --- | --- | --- |
| Gyro failure propagation | 9/10 | Fixed: `spiInternalReadWriteBufPolled()` propagates timeout/failure via `bus->transferFailed`, releases CS `IOHi`, and `mpuGyroReadSPI()`/`mpuAccReadSPI()` abort cleanly (`AriesSpiHwTest` `29/29`). Physical gyro bench test pending. |
| Rescue request and executor state | 9/10 | Fixed: `core.c` synchronizes `BOXGPSRESCUE` with live executor/GPS state, falls back to descent on fix loss, and calls `flightPlanNavClearStagedPlan()` when inactive (`ArmingPrevention` + `RescueDispatch` `14/14`; Phase 9 `25/50 Hz` `3/3`). |
| Runtime PID cadence | 9/10 | Fixed: `validateAndFixGyroConfig()` and `gyroSetTargetLooptime()` enforce `>= 1000 us` (`<= 1.0 kHz`) even with `useContinuousUpdate` enabled (`Phase8MavlinkBootTest` `4/4`). |
| Release verification | 10/10 | Fixed: `build_verify.sh` checks 16-bit encoding widths (`[0-9a-fA-F]{4}`), `c.*`, M-ext/FPU opcodes, `_end <= 0x0023E800`, and `objcopy -O binary` `.bin` byte equality (`AriesBuildVerifyScriptTest` `6/6`, `aries_linker_unittest` `13/13`, `build_verify.sh` `10/10` across all 5 builds). |
| SRAM layout, stack monitor, and timebase | 9/10 | Fixed: `taskStackCheck` uses `volatile` accumulators + `STACK_LOW_MARGIN_BYTES` (`160 B` `bench`, `128 B` `mavlink_only`) and `cycleCounterInit()` rebases `micros()`/`millis()` (`AriesSystemTimeTest` `25/25`, `Phase10ArtifactTest` `6/6`). Physical peak stack & warm-reset bench confirmation pending. |

## 3. Source critique

- **Resolved failure paths.** All 13 findings across Batch 1 and Batch 3 are remediated in C, linker verification, and unit suites ([`bus_spi.c`](../../src/main/drivers/bus_spi.c), [`accgyro_mpu.c`](../../src/main/drivers/accgyro/accgyro_mpu.c), [`config.c`](../../src/main/config/config.c), [`gyro_init.c`](../../src/main/sensors/gyro_init.c), [`motor.c`](../../src/main/drivers/motor.c), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c), [`core.c`](../../src/main/fc/core.c), [`gps.c`](../../src/main/io/gps.c), [`stack_check.c`](../../src/main/drivers/stack_check.c), [`system.c`](../../src/platform/ARIES/system.c), [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh)).
- **Test alignment notes.** [`aries_phase7_nav_pvt_unittest.cc`](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc#L143-L162) (`WrongPayloadLength_DoesNotPublishStaleFields`) was updated to advance `priorTow` (`123400` -> `123410` -> `123420`) across its three invalid-length assertions so `NAV-6` epoch de-duplication is honored. [`motorOutputReordering`](../../src/platform/ARIES/pwm_motor_aries.c#L365-L385) treats all-zero struct defaults as identity while validating non-zero permutations.
- **Evidence retained.** All 4 staged Phase 10 ELF/BIN pairs (`8/8` `SHA256SUMS`), `LEAN_MSP`, `H19` atomics, `0` RVC/M-ext/FPU/double-float invariants, and non-trivial `taskStackCheck` bodies verify cleanly on toolchain outputs. [Phase 10 artifacts](../../tempfiles/phase_10/SHA256SUMS) · [Remediation signoff](../../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-audit-batch-1--batch-3-remediation-sign-off)

## 4. Verification status

Post-fix host and toolchain verification passed completely: `62/62` C++ unit suite runs (`1,197/1,197` assertions including `ARIES_PHASE9_RATE_HZ=25` and `50 Hz`, zero skips), `54/54` Python tests (`10/10` `aries_elf_invariants_unittest.py`, `6/6` `Phase10ArtifactTest`, `6/6` `AriesBuildVerifyScriptTest`, `24/24` `AriesPhase8BenchTest`, `8/8` `AriesComProxyTest`) + `py_compile`, `build_verify.sh` `10/10` on all five builds (`LEAN_MSP` + all 4 staged Phase 10 builds), and `8/8` `SHA256SUMS`. Physical silicon checks with attached Header J1 gyro, 4-channel ESC output ordering, warm-reset telemetry timing, and runtime stack high-water observation remain pending host flashing by the user. [Flight evidence](../../logs/dev/phase_10_audit_batch_3_navigation_flight_control_failsafe.md#3-existing-tests-and-silicon-evidence) · [Runtime evidence](../../logs/dev/phase_10_audit_batch_1_memory_runtime_build.md#3-verification-and-silicon-invariants) · [Remediation signoff](../../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-audit-batch-1--batch-3-remediation-sign-off)
