# Optimization Phase 06: Non-Blocking `_REG8` I2C Bus (`I2C0/1/2`), Split-Tick `ADS1015` (`U9` @ `0x48`) & Provisional `BMP388` / `LIS3MDL` Bringup

## 1. Header & Traceability

- **Phase ID**: Opt-06 (Phase 6 of 10-Phase Optimization & NIDAR Bringup Plan)
- **Date / Timestamp**: 2026-12-05
- **Git Commit**: `0a671c251` (plus Phase 6 working-tree changes)
- **Active Branch**: `optimization/nidar-v2-2-footprint-and-nav` (strictly non-`master`)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz (`0x00202000`–`0x0023E7FF`, 242 KB bootloader-safe SRAM)
- **Datasheets & Roadmap References**:
  - [`knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) (Phase 6)
  - [`knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](../../knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md) (`U9` `ADS1015`, `I2C2` `0x10001000` `_REG8`)
  - [`knowledgebase/datasheets/ads1015.pdf`](../../knowledgebase/datasheets/ads1015.pdf), [`knowledgebase/datasheets/bmp388.pdf`](../../knowledgebase/datasheets/bmp388.pdf), [`knowledgebase/datasheets/lis3mdl.pdf`](../../knowledgebase/datasheets/lis3mdl.pdf)
- **Physical Silicon Capture**: [`tempfiles/phase6.log`](../../tempfiles/phase6.log) (`32,669` lines, `~240 s` live run on `COM9` via [`scripts/com_proxy.py`](../../scripts/com_proxy.py))
- **Unit Test Suite**: [`src/test/unit/aries_phase6_i2c_sensors_unittest.cc`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc) (`9/9` PASS)

---

## 2. High-Level Executive Overview

Before Phase 6, `ARIESV3` left `USE_I2C` and `USE_ADC` disabled (`stub_drivers.c` returned `0`, risking `ARMING_DISABLED_BATTERY` lockouts), had no runtime `_REG8` I2C bus driver, and had no barometer or compass support required for `AltHold` / `PosHold` / `5-WP` / `RTL` navigation in later phases.

After downloading official component datasheets into `knowledgebase/datasheets/`, Phase 6 implemented and verified:
1. **Non-Blocking `_REG8` I2C State Machine ([`i2c_aries.h`](../../src/platform/ARIES/include/platform/i2c_aries.h), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c))**: Supports `I2C0` (`0x10000800`, virtual `PB6/PB7`), `I2C1` (`0x10000900`, `PB8/PB9`), and `I2C2` (`0x10001000`, `PB10/PB11`), clamps bus clock to `<= 400 kHz`, splits `> 16`-byte transfers across the 16-byte RX FIFO, and enforces bounded `2,500 us` step / `10,000 us` transaction timeouts with NACK abort recovery.
2. **Split-Tick Non-Blocking `ADS1015` ADC Driver ([`adc_aries.h`](../../src/platform/ARIES/include/platform/adc_aries.h), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c))**: Drives on-board `U9` (`ADS1015` @ `0x48` on `I2CDEV_2`) using Table 8-4 config `0xC3C3` (`PGA ±4.096 V` = `2 mV/LSB`, `DR_3300SPS`), scales `0..1650` (`0..3.3 V`) to `0..4095`, exposes `getVrefMv() == 3300U`, and backs off `50 ms` on NACK/error.
3. **Provisional Barometer & Compass Bringup ([`compass_lis3mdl.c`](../../src/main/drivers/compass/compass_lis3mdl.c#L114), [`compass.c`](../../src/main/sensors/compass.c#L144), [`common_post.h`](../../src/main/target/common_post.h#L199), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L181-L202))**: Enabled `USE_BARO_BMP388` (verified 21-byte NVM read chunking) and `USE_MAG_LIS3MDL` (added `| 0x80` auto-increment bit per DS9463 §5.1.1, fixed `pgResetFn_compassConfig` and `compassDetect` signature, and added `USE_MAG_SINGLE_DRIVER` gate so only `LIS3MDL` compiles).

> [!WARNING]
> **Provisional Hardware & Configurator Observations Flagged:**
> - **Provisional Hardware (Not Yet Finalized):** `BMP388` barometer, `LIS3MDL` compass, and PDB battery voltage/current divider scales (`110` / `400`) are provisional until final airframe hardware lock.
> - **Configurator UI Flags ([`tempfiles/phase6.log`](../../tempfiles/phase6.log#L32638-L32660)):** User reported missing "Pilot Name" field in Configurator `2027.6.0` Configuration tab and observed the static Frequency tab warning (`"Note: Make sure your FC is able to operate at these speeds!..."`).
> - **Thin-Probe Artifact:** `aries_probe.c` `uartIdle` checks `UART_LSR & 0x60U` without checking the software TX ring buffer, injecting `[HBHEX ...]` mid-`MSP_BOXNAMES` (`29x` `[BAD CRC MSP1]` / `39x` `[STRAY 0x02]` in thin-probe builds only).

---

## 3. Unit Test Design Rationales (Living Documentation)

All 9 tests in [`src/test/unit/aries_phase6_i2c_sensors_unittest.cc`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc) link real `bus_i2c_aries.c`, `adc_aries.c`, `barometer_bmp388.c`, `compass_lis3mdl.c`, `io_aries.c`, and `system.c` against [`aries_host_mmio.c`](../../src/test/unit/aries_host_mmio.c):

1. **`Test01_BspThejas32_Reg8StructLayoutAndBusBaseAddresses`** ([`#L329`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L329))
   - **Condition Under Test**: Byte-wide `_REG8` register offsets (`0x00..0x0A`) and `I2C0..2` base addresses (`0x10000800`, `0x10000900`, `0x10001000`).
   - **AAA Layout**: *Arrange* inspects `sizeof(thejas32_i2c_t)` and `offsetof` for every register; *Assert* verifies exact `_REG8` spacing and zero collision with Timer 0 (`0x10000A00`).
   - **Expected Outcome**: Struct offsets match VEGA `Wire8.cpp` / `platform.h` 1:1.
   - **Real-World Silicon Consequence**: Misaligned 32-bit strides or indexing `0x10000A00` corrupts System Timer 0 or stalls I2C transfers.

2. **`Test02_I2cPinConfigureAndClockDividers_Clamp400kHzAndProtectGpio`** ([`#L358`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L358))
   - **Condition Under Test**: Virtual Port B tag binding (`PB6..PB11`), GPIO `PA*` isolation, and clock clamping `<= 400 kHz`.
   - **AAA Layout**: *Act* initializes `I2CDEV_0` and `I2CDEV_2` above `400 kHz`; *Assert* verifies `PB*` tags are claimed without touching `PA*` GPIOs and divider clamps to `<= 400 kHz`.
   - **Expected Outcome**: Safe `<= 400 kHz` SCL prescaler with zero `PA` pin conflicts.
   - **Real-World Silicon Consequence**: Overclocking I2C beyond `400 kHz` breaks `BMP388`/`LIS3MDL` Fast-Mode timing; aliasing `PA` pins breaks SPI/UART/motor pads.

3. **`Test03_NonBlockingWriteFsm_StepByStepNoSpinAndContentionGuard`** ([`#L388`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L388))
   - **Condition Under Test**: Non-blocking `i2cWriteBuffer()` state progression and concurrent-request rejection.
   - **AAA Layout**: *Act* issues an async write and ticks `i2cUpdate()` step-by-step while injecting a second request mid-flight; *Assert* checks bounded return (`false` / `I2C_JOB_BUSY` contention rejection) and clean completion.
   - **Expected Outcome**: Zero busy-wait loops inside the 1 kHz scheduler.
   - **Real-World Silicon Consequence**: Blocking `while` loops like `Wire8.cpp` starve PID/PWM tasks and trigger Timer 2 stalls.

4. **`Test04_MultiBurstReadChunking_21BytePayloadOver16ByteRxFifo`** ([`#L432`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L432))
   - **Condition Under Test**: Reading `21` bytes (`BMP388` NVM calibration) through a 16-byte hardware RX FIFO.
   - **AAA Layout**: *Act* queues a 21-byte `i2cReadBuffer()` and pumps `i2cUpdate()` across two FIFO bursts (`16 + 5` bytes); *Assert* checks exact 21-byte payload reconstruction.
   - **Expected Outcome**: Multi-burst chunking preserves all 21 bytes seamlessly.
   - **Real-World Silicon Consequence**: Single-burst assumptions truncate `BMP388` calibration coefficients (`PAR_T1..P11`), corrupting altitude calculations.

5. **`Test05_NackAndFloatingBusTimeout_BoundedRecoveryZeroHang`** ([`#L456`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L456))
   - **Condition Under Test**: Missing slave NACK and floating bus timeout recovery (`2,500 us` step / `10,000 us` total).
   - **AAA Layout**: *Act* sets `NACK` / hangs bus flags on `I2C0` and advances `micros()`; *Assert* verifies error counter increment, clean FSM reset to idle, and subsequent transaction readiness.
   - **Expected Outcome**: Bare-board probes fail fast without wedging `I2C0`.
   - **Real-World Silicon Consequence**: Booting without external `BMP388`/`LIS3MDL` attached would otherwise hang `init()`.

6. **`Test06_Ads1015SplitTickAdc_ScalingNegativeClampAndBatteryFlow`** ([`#L493`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L493))
   - **Condition Under Test**: Split-tick `ADS1015` state machine (`0xC3C3` config write -> conversion wait -> 2-byte read), `0..1650` -> `0..4095` scaling, negative-input clamping, and `50 ms` NACK backoff.
   - **AAA Layout**: *Act* feeds mock `ADS1015` responses (`0x0000`, positive counts, negative sign-extended counts, and NACKs); *Assert* checks `0..4095` clamping, `getVrefMv() == 3300U`, and `50 ms` backoff.
   - **Expected Outcome**: Accurate voltage telemetry without blocking the ADC task.
   - **Real-World Silicon Consequence**: Wrong `PGA` scaling or unguarded negative differential noise triggers false `VBAT` failsafes.

7. **`Test07_Bmp388ProvisionalBaro_ProbeCalibStaggeredReadAndAbsentSafety`** ([`#L557`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L557))
   - **Condition Under Test**: Real upstream `bmp388Detect()` / calibration / staggered pressure+temp reads over `I2C0` + absent-device safety.
   - **AAA Layout**: *Act* runs `bmp388Detect()` with emulated `BMP388` (`CHIP_ID = 0x50`) and with absent bus (`NACK`); *Assert* verifies detection, async measurement state machine, and safe `false` on absent hardware.
   - **Expected Outcome**: Clean baro bringup when connected and safe disable when absent.
   - **Real-World Silicon Consequence**: Unhandled NACK during baro init prevents boot on bare bench boards.

8. **`Test08_Lis3mdlProvisionalCompass_PgConfigFixProbeAndAsyncRead`** ([`#L607`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L607))
   - **Condition Under Test**: Real upstream `lis3mdlDetect()` (`WHO_AM_I = 0x3D`), `LIS3MDL_REG_OUT_X_L | 0x80` (`MSb=1`) multi-byte read, and `compass.c` `pgResetFn_compassConfig` fix.
   - **AAA Layout**: *Act* detects `LIS3MDL` on `I2C0` and performs async `6`-byte XYZ read; *Assert* checks `0x80` sub-address bit on wire and valid scaled Gauss/LSB output.
   - **Expected Outcome**: True multi-byte X/Y/Z auto-increment per DS9463 §5.1.1.
   - **Real-World Silicon Consequence**: Without `| 0x80`, LIS3MDL repeats `OUT_X_L` for all 6 bytes, corrupting Y/Z heading completely.

9. **`Test09_TargetConfigPhase6FlagsAndSiliconBounds`** ([`#L650`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L650))
   - **Condition Under Test**: `target.h` / `common_post.h` compile-time Phase 6 flags (`USE_I2C`, `USE_ADC`, `USE_BARO_BMP388`, `USE_MAG_LIS3MDL`, `USE_MAG_SINGLE_DRIVER`, `ADC_VOLTAGE_SCALE_DEFAULT`, `EEPROM_SIZE`, `1/1/1` profiles).
   - **AAA Layout**: *Assert* checks active preprocessor definitions and provisional marker presence.
   - **Expected Outcome**: Only `LIS3MDL` compass compiles (`USE_MAG_SINGLE_DRIVER`) and SRAM footprint stays bounded.
   - **Real-World Silicon Consequence**: Pulling all 8+ upstream compass drivers wastes `> 10 KB` SRAM.

---

## 4. Code Implementation Rationales

1. **Non-Blocking `_REG8` I2C Master ([`i2c_aries.h`](../../src/platform/ARIES/include/platform/i2c_aries.h), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c))**:
   - Mapped `I2CDEV_0` (`0x10000800`), `I2CDEV_1` (`0x10000900`), and `I2CDEV_2` (`0x10001000`) to `thejas32_i2c_t` (`_REG8`), clamped `clockKhz <= 400`, chunked reads `<= 16` bytes per FIFO burst, and bounded waits via `micros()` (`2,500 us` step / `10,000 us` transaction).
2. **Split-Tick `ADS1015` Driver ([`adc_aries.h`](../../src/platform/ARIES/include/platform/adc_aries.h), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c))**:
   - Configured single-shot `0xC3C3` per channel (`±4.096 V`, `3300 SPS`) matching `ADS1015` Table 8-4 (`2 mV/LSB`), converting `0..1650` (`0..3.3 V`) to 12-bit `0..4095` with `getVrefMv() == 3300U` and `50 ms` error backoff.
3. **Datasheet-Verified `LIS3MDL` & Upstream Gates ([`compass_lis3mdl.c#L114`](../../src/main/drivers/compass/compass_lis3mdl.c#L114), [`compass.c#L144`](../../src/main/sensors/compass.c#L144), [`common_post.h#L199`](../../src/main/target/common_post.h#L199), [`target.h#L181-L202`](../../src/platform/ARIES/target/ARIESV3/target.h#L181-L202))**:
   - Added `| 0x80` to `LIS3MDL_REG_OUT_X_L` for multi-byte I2C auto-increment (`DS9463 §5.1.1`).
   - Added `defined(USE_MAG_LIS3MDL)` to `pgResetFn_compassConfig()` and fixed `compassDetect(magDev_t *magDev, sensor_align_e *alignment)` signature mismatch.
   - Added `USE_MAG_SINGLE_DRIVER` in `common_post.h` so `ARIESV3` compiles only `LIS3MDL`.

---

## 5. Expected vs. Actual Outputs

### A. Host Unit Tests & Build Verification
| Check | Scope | Expected | Actual |
| :--- | :--- | :--- | :--- |
| Phase 6 C++ Suite | `aries_phase6_i2c_sensors_unittest` | 9/9 PASS | **9/9 PASS** (`4 ms`) |
| Full Host C++ Regression | All 34 ARIES + `scheduler` targets | All pass | **37 GTest binary PASS lines, 0 FAILED** |
| Host Python Suites | `aries_com_proxy_unittest.py` + `aries_build_verify_script_unittest.py` | 11/11 PASS | **11/11 OK** (`1.531 s`) |
| ELF Invariants & `build_verify.sh` | `BENCH` (`PROBE=0/1`), `LEAN_MSP`, `MAVLINK_ONLY` | 10/10 PASS | **10/10 PASS** across all 4 builds (`0` RVC, `0` M-ext, `0` HW-FP) |

### B. Phase 6 Binary Footprint Matrix (`tempfiles/phase_6/`)
| Build Variant | Total ELF SRAM (B) | `.bin` Size (B) | Headroom (< 242 KB = `247,808 B`) | Artifact Path |
| :--- | :---: | :---: | :---: | :--- |
| **`BENCH` Clean (`PROBE=0`)** | **186,790** | 161,388 | **61,018 B** | [`tempfiles/phase_6/betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_6/betaflight_ARIESV3_bench.bin) |
| **`BENCH` Thin Probe (`PROBE=1`)** | **187,910** | 162,484 | **59,898 B** | [`tempfiles/phase_6/betaflight_ARIESV3_bench_thin_probe.bin`](../../tempfiles/phase_6/betaflight_ARIESV3_bench_thin_probe.bin) |
| **`LEAN_MSP` Clean (`PROBE=0`)** | **139,678** | 114,664 | **108,130 B** | [`tempfiles/phase_6/betaflight_ARIESV3_lean_msp.bin`](../../tempfiles/phase_6/betaflight_ARIESV3_lean_msp.bin) |
| **`MAVLINK_ONLY` Clean (`PROBE=0`)** | **110,346** | 86,612 | **137,462 B** | [`tempfiles/phase_6/betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_6/betaflight_ARIESV3_mavlink_only.bin) |

### C. Physical Hardware Verification ([`tempfiles/phase6.log`](../../tempfiles/phase6.log))
- **Flashed Image**: `BENCH` Thin Probe (`Dec  5 2026 23:32:18`, `Board: ARIESV3`, `API: 1.49.0`).
- **Session Duration**: `~240 s` (`23:35:00`–`23:39:05`, `17` `[DECODED HBHEX]` samples).
- **Silicon Bus & Health Counters**:
  - **`[T2FRZ]` / Traps / Panics (`mcause` / `BusFault` / `HardFault` / `PANIC`)**: **`0`**
  - **Stack Watermark**: `minSp=0x0022FD40`, `ok=1` on all `17` heartbeats
  - **I2C2 (`U9` `ADS1015` @ `0x48`)**: **`i2c2Err=0`** continuously for all `240 s`; `MSP_ANALOG` (`cmd=110`) reported live floating `AIN0` counts (`0x023A` = `570` / `5.70 V` through `0x023D` = `573` / `5.73 V`).
  - **I2C0 (Bare Board)**: **`i2c0Err=2`** constant (2 boot autodetect NACK/timeouts for absent `BMP388` + `LIS3MDL`; zero ongoing runtime errors).
  - **CPU Load (`MSP_STATUS` / `MSP_STATUS_EX`)**: `9–10%` ([`phase6.log#L753`](../../tempfiles/phase6.log#L753), [`#L1601`](../../tempfiles/phase6.log#L1601)).
- **Flagged Runtime & Configurator Anomalies (Non-Fatal, Documented for Tracking)**:
  1. **`maxLoopUs=49115` Latch (`23:35:34` onward)**: Pre-CLI `maxLoopUs` was `3445–3619 us` ([`#L8`](../../tempfiles/phase6.log#L8), [`#L736`](../../tempfiles/phase6.log#L736)). At `23:35:25.087` ([`#L895`](../../tempfiles/phase6.log#L895)), Configurator sent `\x02get esc_sensor_uart\n\x03` (`BENCH` CLI scan), causing a one-time `49.1 ms` peak latched monotonically by [`ariesProbeTickMain`](../../src/platform/ARIES/aries_probe.c#L113-L116).
  2. **`29x` `[BAD CRC MSP1]` & `39x` `[STRAY 0x02]`**: Thin-probe `uartIdle` (`UART_LSR & 0x60U == 0x60U`, [`aries_probe.c#L144`](../../src/platform/ARIES/aries_probe.c#L144)) does not check the software TX ring buffer, injecting `[HBHEX ...]` mid-`MSP_BOXNAMES` / `MSP_STATUS_EX` every ~5 s (`ARIES_PROBE_DEBUG=1` only; absent in release builds).
  3. **Missing "Pilot Name" Field in Configurator `2027.6.0` Configuration Tab ([`#L32638`](../../tempfiles/phase6.log#L32638))**: FC answered `MSP2_GET_TEXT` (`12294`) for `textType=1` (`PILOT_NAME`) cleanly at [`#L314-L319`](../../tempfiles/phase6.log#L314-L319) (while `textType=5` `BUILDKEY` returned `!` at [`#L304-L307`](../../tempfiles/phase6.log#L304-L307)); `#undef USE_CRAFTNAME_MSGS` & `#undef USE_OSD` in `target.h` / Configurator `2027.6.0` UI gating flagged for tracking.
  4. **Frequency Tab Note in Configurator ([`#L32638`](../../tempfiles/phase6.log#L32638))**: Configurator displayed `"Note: Make sure your FC is able to operate at these speeds! Check CPU and cycletime stability Changing this may require PID re-tuning- TIP: Disable Accelerometer and other sensors to gain more performance"` — static UI warning, flagged as newly observed by user.

---

## 6. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 6 Status | Verified Evidence |
| :---: | :--- | :---: | :--- |
| 1 | Non-`master` Branch | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` |
| 2 | `<= 242 KB` Bootloader-Safe SRAM (`0x0023E7FF`) | **PASS** | `186,790 B` (`BENCH`), `139,678 B` (`LEAN_MSP`), `110,346 B` (`MAVLINK_ONLY`) |
| 3 | `_start` Anchored at `0x00202000` | **PASS** | `build_verify.sh` 10/10 PASS + physical boot in `phase6.log` |
| 4 | Strictly `0` Compressed RVC (`c.`) Opcodes | **PASS** | `aries_elf_invariants_unittest.py` + `build_verify.sh` (`0` `c.`) |
| 5 | Strictly `0` Hardware `M`-Extension Opcodes | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` M-ext) |
| 6 | Pure Soft-Float Architecture (0 HW-FP) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` HW-FP) |
| 7 | `H19` MMIO Atomics (`0` runtime `csrc mstatus`) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS |
| 8 | `CONFIG_IN_RAM` (`EEPROM_SIZE 4096`, `.noinit`) | **PASS** | `.noinit` / PG sizing verified across all 4 builds |
| 9 | 8 KB `.stack` + `32 B` Guard Band Intact | **PASS** | `_stack_size = 0x2000`; physical `minSp = 0x0022FD40`, `ok=1` |
| 10 | Non-Blocking I2C/ADC & 1.0 kHz Loop | **PASS** | `i2c2Err=0` (`ADS1015` live), `i2c0Err=2` NACK-safe, `9–10%` CPU load, `0` freezes |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **Datasheet-First Implementation (`ads1015.pdf`, `bmp388.pdf`, `lis3mdl.pdf`)** | **10/10** | Caught `LIS3MDL` `| 0x80` multi-byte bit (`DS9463 §5.1.1`), `ADS1015` `0xC3C3` (`±4.096 V`), and `BMP388` 21-byte NVM chunking before writing C code. |
| **Non-Blocking `_REG8` I2C FSM & `<= 16 B` FIFO Chunking** | **9.5/10** | Eliminated `Wire8.cpp` blocking loops and safely handled absent `I2C0` hardware (`i2c0Err=2` NACK-safe) alongside live `I2C2` (`i2c2Err=0`). |
| **`USE_MAG_SINGLE_DRIVER` Gate in `common_post.h`** | **9.5/10** | Kept compass support compact by compiling only `LIS3MDL` instead of 8+ upstream magnetometers. |
| **Provisional `BMP388`/`LIS3MDL`/PDB Scaling Guardrails** | **9/10** | Explicitly bounded unconfirmed external sensors/scaling so Phase 6 could verify `I2C` & `ADS1015` without locking unverified BOM assumptions. |
| **`aries_probe.c` `uartIdle` vs Software TX Ring** | **6/10** | Checking only `UART_LSR & 0x60U` caused `29x` `[BAD CRC MSP1]` collisions during `MSP_BOXNAMES` in thin-probe `BENCH` runs; harmless in release, should check TX ring empty in future probe cleanups. |

### Deep-Dive Critique
- **What Went Wrong Previously**: Upstream `compass.c` lacked `USE_MAG_LIS3MDL` in `pgResetFn_compassConfig()`, `compass_lis3mdl.c` omitted the `0x80` auto-increment bit for multi-byte I2C reads, and `aries_probe.c` `uartIdle` injected `[HBHEX]` while the software TX ring still had `MSP_BOXNAMES` bytes queued.
- **What Could Have Been Done Better**: `aries_probe.c` should check `serialTxBytesFree()` (or TX ring empty) before printing `[HBHEX ...]` so thin-probe captures stay 100% CRC-clean, and `USE_I2C_BARO`/`MAG`/PDB divider scales still await physical external sensor + PDB attachment.
- **What Were the Good / Brilliant Parts**: Physical silicon (`phase6.log`) proved live non-blocking `I2C2` communication with on-board `U9` `ADS1015` (`i2c2Err=0` for `240 s` with live `MSP_ANALOG` readings) and safe NACK handling on bare `I2C0` (`i2c0Err=2`), with `0` traps, `0` freezes, and `9–10%` CPU load.
