# Optimization Phase 03: Compiler/Linker Flags, Forgotten `common_pre.h` `#undef`s, Pure 32-Bit `millis()`, Single Rate Curve & Per-Port UART TX Sizing

## 1. Header & Traceability

- **Phase ID**: Opt-03 (Phase 3 of 10-Phase Optimization & NIDAR Bringup Plan)
- **Date / Timestamp**: 2026-12-05
- **Git Commit**: `e0548a0f2` (plus Phase 3 working-tree changes)
- **Active Branch**: `optimization/nidar-v2-2-footprint-and-nav` (strictly non-`master`)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz (`0x00202000`–`0x0023E7FF`, 242 KB bootloader-safe SRAM)
- **Roadmap & Playbook References**:
  - [`knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) (Phase 3)
  - [`knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](../../knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md)
  - [`knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](../../knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md)
- **Physical Silicon Capture**: [`tempfiles/phase3.log`](../../tempfiles/phase3.log) (`58,756` lines, `6m 19s` live run on `COM9` via [`scripts/com_proxy.py`](../../scripts/com_proxy.py))
- **Unit Test Suite**: [`src/test/unit/aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc) (`6/6` PASS), [`src/test/unit/aries_uart_tx_drain_unittest.cc`](../../src/test/unit/aries_uart_tx_drain_unittest.cc)

---

## 2. High-Level Executive Overview

Before Phase 3, `TARGET=ARIESV3` occupied **229,584 B** (`190,570`+ headroom constrained to ~18 KB), leaving almost no SRAM for NIDAR 2026-27 GNSS (`UBX`), barometer/magnetometer/ADS1015 I2C drivers, MAVLink telemetry, autonomous navigation (`AltHold`/`PosHold`/`5-WP`/`RTL`), or `SPI3` logging.

Phase 3 executes the non-destructive compiler, preprocessor, timebase, and dead-code pruning stage without removing bench diagnostics (`USE_CLI`), flight safety (`USE_STACK_CHECK`, `1.0 kHz` loop clamping), or CRSF link telemetry (`USE_RX_RSSI_DBM`, `USE_RX_RSNR`):
1. Enabled `-Os -msave-restore -fno-jump-tables` and `-flto-partition=one` in [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), while guarding timing-critical ISR files (`system.c`, `pwm_motor_aries.c`) with `-mno-save-restore`.
2. Explicitly `#undef`'d 16 racing/telemetry/UI macros inherited from [`common_pre.h`](../../src/main/target/common_pre.h) in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) and added missing `#ifdef` guards in [`pid_init.c`](../../src/main/flight/pid_init.c#L284-L302) and [`rc_adjustments.c`](../../src/main/fc/rc_adjustments.c#L629-L636).
3. Stripped 4 unused RC rate curves in [`rc.c`](../../src/main/fc/rc.c#L174-L259) via `USE_SINGLE_RC_RATE_ACTUAL`, keeping Betaflight's default `applyActualRates` with safe fallback.
4. Rewrote [`millis()`](../../src/platform/ARIES/system.c#L159-L180) with pure 32-bit carry reduction (`67296 = (1 << 16) + 1760`), eliminating `100000ULL` 64-bit division (`__udivdi3`, `1,476 B`).
5. Added per-port `UART<n>_TX_BUFFER_SIZE` overrides in [`serial_uart_impl.h`](../../src/main/drivers/serial_uart_impl.h#L212-L300), keeping `UART0 = 1024 B` for MSP bursts while shrinking `UART1` and `UART2` to `128 B` (`-1,792 B` `.bss`).
6. Gated unused `__atomic_*_4` shims (`1,320 B`) in [`stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c#L37-L131) and excluded 4 dead source files in [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk).

**Net Result:** Clean release footprint dropped from **229,584 B** to **189,466 B** (**`-40,118 B`**, leaving **`58,342 B`** SRAM headroom), and physical hardware passed a **`6m 19s`** dual-session Configurator soak (`54` heartbeats, `336` `MSP_SET_MOTOR` slider commands, `MSP_EEPROM_WRITE` + `MSP_REBOOT` persistence, `0` traps, `0` freezes, `0` CRC/bus errors).

---

## 3. Unit Test Design Rationales (Living Documentation)

All 6 Phase 3 tests in [`src/test/unit/aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc) were authored before implementation changes (TDD Step 1):

1. **`Test_01_AriesMk_SaveRestoreNoJumpTablesLtoPartitionAndIsrGuards`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L167-L213))
   - **Condition Under Test**: Global size/prologue flags (`-Os`, `-msave-restore`, `-fno-jump-tables`), `-flto-partition=one`, and `-mno-save-restore` overrides on `system.c` and `pwm_motor_aries.c`.
   - **AAA Layout**: *Arrange* reads `src/platform/ARIES/mk/ARIES.mk`; *Act* extracts `OPTIMISE_*`, `LTO_FLAGS`, `SRC_CFLAGS_system.c`, and `SRC_CFLAGS_pwm_motor_aries.c`; *Assert* verifies exact flag tokens.
   - **Expected Outcome**: All 3 optimization profiles and `LTO_FLAGS` carry `-msave-restore -fno-jump-tables`, `LTO_FLAGS` includes `-flto-partition=one`, and both ISR translation units force `-mno-save-restore`.
   - **Real-World Silicon Consequence**: Without `-msave-restore -fno-jump-tables`, ~6–11 KB of prologue/switch bloat remains; without `-mno-save-restore` on ISR files, interrupt entry/exit pays libgcc `riscv_save/restore` call latency.

2. **`Test_02_TargetH_ForgottenCommonPreRacingAndTelemetryMacrosUndefd`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L218-L258))
   - **Condition Under Test**: Preprocessor state after `target.h` + `common_post.h` inclusion and `#ifdef USE_FEEDFORWARD` guard in `pid_init.c`.
   - **AAA Layout**: *Arrange* compiles the test under `ARIESV3` `target.h`; *Act/Assert* fails compilation/assertion if any of the 16 pruned macros remain defined or if `USE_CLI`, `USE_RX_RSSI_DBM`, `USE_RX_RSNR`, `DEFAULT_PID_PROCESS_DENOM == 8`, or `USE_SINGLE_RC_RATE_ACTUAL` are broken, and checks `#ifdef USE_FEEDFORWARD` before `angleFeedforwardPt3` in `pid_init.c`.
   - **Expected Outcome**: 16 racing/UI macros undefined, bench CLI + CRSF RSSI/SNR preserved, `pid_init.c` guarded.
   - **Real-World Silicon Consequence**: Forgotten `common_pre.h` defaults waste ~5.3–8.8 KB SRAM; an unguarded `angleFeedforwardPt3` breaks `-Werror` compilation when `USE_FEEDFORWARD` is removed.

3. **`Test_03_SingleRateCurveActual_MatchesBetaflightDefaultAndRejectsMultiCurveBloat`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L263-L327))
   - **Condition Under Test**: Stick-to-rate math across `[1000, 1250, 1500, 1750, 2000]` PWM, expo `0` and `50`, negative/positive symmetry, and legacy `rates_type` fallback.
   - **AAA Layout**: *Arrange* configures `rcConfig`/`controlRateConfig_t` (`rcRates=7`, `rates=67`) and verifies `USE_SINGLE_RC_RATE_ACTUAL` in `rc.c`; *Act* runs `initRcProcessing()`, `updateRcCommands()`, and `processRcCommand()`; *Assert* matches analytical `ACTUAL` rates within `0.05` deg/s and confirms legacy types (`BETAFLIGHT`, `RACEFLIGHT`, `KISS`, `QUICK`) fall back to `applyActualRates`.
   - **Expected Outcome**: Bit-accurate `ACTUAL` rate curve and zero null-pointer dispatch risk on restored profiles.
   - **Real-World Silicon Consequence**: Stripping 4 unused curves saves ~1.8 KB; without fallback to `applyActualRates`, loading an older `rates_type` could dereference a NULL function pointer in `processRcCommand()`.

4. **`Test_04_MillisPure32BitReduction_BitExactAcrossAll64BitCarryAndRolloverBoundaries`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L332-L374))
   - **Condition Under Test**: Pure 32-bit `millis()` across carry = `0, 1, 2`, `lo_sum` overflow (`0xFFFFFF00ULL`), `r_hi = 99999`, and `0xFFFFFFFF ms` 32-bit rollover.
   - **AAA Layout**: *Arrange* seeds `thejas32_host_mcycle_set(cyc)` across 13 boundary vectors and reads `system.c`; *Act* calls `millis()`; *Assert* matches `(uint32_t)(cyc / 100000ULL)` bit-for-bit and confirms `100000ULL`/`67296ULL` are absent from `millis()`.
   - **Expected Outcome**: Zero discrepancy across all 64-bit carry/wrap vectors and zero 64-bit division in `system.c`.
   - **Real-World Silicon Consequence**: Any `100000ULL` division pulls `__udivdi3` (`1,476 B`) into SRAM; any carry bug corrupts scheduler uptime and timeouts.

5. **`Test_05_PerPortUartTxBufferSizing_Uart0Keeps1024BWhileUart1And2ShrinkTo128B`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L379-L438))
   - **Condition Under Test**: Per-port ring buffer allocation (`UART0 = 1024 B`, `UART1 = 128 B`, `UART2 = 128 B`), `521 B` MSP frame integrity on `UART0`, and `3 x 96 B` ring wrap-around drain on `UART1`/`UART2`.
   - **AAA Layout**: *Arrange* opens `UART0`, `USART1`, `USART2` with `PB2..PB5` / `PA30..31`; *Act* writes `521 B` to `UART0` and drains 3 rounds of `96 B` bursts on `UART1`/`UART2`; *Assert* exact `txBufferSize` values, exact `1024 - 1 - 521` free bytes, and last drained byte `msg[95]`.
   - **Expected Outcome**: `-1,792 B` `.bss` saved without truncating `UART0` MSP packets or corrupting `UART1`/`UART2` wraps.
   - **Real-World Silicon Consequence**: Shrinking `UART0` truncates `>500 B` MSP replies; keeping `UART1`/`UART2` at `1024 B` wastes `1,792 B` `.bss` SRAM. (Also relaxed `aries_uart_tx_drain_unittest.cc:862-863` from `>= 512U` to `>= 128U`.)

6. **`Test_06_DeadAtomicShimsGuardedAndUnusedObjectsExcludedInTargetMk`** ([`aries_phase3_opt_unittest.cc`](../../src/test/unit/aries_phase3_opt_unittest.cc#L443-L475))
   - **Condition Under Test**: Guarding `__atomic_*_4` shims in `stub_drivers.c` and excluding 4 unused C files in `target.mk` while preserving `accgyro_mpu.c`.
   - **AAA Layout**: *Arrange* reads `stub_drivers.c` and `target.mk`; *Assert* verifies `#if defined(UNIT_TEST) || defined(ARIES_ENABLE_LIBATOMIC_SHIMS)` precedes `ARIES_ATOMIC_FN(__atomic_fetch_add_4)`, checks all 4 `MCU_EXCLUDES` entries, and asserts `accgyro_mpu.c` is NOT excluded.
   - **Expected Outcome**: Dead `__atomic_*_4` shims (`1,320 B`) omitted from target ELF; `mpuDetect()` remains linkable.
   - **Real-World Silicon Consequence**: Unconditional `__atomic_*_4` builtins resist LTO dead-stripping (`1,320 B` waste); excluding `accgyro_mpu.c` breaks `gyro_init.c` link.

---

## 4. Code Implementation Rationales

1. **Compiler & Linker Tuning ([`src/platform/ARIES/mk/ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk))**:
   - Applied `-Os -msave-restore -fno-jump-tables` uniformly across `OPTIMISE_DEFAULT`, `OPTIMISE_SPEED`, and `OPTIMISE_SIZE`, plus `-flto-partition=one` in `LTO_FLAGS` for whole-program cross-module inlining and constant folding.
   - Explicitly kept `SRC_CFLAGS_system.c := -mno-save-restore` and `SRC_CFLAGS_pwm_motor_aries.c := -mno-save-restore` so `mcycle` timing, trap/ISR dispatch, and Timer 1 ascending-deadline motor edges never invoke libgcc prologue/epilogue helpers.
   - Verified `libgcc.a` `save-restore.o` contains strictly `0` RVC (`c.`) instructions and `0` M-extension instructions.

2. **Target Preprocessor Pruning ([`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`pid_init.c`](../../src/main/flight/pid_init.c#L284-L302), [`rc_adjustments.c`](../../src/main/fc/rc_adjustments.c#L629-L636))**:
   - `#undef`'d 16 default `common_pre.h` macros unused on a non-freestyle autonomous 1.0 kHz platform: `USE_CLI_BATCH`, `USE_RESOURCE_MGMT`, `USE_GYRO_LPF2`, `USE_DYN_LPF`, `USE_D_MAX`, `USE_THROTTLE_BOOST`, `USE_ITERM_RELAX`, `USE_RC_SMOOTHING_FILTER`, `USE_THRUST_LINEARIZATION`, `USE_BOARD_INFO`, `USE_GYRO_DLPF_EXPERIMENTAL`, `USE_TELEMETRY_SENSORS_DISABLED_DETAILS`, `USE_FEEDFORWARD`, `USE_SIMPLIFIED_TUNING`, `USE_CRAFTNAME_MSGS`, `USE_CHIRP`.
   - Kept `USE_RX_RSSI_DBM` and `USE_RX_RSNR` enabled so CRSF link-statistics frames (`0x14`) continue working cleanly.
   - Guarded `angleCutoffHz`/`k2`/`angleFeedforwardPt3` under `#ifdef USE_FEEDFORWARD` in `pid_init.c` and `applySimplifiedTuningPids()` under `#ifdef USE_SIMPLIFIED_TUNING` in `rc_adjustments.c`.

3. **Single RC Rate Curve ([`src/main/fc/rc.c`](../../src/main/fc/rc.c#L174-L259,L840-L857))**:
   - Added `#ifndef USE_SINGLE_RC_RATE_ACTUAL` around `applyBetaflightRates`, `applyRaceFlightRates`, `applyKissRates`, and `applyQuickRates`, keeping Betaflight's default `applyActualRates` as the sole active rate function (with fallback in `initRcProcessing()`).

4. **Pure 32-Bit `millis()` ([`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c#L159-L180))**:
   - Replaced 64-bit `mcycle / 100000ULL` with exact 32-bit reduction using `2^32 = 42949 * 100000 + 67296` and `67296 = (1 << 16) + 1760` (`hi_lo` carry folding), removing `__udivdi3` (`1,476 B`) completely from the ELF.

5. **Per-Port UART TX Buffers ([`src/main/drivers/serial_uart_impl.h`](../../src/main/drivers/serial_uart_impl.h#L212-L300))**:
   - Introduced `UART0_TX_BUFFER_SIZE`..`UART2_TX_BUFFER_SIZE` defaulting to `UART_TX_BUFFER_SIZE` (`1024 B`), and set `UART1_TX_BUFFER_SIZE 128` + `UART2_TX_BUFFER_SIZE 128` in `target.h`. Preserves full `1024 B` TX ring on `UART0` (USB/MSP) while saving `1,792 B` `.bss`.

6. **Dead Shim & Object Pruning ([`stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c#L37-L131), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk))**:
   - Gated unused `__atomic_*_4` shims (`1,320 B`) behind `#if defined(UNIT_TEST) || defined(ARIES_ENABLE_LIBATOMIC_SHIMS)`.
   - Excluded `common/chirp.c`, `config/simplified_tuning.c`, `drivers/accgyro/accgyro_spi_bmi270.c`, and `drivers/vtx_table.c` in `target.mk` (intentionally keeping `accgyro_mpu.c` for `mpuDetect()` and `dshot.c` for `validateAndfixMotorOutputReordering()`).

---

## 5. Expected vs. Actual Outputs

### A. Host Unit Tests & ELF/Build Verification
| Check | Scope | Expected | Actual |
| :--- | :--- | :--- | :--- |
| Host C++ Suites (`make -C src/test -j4 ...`) | 36 suites (35 ARIES incl. `aries_phase3_opt_unittest` + `scheduler_unittest`) | All pass | **36/36 suites PASS** (`6/6` in `aries_phase3_opt_unittest`) |
| Host Python Suites | `aries_com_proxy_unittest.py` + `aries_build_verify_script_unittest.py` | All pass | **11/11 PASS** (`7/7` + `4/4`) |
| ELF Invariants (`aries_elf_invariants_unittest.py`) | RVC, M-ext, `csrc mstatus`, `getreent`, stack, etc. | 10/10 PASS | **10/10 PASS** (`0` RVC, `0` M-ext, `0` `__atomic_*_4`) |
| Build Verify (`./src/test/unit/aries/build_verify.sh`) | Both `PROBE=0` and `PROBE=1` builds | 10/10 PASS | **10/10 PASS** on both `PROBE=0` and `PROBE=1` |

### B. Binary Footprint Delta (Before vs. After Phase 3)
| Build Variant | `.text` (B) | `.data` (B) | `.bss` (B) | Total ELF SRAM (B) | `.bin` Size (B) | `_end` Address | Headroom (< 242 KB) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Pre-Phase 3 Baseline** | — | — | — | **229,584** | **195,108** | — | **18,224** |
| **Phase 3 Thin Probe (`PROBE=1`)** | 158,282 | 548 | 31,740 | **190,570** | **158,832** | `0x00230870` | **57,238** |
| **Phase 3 Clean Release (`PROBE=0`)** | 157,210 | 548 | 31,708 | **189,466** (`-40,118 B`) | **157,760** | `0x00230420` | **58,342** |

### C. Physical Hardware Verification ([`tempfiles/phase3.log`](../../tempfiles/phase3.log))
- **Flashed Image**: [`tempfiles/phase_3/betaflight_ARIESV3_thin_probe.bin`](../../tempfiles/phase_3/betaflight_ARIESV3_thin_probe.bin) (`Dec  5 202621:04:33`, `Board: ARV3 / ARIESV3`, `MCU: THEJAS32`).
- **Session Duration & Scope**: `379,404 ms` (`~6m 19s`), 2 Configurator WebSocket sessions (`127.0.0.1:2543` and `127.0.0.1:7570`), `11,808` TX MSP frames (`11,766` MSP1 + `42` MSP2), `11,537` OK RX MSP replies (`11,501` MSP1 + `36` MSP2), `13` expected `[MSP REJECT]`, `13` expected Configurator binary CLI queries (`[STRAY 0x02]`).
- **Telemetry & Fault Counters (`54` `[DECODED HBHEX]` samples post-flash)**:
  - **`[T2FRZ]` Stalls**: `0`
  - **Traps / Panics (`FATAL` / `mcause` / `TRAP`)**: `0`
  - **MSP CRC Errors**: `0`
  - **Bus Error Counters**: `u1Err=0 u2Err=0 i2c0Err=0 i2c2Err=0 spi3=0` on all `54` heartbeats
  - **Stack Watermark**: `minSp=0x002307B0`, `ok=1` on all `54` heartbeats (`192 B` below thin-probe `_estack = 0x00230870` at main-loop probe checkpoints, with 8 KB stack canary intact)
- **Functional Silicon Proofs**:
  1. **EEPROM-in-RAM & Soft Reboot Persistence**: User updated pilot/craft names via `MSP2_SET_TEXT` (`cmd=12295`: `"LatencyZero"` and `"Ivan"`), sent `MSP_EEPROM_WRITE` (`cmd=250`) and `MSP_REBOOT` (`cmd=68`). After [`systemReset()`](../../src/platform/ARIES/system.c#L479-L498) vector jump to `_start`, `MSP2_GET_TEXT` (`cmd=12294`) returned `"LatencyZero"` and `"Ivan"` intact, and `mcycle` continued across soft reboot (`244954 -> 253581 ms` over `8.61 s` wall-clock) while `.bss` cleanly reset (`maxLoopUs: 65535 -> 1548`).
  2. **Motors Tab Sweeps**: `336` `MSP_SET_MOTOR` (`cmd=214`, `1000`–`2000`) frames and `1,370` non-`1000` `MSP_MOTOR` (`cmd=104`) telemetry samples completed with zero stalls and zero `maxLoopUs` spikes (`<= 3,649 us` during normal MSP + motor sweeps).
  3. **`maxLoopUs` Spike Root Cause Proven**: All 3 `maxLoopUs` jumps (`3563 -> 55383`, `55383 -> 65535`, `3649 -> 50597`) occurred *immediately* after Betaflight Configurator sent binary-mode CLI queries (`\x02get esc_sensor_uart\n\x03`, `\x02sensor_hardware\n\x03`, `\x02get rangefinder_uart\n\x03`, `\x02get opticalflow_uart\n\x03`) inside the MSP stream (`cliProcess()` synchronous table scan + UART reply), never from flight loop or motor PWM.

---

## 6. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 3 Status | Verified Evidence |
| :---: | :--- | :---: | :--- |
| 1 | Non-`master` Branch | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` |
| 2 | `<= 242 KB` Bootloader-Safe SRAM (`0x0023E7FF`) | **PASS** | `189,466 B` clean (`_end = 0x00230420`), `58,342 B` headroom |
| 3 | `_start` Anchored at `0x00202000` | **PASS** | `build_verify.sh` 10/10 PASS + physical boot in `phase3.log` |
| 4 | Strictly `0` Compressed RVC (`c.`) Opcodes | **PASS** | `aries_elf_invariants_unittest.py` + `build_verify.sh` (`0` `c.`) |
| 5 | Strictly `0` Hardware `M`-Extension Opcodes | **PASS** | `ZERO_M_EXT_IN_ELF` PASS (`0` mul/div/rem opcodes) |
| 6 | Pure 32-Bit `millis()` (0 `__udivdi3`) | **PASS** | `Test_04` `13/13` boundary vectors + symbol absent in ELF |
| 7 | `H19` MMIO Atomics (`0` runtime `csrc mstatus`) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS |
| 8 | `CONFIG_IN_RAM` (`EEPROM_SIZE 8192`, `.noinit`) | **PASS** | `"LatencyZero"` & `"Ivan"` persisted across `MSP_REBOOT` on silicon |
| 9 | 8 KB `.stack` + `32 B` Guard Band Intact | **PASS** | `_stack_size = 0x2000`; physical `minSp = 0x002307B0`, `ok=1` |
| 10 | Non-Blocking Timer 1 PWM & 1.0 kHz Loop | **PASS** | `DEFAULT_PID_PROCESS_DENOM = 8`; `336` `MSP_SET_MOTOR` sweeps, `0` stalls |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **`-Os -msave-restore -fno-jump-tables` + ISR `-mno-save-restore`** | **10/10** | Massive footprint win while explicitly protecting ISR/timebase latency (`system.c`, `pwm_motor_aries.c`) and verifying `0` RVC in `save-restore.o`. |
| **`target.h` 16 `#undef`s + `pid_init.c`/`rc_adjustments.c` Guards** | **10/10** | Eliminated hidden `common_pre.h` bloat without touching `USE_CLI` or CRSF `0x14` RSSI/SNR telemetry. |
| **Pure 32-Bit `millis()` Reduction** | **10/10** | Bit-exact across carry = `0, 1, 2` and 32-bit wrap while saving `1,476 B` (`__udivdi3`) permanently. |
| **`USE_SINGLE_RC_RATE_ACTUAL` w/ Legacy Fallback** | **9.5/10** | Saved ~1.8 KB cleanly and prevents NULL function-pointer faults if a restored profile uses another `rates_type`. |
| **Per-Port `UART<n>_TX_BUFFER_SIZE` (`1024/128/128`)** | **9.5/10** | Saved `1,792 B` `.bss` while keeping `UART0` safe for `>500 B` MSP replies. |
| **Gating `__atomic_*_4` & Selective `target.mk` Excludes** | **9.5/10** | Saved `1,320 B` + dead objects without breaking `mpuDetect()` (`accgyro_mpu.c`) or motor reordering (`dshot.c`). |

### Deep-Dive Critique
- **What Went Wrong Previously**: `common_pre.h` silently re-enabled 16 racing/UI macros, `millis()` dragged in `__udivdi3` via `100000ULL`, `serial_uart_impl.h` forced `1024 B` TX rings onto unused/lightweight ports (`UART1`/`UART2`), and `__atomic_*_4` shims stayed linked unconditionally.
- **What Could Have Been Done Better**: Configurator binary CLI probes (`\x02...\n\x03`) inside an active MSP session trigger `50–55 ms` `maxLoopUs` spikes (`cliProcess()` synchronous table scan) and `[STRAY 0x02]` warnings in `com_proxy.py`; acceptable for bench configuration, though `cliProcess()` should remain off-limits while armed in flight.
- **What Were the Good / Brilliant Parts**: Achieving **`-40,118 B`** SRAM reduction (`229,584 B -> 189,466 B`, `58,342 B` headroom) in a single non-destructive phase while preserving full CLI, CRSF RSSI/SNR, and Configurator compatibility — and proving `.noinit` persistence across soft reboot + `336` motor slider sweeps on physical silicon in `phase3.log`.
