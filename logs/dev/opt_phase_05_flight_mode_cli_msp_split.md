# Optimization Phase 05: Bench/Flight Build Split (`BENCH` | `LEAN_MSP` | `MAVLINK_ONLY`), CLI Removal, Lean MSP Pruning & 8 KB Stack Preservation

## 1. Header & Traceability

- **Phase ID**: Opt-05 (Phase 5 of 10-Phase Optimization & NIDAR Bringup Plan)
- **Date / Timestamp**: 2026-12-05
- **Git Commit**: `fac04513e` (plus Phase 5 working-tree changes)
- **Active Branch**: `optimization/nidar-v2-2-footprint-and-nav` (strictly non-`master`)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz (`0x00202000`–`0x0023E7FF`, 242 KB bootloader-safe SRAM)
- **Roadmap & Playbook References**:
  - [`knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) (Phase 5)
  - [`knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](../../knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md)
  - [`knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](../../knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md)
- **Physical Silicon Capture**: [`tempfiles/phase5.log`](../../tempfiles/phase5.log) (`51,397` lines, `329.1 s` / `~5m 29s` live run on `COM9` via [`scripts/com_proxy.py`](../../scripts/com_proxy.py))
- **Unit Test Suite**: [`src/test/unit/aries_phase5_opt_unittest.cc`](../../src/test/unit/aries_phase5_opt_unittest.cc) (`6/6` PASS)

---

## 2. High-Level Executive Overview

Phase 4 reduced clean `TARGET=ARIESV3` SRAM to `168,302 B` (`79,506 B` headroom), yet full `USE_CLI` (`cli.c`, `settings.c` `valueTable`, `strtoll`/`strtoull`, `__udivdi3`, `__umoddi3`, `MSP2_CLI_SETTING*`) and full `USE_MSP` still consumed ~74.6 KB of SRAM.

Phase 5 introduces an explicit, validated **`ARIES_FLIGHT_MODE`** build split in [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), and [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk) without degrading stack safety or breaking Configurator/bench workflows:
1. **`BENCH` (Default `ARIES_FLIGHT_MODE ?= BENCH`)**: Preserves full `USE_CLI` and full `USE_MSP` (`168,302 B` clean SRAM, `79,506 B` free) for bench bringup and legacy host test compatibility.
2. **`LEAN_MSP` (`ARIES_FLIGHT_MODE=LEAN_MSP`)**: `#undef USE_CLI`, excludes `cli/cli.c`, and defines `USE_MSP_LEAN` to prune unused multi-airframe/legacy handlers in [`msp.c`](../../src/main/msp/msp.c) while keeping full Betaflight Configurator handshake, `1/1/1` status, IMU/Attitude, BoxNames, Quad-X M1–M4 slider test, Save/Reboot, and `MSP_DEBUG` active.
3. **`MAVLINK_ONLY` (`ARIES_FLIGHT_MODE=MAVLINK_ONLY`)**: Defines default `#define USE_MSP` in [`common_pre.h`](../../src/main/target/common_pre.h#L99-L101) (plus [`src/test/unit/platform.h`](../../src/test/unit/platform.h#L55-L57) for upstream test compatibility), `#undef`s `USE_CLI` and `USE_MSP` in `target.h`, excludes `cli/cli.c`, `cli/settings.c`, `msp/msp.c`, `msp/msp_box.c`, and `msp/msp_serial.c` in `target.mk`, and supplies zero-cost `#ifndef USE_MSP` inline/macro stubs in [`msp.h`](../../src/main/msp/msp.h#L64-L82), [`msp_serial.h`](../../src/main/msp/msp_serial.h#L161-L185), and [`msp_box.h`](../../src/main/msp/msp_box.h#L37-L56).
4. **8 KB `.stack` Preserved & `__errno` Audit Hardened**: Kept `_stack_size = 0x2000` (`8 KB` + `32 B` `.noinit` guard) in [`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld) and updated `test_07` in [`aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py#L420-L441) so GC'd `__getreent` is allowed *only* when `strtoll`/`strtoull` are absent while still banning `getreent.o` and enforcing non-NULL `__errno()`.

**Net Result:** `LEAN_MSP` dropped clean SRAM to **`121,738 B`** (**`-46,564 B`** vs Phase 4; **`126,070 B`** headroom), `MAVLINK_ONLY` dropped clean SRAM to **`93,658 B`** (**`-74,644 B`** vs Phase 4; **`154,150 B`** headroom), and physical silicon verified `LEAN_MSP` thin-probe (`122,878 B`) across **`329.1 s`** with zero traps/stalls/CRC errors and **`maxLoopUs <= 3,694 us`** (eliminating the `54 ms` `\x02` binary CLI spike).

---

## 3. Unit Test Design Rationales (Living Documentation)

All 6 Phase 5 tests in [`src/test/unit/aries_phase5_opt_unittest.cc`](../../src/test/unit/aries_phase5_opt_unittest.cc) were written first (TDD Step 1, 5/6 RED before production edits) linking real `msp.c`, `msp_serial.c`, `msp_box.c`, `rc_modes.c`, `serial_uart_aries.c`, `io_aries.c`, `system.c`, and `stub_drivers.c` under `ARIES_FLIGHT_MODE_LEAN_MSP=1`:

1. **`Test_01_AriesMkAndTargetMk_FlightModeSwitchValidationAndExcludes`** ([`aries_phase5_opt_unittest.cc#L424-L454`](../../src/test/unit/aries_phase5_opt_unittest.cc#L424-L454))
   - **Condition Under Test**: `ARIES_FLIGHT_MODE` default, validation (`BENCH`, `LEAN_MSP`, `MAVLINK_ONLY`), `DEVICE_FLAGS` export, and per-mode `MCU_EXCLUDES`.
   - **AAA Layout**: *Arrange* reads `ARIES.mk` and `target.mk`; *Assert* checks `ARIES_FLIGHT_MODE ?= BENCH`, `$(error ...)` validation, `-DARIES_FLIGHT_MODE_$(ARIES_FLIGHT_MODE)=1`, `cli/cli.c` exclusion for `LEAN_MSP`/`MAVLINK_ONLY`, and `cli/settings.c` + `msp/{msp,msp_serial,msp_box}.c` exclusion for `MAVLINK_ONLY`.
   - **Expected Outcome**: Invalid mode names fail fast at parse time and each profile excludes its exact source set.
   - **Real-World Silicon Consequence**: A typo in `ARIES_FLIGHT_MODE` silently falls back to linking 50 KB of CLI/MSP bloat into a flight image.

2. **`Test_02_PreprocessorProfiles_CommonPreUseMspAndTargetHModeIsolation`** ([`aries_phase5_opt_unittest.cc#L459-L497`](../../src/test/unit/aries_phase5_opt_unittest.cc#L459-L497))
   - **Condition Under Test**: Default `USE_MSP` in `common_pre.h`, `target.h` profile guards, and active `ARIES_FLIGHT_MODE_LEAN_MSP=1` macro state.
   - **AAA Layout**: *Arrange* reads `common_pre.h` and `target.h`; *Assert* checks `#define USE_MSP`, `ARIES_FLIGHT_MODE_LEAN_MSP`/`MAVLINK_ONLY` guards, `!defined(USE_CLI)`, `defined(USE_MSP)`, `defined(USE_MSP_LEAN)`, `EEPROM_SIZE == 4096`, `1/1/1` profiles, and preserved `USE_GYRO`/`USE_ACC`/`USE_MOTOR`/`USE_QUAD_MIXER_ONLY`.
   - **Expected Outcome**: `LEAN_MSP` disables CLI without disabling MSP or 1 kHz flight control.
   - **Real-World Silicon Consequence**: Leaving `USE_CLI` defined pulls `valueTable` (`3.3 KB`) and `__udivdi3`/`__umoddi3` back into `.rodata`/`.text`.

3. **`Test_03_LeanMspRuntime_RealMspConfiguratorHandshakeStatus111ImuAndMotors`** ([`aries_phase5_opt_unittest.cc#L503-L579`](../../src/test/unit/aries_phase5_opt_unittest.cc#L503-L579))
   - **Condition Under Test**: End-to-end Betaflight Configurator command compatibility under `USE_MSP_LEAN`.
   - **AAA Layout**: *Arrange* initializes `mspInit()`, `mspSerialInit()`, and `UART0` (`PB0/PB1`); *Act* invokes `mspFcProcessCommand()` for `MSP_API_VERSION`..`MSP_UID`, `MSP_STATUS_EX`, `MSP_RAW_IMU`, `MSP_ATTITUDE`, `MSP_BOXNAMES`, `MSP2_SET_TEXT`/`MSP2_GET_TEXT`, `MSP_SET_MOTOR`/`MSP_MOTOR`, armed/disarmed `MSP_EEPROM_WRITE`, `MSP_DEBUG`, and `MSP_REBOOT`; *Assert* checks `MSP_RESULT_ACK` and exact payload invariants (`1/1/1` profiles, `M1..M4` slider values, armed save block).
   - **Expected Outcome**: Full Configurator connection, status, motor testing, and config save work identically to `BENCH`.
   - **Real-World Silicon Consequence**: Over-pruning `msp.c` breaks Configurator handshake or disarmed motor testing on the bench.

4. **`Test_04_LeanMspTrimmedCommandsAndCliLockout_RejectUnusedAndIgnoreCliTriggers`** ([`aries_phase5_opt_unittest.cc#L584-L643`](../../src/test/unit/aries_phase5_opt_unittest.cc#L584-L643))
   - **Condition Under Test**: Rejection of 19 stripped commands (`MSP2_CLI_SETTING*`, `MSP_WING`/`SET_WING`, `MSP_PITOT`, `MSP_SONAR_ALTITUDE`, `MSP_MULTIPLE_MSP`, `MSP_COPY_PROFILE`, `MSP_SELECT_SETTING`, `MSP_PIDNAMES`, `MSP_PID_CONTROLLER`/`SET_PID_CONTROLLER`, `MSP_TX_INFO`/`SET_TX_INFO`, `MSP_NAME`/`SET_NAME`, `MSP_MOTOR_TELEMETRY`, `MSP2_*_MOTOR_OUTPUT_REORDERING`) and UART0 CLI-trigger immunity.
   - **AAA Layout**: *Arrange* feeds `#\r\n\x02get\n\x03` followed by `$M< MSP_API_VERSION` into `UART0` ISR + `mspSerialProcess()`; *Assert* checks `MSP_RESULT_ERROR` for all 19 stripped IDs, `s_cliEntries == 0`, and valid `$M> MSP_API_VERSION` response.
   - **Expected Outcome**: Unused handlers stay unlinked and stray `#`/`\r`/`0x02` bytes never wedge UART0.
   - **Real-World Silicon Consequence**: Unhandled `0x02` or line noise cannot stall the flight loop or hijack MSP telemetry.

5. **`Test_05_MavlinkOnly_ZeroCostNoMspHeaderStubsAndCallerBuildClean`** ([`aries_phase5_opt_unittest.cc#L648-L678`](../../src/test/unit/aries_phase5_opt_unittest.cc#L648-L678))
   - **Condition Under Test**: Zero-cost `#ifndef USE_MSP` inline/macro stubs in `msp.h`, `msp_serial.h`, and `msp_box.h`.
   - **AAA Layout**: *Arrange* reads `msp.h`, `msp_serial.h`, `msp_box.h`, `config.c`, `init.c`, `tasks.c`; *Assert* confirms `#ifdef USE_MSP` / `#else` stubs cover all external callers (`mspInit`, `mspSerialProcess`, `mspSerialIsConfiguratorActive`, `mspSerialAllocatePorts`, `initActiveBoxIds`).
   - **Expected Outcome**: `MAVLINK_ONLY` excludes all MSP C files with zero upstream `#ifdef` clutter and zero link errors.
   - **Real-World Silicon Consequence**: Missing header stubs break `MAVLINK_ONLY` linkage on `init.c`/`tasks.c`/`core.c`/`failsafe.c`.

6. **`Test_06_StackHeadroomAndBaremetalErrnoInvariant_PreservedAcrossModes`** ([`aries_phase5_opt_unittest.cc#L683-L709`](../../src/test/unit/aries_phase5_opt_unittest.cc#L683-L709))
   - **Condition Under Test**: 8 KB `.stack` + 32 B `.noinit` guard preservation in `aries_v3.ld`, bare-metal `__errno()` in `system.c`, and conditional `__getreent` audit in `aries_elf_invariants_unittest.py`.
   - **AAA Layout**: *Arrange* reads `aries_v3.ld`, `system.c`, and `aries_elf_invariants_unittest.py`; *Assert* verifies `LENGTH = 242K`, `ASSERT(_stack_size >= 0x2000)`, `ASSERT(_sstack >= (_enoinit + 32))`, `__errno(void)`, `getreent.o`, and `has_strtoll` conditional guard.
   - **Expected Outcome**: CLI-free builds GC `__getreent` safely without pulling `libnosys.a(getreent.o)` or breaking `sqrtf(x < 0)` `__errno()`.
   - **Real-World Silicon Consequence**: Naively dropping `thejas32_reent` causes `sqrtf(x < 0)` to trap on `NULL` (`mcause = 7`).

---

## 4. Code Implementation Rationales

1. **Make & Target Profile Plumbing ([`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk#L58-L74), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L253-L270), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk#L144-L156))**:
   - Defaulted `ARIES_FLIGHT_MODE ?= BENCH` with strict `$(filter ...)` validation and `-DARIES_FLIGHT_MODE_$(ARIES_FLIGHT_MODE)=1` in `DEVICE_FLAGS`.
   - Excluded `cli/cli.c` in `LEAN_MSP` and additionally excluded `cli/settings.c`, `msp/msp.c`, `msp/msp_box.c`, `msp/msp_serial.c` in `MAVLINK_ONLY`.
2. **Global `USE_MSP` Gate & Zero-Cost Header Stubs ([`common_pre.h`](../../src/main/target/common_pre.h#L98-L101), [`src/test/unit/platform.h`](../../src/test/unit/platform.h#L55-L57), [`msp.h`](../../src/main/msp/msp.h#L64-L82), [`msp_serial.h`](../../src/main/msp/msp_serial.h#L161-L185), [`msp_box.h`](../../src/main/msp/msp_box.h#L37-L56))**:
   - Defined `#ifndef USE_MSP #define USE_MSP #endif` in `common_pre.h` and `src/test/unit/platform.h` so upstream targets and host unit tests remain untouched.
   - Added `static inline` / macro `#ifndef USE_MSP` stubs in `msp.h`, `msp_serial.h`, and `msp_box.h`, allowing `init.c`, `tasks.c`, `core.c`, `config.c`, `failsafe.c`, `beeper.c`, and `current.c` to compile cleanly with `USE_MSP` disabled.
3. **Lean MSP Pruning ([`msp.c`](../../src/main/msp/msp.c))**:
   - Guarded 17 non-Configurator/multi-airframe handlers (`MSP_NAME`, `MSP_SET_NAME`, `MSP_MOTOR_TELEMETRY`, `MSP2_*_MOTOR_OUTPUT_REORDERING`, `MSP_SONAR_ALTITUDE`, `MSP_PIDNAMES`, `MSP_PID_CONTROLLER`, `MSP_SET_PID_CONTROLLER`, `MSP_TX_INFO`, `MSP_SET_TX_INFO`, `MSP_WING`, `MSP_SET_WING`, `MSP_PITOT`, `MSP_MULTIPLE_MSP` + `mspFcProcessOutCommand`, `MSP_SELECT_SETTING`, `MSP_COPY_PROFILE`) under `#ifndef USE_MSP_LEAN` and added `UNUSED(srcDesc)` in `mspFcProcessOutCommandWithArg`.
4. **8 KB `.stack` & `__errno` Audit Alignment ([`aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py#L420-L441))**:
   - Kept `0x2000` (8 KB) stack intact (`> 126 KB` free SRAM in `LEAN_MSP`/`MAVLINK_ONLY` makes stack shrinking unnecessary and avoids `0x0023E800` ROM bootloader overlap).
   - Updated `test_07` to require `<__getreent>` when `has_strtoll` is true while always enforcing `getreent.o == 0` and non-NULL `<__errno>`.

---

## 5. Expected vs. Actual Outputs

### A. Host Unit Tests & ELF/Build Verification
| Check | Scope | Expected | Actual |
| :--- | :--- | :--- | :--- |
| Host C++ Suites (`make -C src/test -j4 ...`) | 39 suites (`35` ARIES incl. `aries_phase5_opt_unittest` + `scheduler`, `flight_mixer_wing`, `rc_controls`, `rc`) | All pass | **39/39 suites PASS** (`6/6` in `aries_phase5_opt_unittest`) |
| Host Python Suites | `aries_com_proxy_unittest.py` + `aries_build_verify_script_unittest.py` | All pass | **11/11 PASS** (`7/7` + `4/4`) |
| Invalid Mode Guard | `make TARGET=ARIESV3 ARIES_FLIGHT_MODE=INVALID` | Fail fast | **PASS** (`ARIES.mk:63: *** Invalid ARIES_FLIGHT_MODE='INVALID'... Stop.`) |
| ELF Invariants (`aries_elf_invariants_unittest.py`) | `BENCH`, `LEAN_MSP`, `MAVLINK_ONLY` | 10/10 PASS | **10/10 PASS** across all 3 clean modes (`0` RVC, `0` M-ext, `0` HW-FP) |
| Build Verify (`./src/test/unit/aries/build_verify.sh`) | `BENCH`, `LEAN_MSP` (`PROBE=0` & `PROBE=1`), `MAVLINK_ONLY` | 10/10 PASS | **10/10 PASS** across all 4 variants |

### B. Binary Footprint Matrix Across `ARIES_FLIGHT_MODE` Variants
| Build Variant | `.text` (B) | `.data` (B) | `.bss` (B) | Total ELF SRAM (B) | Delta vs Phase 4 | `.bin` Size (B) | `_end` Address | Headroom (< 242 KB) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`BENCH` Clean (`PROBE=0`, default)** | 143,678 | 532 | 24,092 | **168,302** | `0 B` | 144,212 | `0x0022b170` | **79,506 B** |
| **`LEAN_MSP` Thin Probe (`PROBE=1`)** | 98,610 | 520 | 23,748 | **122,878** | `-45,424 B` | 99,132 | `0x00220000` | **124,930 B** |
| **`LEAN_MSP` Clean (`PROBE=0`)** | 97,510 | 520 | 23,708 | **121,738** | **`-46,564 B`** | 98,032 | `0x0021fb90` | **126,070 B** |
| **`MAVLINK_ONLY` Clean (`PROBE=0`)** | 70,734 | 492 | 22,432 | **93,658** | **`-74,644 B`** | 71,228 | `0x00218de0` | **154,150 B** |

### C. Physical Hardware Verification ([`tempfiles/phase5.log`](../../tempfiles/phase5.log))
- **Flashed Image**: [`tempfiles/phase_5/betaflight_ARIESV3_lean_msp_thin_probe.bin`](../../tempfiles/phase_5/betaflight_ARIESV3_lean_msp_thin_probe.bin) (`Dec  5 202622:27:51norevis`, `Board: ARV3 / ARIESV3`, `MCU: THEJAS32`).
- **Session Duration & Scope**: `329,142 ms` (`~5m 29s`), 2 Configurator WebSocket sessions (`127.0.0.1:13274` and `127.0.0.1:3052`), `10,130` reassembled RX MSP frames (`313,355 B`: `10,112` `MSP1(> )`, `11` `MSP2(> )`, `7` expected `!` rejects incl. trimmed `MSP2_MOTOR_OUTPUT_REORDERING` `cmd=12289`), `1` Configurator `\x02get esc_sensor_uart\n\x03` query (`22:35:50.607`).
- **Telemetry & Fault Counters (`47` `[DECODED HBHEX]` samples, `ms=8061 -> 329142`)**:
  - **`[T2FRZ]` Stalls**: `0`
  - **Traps / Panics (`FATAL` / `mcause` / `TRAP`)**: `0`
  - **MSP CRC Errors**: `0`
  - **Bus Error Counters**: `u1Err=0 u2Err=0 i2c0Err=0 i2c2Err=0 spi3=0` on all `47` heartbeats
  - **Stack Watermark**: `minSp=0x0021FF40`, `ok=1` on all `47` heartbeats (`192 B` below thin-probe `_estack = 0x00220000` at `ariesProbeTickMain`, 8 KB stack intact)
  - **`maxLoopUs`**: **`1,594–3,694 us`** across the entire `329.1 s` run — Configurator's `\x02get esc_sensor_uart\n\x03` was ignored cleanly with zero `[STRAY 0x02]` CLI reply and zero `54 ms` spike!
- **Functional Silicon Proofs**:
  1. **`1/1/1` Profile Counts (`MSP_STATUS_EX`, `cmd=150`, `1,102` replies)**: `PID_PROFILE_COUNT = 1`, `CONTROL_RATE_PROFILE_COUNT = 1`, `BATTERY_PROFILE_COUNT = 1`.
  2. **Quad-X Motor Slider Sweeps (`MSP_SET_MOTOR` / `MSP_MOTOR`)**: `109` TX `MSP_SET_MOTOR` (`cmd=214`, `ch1: 1000..1900`, `ch2..4: 1000..1760`) produced `2,154` active RX `MSP_MOTOR` (`cmd=104`) echoes (`M1: 1330..1900`, `M2: 1330..1760`, `M3: 1100..1760`, `M4: 1330..1760`, `M5..M8: 0`).

---

## 6. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 5 Status | Verified Evidence |
| :---: | :--- | :---: | :--- |
| 1 | Non-`master` Branch | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` |
| 2 | `<= 242 KB` Bootloader-Safe SRAM (`0x0023E7FF`) | **PASS** | `168,302 B` (`BENCH`), `121,738 B` (`LEAN_MSP`), `93,658 B` (`MAVLINK_ONLY`) |
| 3 | `_start` Anchored at `0x00202000` | **PASS** | `build_verify.sh` 10/10 PASS + physical boot in `phase5.log` |
| 4 | Strictly `0` Compressed RVC (`c.`) Opcodes | **PASS** | `aries_elf_invariants_unittest.py` + `build_verify.sh` (`0` `c.`) |
| 5 | Strictly `0` Hardware `M`-Extension Opcodes | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` M-ext) |
| 6 | Pure Soft-Float Architecture (0 HW-FP) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` HW-FP) |
| 7 | `H19` MMIO Atomics (`0` runtime `csrc mstatus`) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS |
| 8 | `CONFIG_IN_RAM` (`EEPROM_SIZE 4096`, `.noinit`) | **PASS** | `.pg_registry = 1,008 B` inside `4,096 B` `.noinit` |
| 9 | 8 KB `.stack` + `32 B` Guard Band Intact | **PASS** | `_stack_size = 0x2000`; physical `minSp = 0x0021FF40`, `ok=1` |
| 10 | Non-Blocking Timer 1 PWM & 1.0 kHz Loop | **PASS** | `DEFAULT_PID_PROCESS_DENOM = 8`; `maxLoopUs <= 3,694 us`, `0` stalls |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **3-Profile `ARIES_FLIGHT_MODE` (`BENCH \| LEAN_MSP \| MAVLINK_ONLY`)** | **10/10** | Preserves `BENCH` diagnostics (`168.3 KB`) while delivering `121.7 KB` (`LEAN_MSP`) and `93.7 KB` (`MAVLINK_ONLY`) flight builds. |
| **Zero-Cost `#ifndef USE_MSP` Header Stubs** | **10/10** | Eliminated all MSP C files in `MAVLINK_ONLY` without scattering `#ifdef USE_MSP` across 7 upstream files. |
| **Keeping 8 KB `.stack` (`0x2000`) Intact** | **10/10** | Avoided weakening nested-IRQ stack safety or touching `0x0023E800` ROM RAM while still achieving `126–154 KB` free SRAM. |
| **`USE_MSP_LEAN` Selective Handler Pruning** | **9.5/10** | Dropped 17 unused handlers while keeping Betaflight Configurator 2027.6.0 functional (`phase5.log` proved `10,130` RX frames + `109` motor sweeps). |
| **Conditional `has_strtoll` Check in `test_07`** | **9.5/10** | Prevented false test failures when `__getreent` is GC'd in CLI-free builds while still guaranteeing non-NULL `__errno()` for `sqrtf(x < 0)`. |

### Deep-Dive Critique
- **What Went Wrong Previously**: Upstream unit tests (`src/test/unit/platform.h`) did not define `USE_MSP`, initially breaking `aries_cli_entry_unittest` until `#ifndef USE_MSP #define USE_MSP #endif` was added to `unit/platform.h` alongside `common_pre.h`. Also, Configurator's `\x02get esc_sensor_uart` CLI probe caused `54 ms` loop spikes whenever `USE_CLI` was linked.
- **What Could Have Been Done Better**: `cli/settings.c` remains compiled (with `valueTable` GC'd) in `LEAN_MSP` solely for `lookupTables[table].valueCount` in `msp.c`; separating `lookupTables` counts if ever needed would trim another ~1–2 KB, though `126 KB` free SRAM already makes that unnecessary.
- **What Were the Good / Brilliant Parts**: Beating Phase 5's Best-Case SRAM targets (`121.7 KB` `LEAN_MSP`, `93.7 KB` `MAVLINK_ONLY`, **`-135,926 B`** cumulative reduction from `229,584 B`) while keeping the full 8 KB `.stack`, Configurator support in `LEAN_MSP`, and proving `maxLoopUs <= 3,694 us` on physical THEJAS32 silicon in `phase5.log`.
