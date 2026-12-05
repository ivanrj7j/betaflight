# Optimization Phase 04: PG/EEPROM Shrink (4096 B), Single Profiles (`1/1/1`), `rc_adjustments` Removal & Dedicated Quad-X `mixTable`

## 1. Header & Traceability

- **Phase ID**: Opt-04 (Phase 4 of 10-Phase Optimization & NIDAR Bringup Plan)
- **Date / Timestamp**: 2026-12-05
- **Git Commit**: `d7396c346` (plus Phase 4 working-tree changes)
- **Active Branch**: `optimization/nidar-v2-2-footprint-and-nav` (strictly non-`master`)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz (`0x00202000`–`0x0023E7FF`, 242 KB bootloader-safe SRAM)
- **Roadmap & Playbook References**:
  - [`knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) (Phase 4)
  - [`knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](../../knowledgebase/optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md)
  - [`knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](../../knowledgebase/optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md)
- **Physical Silicon Capture**: [`tempfiles/phase4.log`](../../tempfiles/phase4.log) (`44,303` lines, `285.4 s` / `~4m 45s` live run on `COM9` via [`scripts/com_proxy.py`](../../scripts/com_proxy.py))
- **Unit Test Suite**: [`src/test/unit/aries_phase4_opt_unittest.cc`](../../src/test/unit/aries_phase4_opt_unittest.cc) (`6/6` PASS)

---

## 2. High-Level Executive Overview

After Phase 3 (`189,466 B` clean SRAM, `58,342 B` headroom), `TARGET=ARIESV3` still carried:
- Multi-profile parameter group arrays (`PID_PROFILE_COUNT = 3`, `CONTROL_RATE_PROFILE_COUNT = 6`, `BATTERY_PROFILE_COUNT = 3`, `MAX_MODE_ACTIVATION_CONDITION_COUNT = 20`) inflating both `.pg_registry` / EEPROM serialization (`~2.75 KB`) and an oversized `8,192 B` `.noinit` `eepromData[]` buffer.
- `fc/rc_adjustments.c` (in-flight knob adjustments) unconditionally linked and called across core/config/CLI/MSP.
- Full generic multi-rotor/airplane/tricopter/servo `mixer_init.c` + `mixer.c` (`customMotorMixer`, `mixerRules`, servo routing, crashflip/multi-frame branches) despite ARIES v3 NIDAR flying strictly a 4-motor Quad-X airframe.

Phase 4 executes the PG/EEPROM/Profile/Mixer downsizing stage without sacrificing Configurator compatibility, Motor tab slider safety, or `.noinit` reboot persistence:
1. Wrapped `PID_PROFILE_COUNT`, `BATTERY_PROFILE_COUNT`, and `MAX_MODE_ACTIVATION_CONDITION_COUNT` with `#ifndef` guards in [`common_pre.h`](../../src/main/target/common_pre.h#L355-L364) and [`rc_modes.h`](../../src/main/fc/rc_modes.h#L99-L101), then set `1 / 1 / 1 / 10` and `EEPROM_SIZE 4096` in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) (updating the `< 4096` guard in [`config.h`](../../src/platform/ARIES/target/ARIESV3/config.h)).
2. Excluded `fc/rc_adjustments.c` in [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk) and `#undef`'d `USE_RC_ADJUSTMENTS` in `target.h`, gating all callers in [`core.c`](../../src/main/fc/core.c#L1102-L1106), [`config.c`](../../src/main/config/config.c#L175-L177), [`cli.c`](../../src/main/cli/cli.c#L1860-L1988,L8450,L8618), and [`msp.c`](../../src/main/msp/msp.c#L1550-L1564,L3174-L3203).
3. Added `#define USE_QUAD_MIXER_ONLY` in `target.h` and implemented a dedicated Quad-X `mixTable()` fast path in [`mixer.c`](../../src/main/flight/mixer.c) + [`mixer_init.c`](../../src/main/flight/mixer_init.c) (stripping `customMotorMixer`, returning `hasServos() == false`, keeping `applyThrottleLimit`, `scaleAirmodeTransition`, `updateDynLpfCutoffs`, `initEscEndpoints`, and disarmed motor-test overrides intact).

**Net Result:** Clean release footprint dropped from **189,466 B** to **168,302 B** (**`-21,164 B`** in Phase 4; **`-61,282 B`** cumulative from `229,584 B`, leaving **`79,506 B`** SRAM headroom), `.pg_registry` shrank to **`1,008 B`** (`36` entries, **`1,235 B`** total serialized EEPROM inside `4,096 B` `.noinit`), and physical silicon passed a **`285.4 s`** live Configurator + Quad-X motor slider soak with zero faults.

---

## 3. Unit Test Design Rationales (Living Documentation)

All 6 Phase 4 tests in [`src/test/unit/aries_phase4_opt_unittest.cc`](../../src/test/unit/aries_phase4_opt_unittest.cc) were authored before implementation changes (TDD Step 1):

1. **`Test_01_TargetAndHeaders_EnforceSingleProfilesAux10QuadOnlyAndEeprom4096`** ([`aries_phase4_opt_unittest.cc#L386-L420`](../../src/test/unit/aries_phase4_opt_unittest.cc#L386-L420))
   - **Condition Under Test**: Preprocessor configuration of `ARIESV3` `target.h` + `common_pre.h`/`common_post.h`/`rc_modes.h` and `< 4096` guard in `config.h`.
   - **AAA Layout**: *Arrange* includes `ARIESV3` headers; *Act/Assert* verifies `PID_PROFILE_COUNT == 1`, `CONTROL_RATE_PROFILE_COUNT == 1`, `BATTERY_PROFILE_COUNT == 1`, `MAX_MODE_ACTIVATION_CONDITION_COUNT == 10`, `EEPROM_SIZE == 4096`, `MAX_SUPPORTED_MOTORS == 4`, `USE_QUAD_MIXER_ONLY` defined, and `USE_RC_ADJUSTMENTS` undefined, plus source checks for `#ifndef` guards.
   - **Expected Outcome**: Single profiles (`1/1/1`), 10 aux mode slots, Quad-only mixer, 4 KB EEPROM, and `USE_RC_ADJUSTMENTS` stripped.
   - **Real-World Silicon Consequence**: Without `#ifndef` wrappers in `common_pre.h`/`rc_modes.h`, profile counts silently snap back to `3/6/3` and `20`, overflowing the `4,096 B` `.noinit` EEPROM buffer or wasting `.bss`.

2. **`Test_02_RcAdjustmentsExcluded_TargetMkCallSitesGuardedAndAuxModesWork`** ([`aries_phase4_opt_unittest.cc#L424-L478`](../../src/test/unit/aries_phase4_opt_unittest.cc#L424-L478))
   - **Condition Under Test**: Exclusion of `fc/rc_adjustments.c` in `target.mk`, `#ifdef USE_RC_ADJUSTMENTS` guarding of all callers, and preserved `BOXARM`/`BOXANGLE` aux mode evaluation.
   - **AAA Layout**: *Arrange* reads `target.mk`, `core.c`, `config.c`, `cli.c`, `msp.c`; *Act* verifies exclude token + `#ifdef USE_RC_ADJUSTMENTS` guards and exercises `updateActivatedModes()` on `modeActivationConditionsMutable(0..9)`; *Assert* confirms clean gating and functional aux modes across 10 slots.
   - **Expected Outcome**: `rc_adjustments.c` omitted cleanly with zero unresolved symbols and full aux-mode arming/angle operation.
   - **Real-World Silicon Consequence**: Unguarded callers fail `-Werror` LTO linking; broken `rc_modes` blocks arming/flight-mode switching on RC channels.

3. **`Test_03_Eeprom4096_PgTableSerializesUnder1600BSurvivesRebootAndRejectsCorruption`** ([`aries_phase4_opt_unittest.cc#L482-L532`](../../src/test/unit/aries_phase4_opt_unittest.cc#L482-L532))
   - **Condition Under Test**: Real `config_eeprom.c` + `pg.c` serialization, CRC-16-CCITT validation, `.noinit` warm reboot retention, and corrupted-byte rejection within `EEPROM_SIZE = 4096`.
   - **AAA Layout**: *Arrange* resets PG defaults and sets modified `pilotConfig` / `pidConfig` values; *Act* calls `writeConfigToEEPROM()`, checks serialized byte length `< 1600`, clears RAM defaults, calls `readEEPROM()`, and corrupts a payload byte; *Assert* verifies exact persistence on valid CRC and `false` return on corrupted CRC.
   - **Expected Outcome**: Serialized config fits well under `1,600 B` inside `4,096 B` `.noinit`, survives reboot, and rejects bit flips.
   - **Real-World Silicon Consequence**: Exceeding `4,096 B` triggers `FAILURE_CONFIG_STORE_FAILURE` panic on boot; broken CRC accepts garbage PIDs/rates into flight.

4. **`Test_04_QuadXMixerOnly_CustomMixerStrippedHasServosFalseAndFastPathActive`** ([`aries_phase4_opt_unittest.cc#L536-L564`](../../src/test/unit/aries_phase4_opt_unittest.cc#L536-L564))
   - **Condition Under Test**: `USE_QUAD_MIXER_ONLY` source guards in `mixer.c` and `mixer_init.c` (`hasServos()`, `customMotorMixer`, `motorOutputMixSign`, `crashflipSuccess`, and helper placement).
   - **AAA Layout**: *Arrange* reads `mixer.c` and `mixer_init.c`; *Act* evaluates `hasServos()` and checks guard positions; *Assert* confirms `hasServos() == false` and dedicated `#if defined(USE_QUAD_MIXER_ONLY)` `mixTable()` path.
   - **Expected Outcome**: Servo/custom-mixer/tricopter paths are compiled out without hiding `applyThrottleLimit`/`scaleAirmodeTransition`/`updateDynLpfCutoffs`.
   - **Real-World Silicon Consequence**: Leaving `hasServos()` or `customMotorMixer` active pulls mixer tables and servo code back into `.text`/`.rodata`; misplacing helper functions breaks compilation under `USE_QUAD_MIXER_ONLY`.

5. **`Test_05_QuadXMixTable_BitExactEquivalenceAgainstReferenceAcross432ArmedAndDisarmedGrid`** ([`aries_phase4_opt_unittest.cc#L568-L672`](../../src/test/unit/aries_phase4_opt_unittest.cc#L568-L672))
   - **Condition Under Test**: Dedicated Quad-X `mixTable()` math vs full Betaflight `QUADX` reference equations across 432 armed and disarmed input combinations.
   - **AAA Layout**: *Arrange* sweeps `pidSum` (`roll/pitch/yaw`), throttle (`[0.0, 0.25, 0.75, 1.0]`), `airmode`, `motorLimit`, and armed/disarmed states across 432 grid points; *Act* executes `mixTable()`; *Assert* verifies bit-exact (`<= 1e-5f`) equivalence for `motor[0..3]` (`M0: -R+P-Y`, `M1: -R-P+Y`, `M2: +R+P+Y`, `M3: +R-P-Y`), airmode desaturation clamping, and disarmed override behavior.
   - **Expected Outcome**: All 432 test vectors match Betaflight's `mixerQuadX[]` sign table and scaling identically.
   - **Real-World Silicon Consequence**: A single sign inversion in `M0..M3` causes instant flip-over on takeoff; broken desaturation/clamping causes yaw/roll saturation loss.

6. **`Test_06_InitEscEndpointsAndDisarmedSliders_EnforceLimitsAndZeroSpill`** ([`aries_phase4_opt_unittest.cc#L676-L745`](../../src/test/unit/aries_phase4_opt_unittest.cc#L676-L745))
   - **Condition Under Test**: `initEscEndpoints()`, `mixerInitProfile()`, and Configurator Motors-tab `motor_disarmed[]` slider writes on `motor[0..3]`.
   - **AAA Layout**: *Arrange* configures motor output bounds (`1000..2000`, `digitalIdleOffsetValue`) and canary guards past `motor[3]`; *Act* runs `initEscEndpoints()`, `mixerInitProfile()`, and disarmed `mixTable()`; *Assert* verifies `motorOutputLow`/`High`/`Disarmed` scaling, `motor[0..3]` tracking `motor_disarmed[]`, and zero out-of-bounds spill.
   - **Expected Outcome**: Safe disarmed endpoints and bounded 4-motor array writes.
   - **Real-World Silicon Consequence**: Missing `initEscEndpoints()` leaves PWM outputs uncalibrated; out-of-bounds `motor[4..7]` writes corrupt adjacent `.bss` variables when `MAX_SUPPORTED_MOTORS == 4`.

*(Also aligned existing target/PG/EEPROM bounds in 5 legacy host test suites: `aries_target_config_unittest.cc`, `aries_pg_bounds_unittest.cc`, `aries_integration_unittest.cc`, `aries_config_flash_unittest.cc`, and `aries_pg_eeprom_migration_unittest.cc` to `EEPROM_SIZE == 4096`.)*

---

## 4. Code Implementation Rationales

1. **Preprocessor Guarding & `ARIESV3` `1/1/1` Profile + `4096 B` EEPROM ([`common_pre.h`](../../src/main/target/common_pre.h#L355-L364), [`rc_modes.h`](../../src/main/fc/rc_modes.h#L99-L101), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`config.h`](../../src/platform/ARIES/target/ARIESV3/config.h))**:
   - Wrapped `PID_PROFILE_COUNT`, `BATTERY_PROFILE_COUNT`, and `MAX_MODE_ACTIVATION_CONDITION_COUNT` with `#ifndef` so `target.h` overrides stick across include orders.
   - Set `PID_PROFILE_COUNT 1`, `CONTROL_RATE_PROFILE_COUNT 1`, `BATTERY_PROFILE_COUNT 1`, `MAX_MODE_ACTIVATION_CONDITION_COUNT 10`, and `EEPROM_SIZE 4096`, and updated `config.h`'s compile-time check from `< 8192` to `< 4096` (verified serialized config = `1,235 B` -> `3.3x` margin inside `4,096 B`).

2. **`USE_RC_ADJUSTMENTS` Pruning ([`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), [`core.c`](../../src/main/fc/core.c#L1102-L1106), [`config.c`](../../src/main/config/config.c#L175-L177), [`cli.c`](../../src/main/cli/cli.c#L1860-L1988,L8450,L8618), [`msp.c`](../../src/main/msp/msp.c#L1550-L1564,L3174-L3203))**:
   - Excluded `fc/rc_adjustments.c` in `target.mk` and `#undef`'d `USE_RC_ADJUSTMENTS` in `target.h`; wrapped `processRcAdjustments()`, `adjustmentRanges` CLI/MSP handlers, and `resetAdjustmentStates()` under `#ifdef USE_RC_ADJUSTMENTS`.

3. **Dedicated Quad-X `mixTable()` ([`mixer_init.c`](../../src/main/flight/mixer_init.c), [`mixer.c`](../../src/main/flight/mixer.c))**:
   - Guarded `customMotorMixer`, `mixerRules`, `motorOutputMixSign`, `crashflipSuccess`, and `hasServos()` (`false`) under `USE_QUAD_MIXER_ONLY`.
   - Moved `applyThrottleLimit()`, `scaleAirmodeTransition()`, and `updateDynLpfCutoffs()` above the `#if defined(USE_QUAD_MIXER_ONLY)` split so both paths share them cleanly without duplication.
   - Implemented direct 4-motor Quad-X `M0..M3` mixing in `mixTable()` (`M0 = -R+P-Y`, `M1 = -R-P+Y`, `M2 = +R+P+Y`, `M3 = +R-P-Y`) preserving airmode desaturation, throttle boost/limit, and disarmed slider passthrough.

---

## 5. Expected vs. Actual Outputs

### A. Host Unit Tests & ELF/Build Verification
| Check | Scope | Expected | Actual |
| :--- | :--- | :--- | :--- |
| Host C++ Suites (`make -C src/test -j4 ...`) | 38 suites (`34` ARIES incl. `aries_phase4_opt_unittest` + `scheduler`, `flight_mixer_wing`, `rc_controls`, `rc`) | All pass | **38/38 suites PASS** (`6/6` in `aries_phase4_opt_unittest` incl. 432-point Quad-X oracle) |
| Host Python Suites | `aries_com_proxy_unittest.py` + `aries_build_verify_script_unittest.py` | All pass | **11/11 PASS** (`7/7` + `4/4`) |
| ELF Invariants (`aries_elf_invariants_unittest.py`) | RVC, M-ext, HW-FP, `csrc mstatus`, `getreent`, stack, etc. | 10/10 PASS | **10/10 PASS** (`0` RVC, `0` M-ext, `0` HW-FP) |
| Build Verify (`./src/test/unit/aries/build_verify.sh`) | Both `PROBE=0` and `PROBE=1` builds | 10/10 PASS | **10/10 PASS** on both `PROBE=0` and `PROBE=1` |

### B. Binary Footprint & PG/EEPROM Delta (Phase 3 vs. Phase 4)
| Build Variant | `.text` (B) | `.data` (B) | `.bss` (B) | Total ELF SRAM (B) | `.bin` Size (B) | `_end` Address | Headroom (< 242 KB) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Phase 3 Clean Release (`PROBE=0`)** | 157,210 | 548 | 31,708 | **189,466** | **157,760** | `0x00230420` | **58,342** |
| **Phase 4 Thin Probe (`PROBE=1`)** | 144,770 | 532 | 24,132 | **169,434** | **145,304** | `0x0022b5e0` | **78,374** |
| **Phase 4 Clean Release (`PROBE=0`)** | 143,678 | 532 | 24,092 | **168,302** (`-21,164 B`) | **144,212** | `0x0022b170` | **79,506** |

- **PG Registry & EEPROM Audit (Clean Release)**: `.pg_registry = 1,008 B` (`36` entries), `1,013 B` serialized payload + `222 B` framing = **`1,235 B`** total inside `eepromData[4096]` (`0x1000` in `.noinit`), `initEscEndpoints = 0x17c` (`380 B`).

### C. Physical Hardware Verification ([`tempfiles/phase4.log`](../../tempfiles/phase4.log))
- **Flashed Image**: [`tempfiles/phase_4/betaflight_ARIESV3_thin_probe.bin`](../../tempfiles/phase_4/betaflight_ARIESV3_thin_probe.bin) (`Dec  5 202621:55:26norevis`, `Board: ARV3 / ARIESV3`, `MCU: THEJAS32`).
- **Session Duration & Scope**: `285,361 ms` (`~4m 45s`), `1` Configurator WebSocket session (`21:59:30.103` -> `22:04:02.182`), `9,056` TX MSP frames (`9,050` MSP1 + `6` MSP2), `8,790` reassembled RX MSP frames (`8,783` `MSP1(> )`, `5` `MSP2(> )`, `2` expected `[MSP REJECT]` `cmd=12294`/`246`), `1` expected Configurator binary CLI query (`\x02get esc_sensor_uart\n\x03`).
- **Telemetry & Fault Counters (`42` `[DECODED HBHEX]` samples, `ms=8061 -> 285361`)**:
  - **`[T2FRZ]` Stalls**: `0`
  - **Traps / Panics (`FATAL` / `mcause` / `TRAP`)**: `0`
  - **MSP CRC Errors**: `0`
  - **Bus Error Counters**: `u1Err=0 u2Err=0 i2c0Err=0 i2c2Err=0 spi3=0` on all `42` heartbeats
  - **Stack Watermark**: `minSp=0x0022B520`, `ok=1` on all `42` heartbeats (`192 B` below thin-probe `_estack = 0x0022b5e0` at `ariesProbeTickMain`, with 8 KB stack intact)
  - **`maxLoopUs`**: `1709 us` idle -> `54882 us` on the single `\x02get esc_sensor_uart\n\x03` query (`21:59:34.150`), then flat at `54882 us` through all `116` motor test commands and clean disconnect (`22:04:04.741`).
- **Functional Silicon Proofs**:
  1. **Single-Profile Counts on Wire (`MSP_STATUS_EX`, `cmd=150`, `938` replies)**: Decoded bytes verified `PID_PROFILE_COUNT = 1` (byte 13), `CONTROL_RATE_PROFILE_COUNT = 1` (byte 24), and `BATTERY_PROFILE_COUNT = 1` (byte 25).
  2. **Dedicated Quad-X Motor Output (`MSP_SET_MOTOR` / `MSP_MOTOR`)**: Idle `MSP_MOTOR` (`cmd=104`) returned `(1000, 1000, 1000, 1000, 0, 0, 0, 0)`; `116` TX `MSP_SET_MOTOR` (`cmd=214`) slider commands (`ch1: 1000..2000`, `ch2..4: 1000..1740`, `ch5..8: 1000`) produced `1,864` active RX `MSP_MOTOR` replies (`M1: 1050..2000`, `M2..M4: 1050..1740`, `M5..M8: 0`).
  3. **Runaway Takeoff Prevention Messages Explained**: Configurator toggles `MSP_SET_ARMING_DISABLED` (`cmd=99`) with `[0, 1]` when the Motors-tab safety switch is enabled (`runawayTakeoffTemporaryDisable(1)` at `msp.c:4175`) and `[1, 0]` / `[0, 0]` when disabled/disconnected — normal Configurator behavior.

---

## 6. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 4 Status | Verified Evidence |
| :---: | :--- | :---: | :--- |
| 1 | Non-`master` Branch | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` |
| 2 | `<= 242 KB` Bootloader-Safe SRAM (`0x0023E7FF`) | **PASS** | `168,302 B` clean (`_end = 0x0022b170`), `79,506 B` headroom |
| 3 | `_start` Anchored at `0x00202000` | **PASS** | `build_verify.sh` 10/10 PASS + physical boot in `phase4.log` |
| 4 | Strictly `0` Compressed RVC (`c.`) Opcodes | **PASS** | `aries_elf_invariants_unittest.py` + `build_verify.sh` (`0` `c.`) |
| 5 | Strictly `0` Hardware `M`-Extension Opcodes | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` M-ext) |
| 6 | Pure Soft-Float Architecture (0 HW-FP) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS (`0` HW-FP) |
| 7 | `H19` MMIO Atomics (`0` runtime `csrc mstatus`) | **PASS** | `aries_elf_invariants_unittest.py` 10/10 PASS |
| 8 | `CONFIG_IN_RAM` (`EEPROM_SIZE 4096`, `.noinit`) | **PASS** | `1,235 B` total serialized PG payload inside `4,096 B` `.noinit`; `Test_03` PASS |
| 9 | 8 KB `.stack` + `32 B` Guard Band Intact | **PASS** | `_stack_size = 0x2000`; physical `minSp = 0x0022B520`, `ok=1` |
| 10 | Non-Blocking Timer 1 PWM & 1.0 kHz Quad-X Loop | **PASS** | `DEFAULT_PID_PROCESS_DENOM = 8`; `116` `MSP_SET_MOTOR` sweeps, `0` stalls |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **`EEPROM_SIZE 4096` + `1/1/1` Profiles + `10` Aux Modes** | **10/10** | Saved `4,096 B` `.noinit` + ~20% PG overhead (`1,235 B` serialized = `3.3x` margin) while verified bit-for-bit on `MSP_STATUS_EX` wire telemetry. |
| **`#ifndef` Guards in `common_pre.h` & `rc_modes.h`** | **10/10** | Prevented silent multi-profile reversion without breaking upstream targets. |
| **`USE_QUAD_MIXER_ONLY` Direct `M0..M3` `mixTable()`** | **10/10** | Stripped servo/tricopter/custom mixer bloat while verified bit-exact against 432 reference grid points and `116` live silicon slider commands. |
| **`USE_RC_ADJUSTMENTS` Exclusion & Call-Site Guards** | **9.5/10** | Cleanly removed `fc/rc_adjustments.c` across 4 core files while keeping `BOXARM`/aux-mode activation intact. |
| **Shared Helper Placement (`applyThrottleLimit`, etc.)** | **9.5/10** | Avoided duplicating helper logic between `USE_QUAD_MIXER_ONLY` and generic mixer builds (`flight_mixer_wing_unittest` still passes). |

### Deep-Dive Critique
- **What Went Wrong Previously**: Upstream `common_pre.h` and `rc_modes.h` hardcoded `3/6/3` profiles and `20` aux slots without `#ifndef`, forcing `EEPROM_SIZE 8192` and inflating `.pg_registry`, while generic multi-frame mixer tables and `rc_adjustments.c` occupied ~17 KB of SRAM for unused airframes/features.
- **What Could Have Been Done Better**: Updating `EEPROM_SIZE` from `8192` to `4096` required updating assertions in 5 legacy ARIES host test suites; centralizing expected `ARIESV3` EEPROM sizing in a shared test constant could reduce future test-churn if EEPROM size changes again.
- **What Were the Good / Brilliant Parts**: Reclaiming **`-21,164 B`** SRAM in Phase 4 (`-61,282 B` cumulative from `229,584 B` -> **`168,302 B`**, **`79,506 B` headroom**), verifying `1/1/1` profile counts and Quad-X `M1..M4` slider echoes directly on physical THEJAS32 silicon in `phase4.log`, and building a 432-point mathematical equivalence oracle so `mixTable()` changes carry zero regression risk.
