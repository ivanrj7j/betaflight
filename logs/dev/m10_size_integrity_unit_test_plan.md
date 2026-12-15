# M10 size and invariant remediation: unit tests before implementation

**Date:** 2026-12-13  
**Branch:** `optimization/m10-gps-betaflight-test`  
**Stage:** TDD Step 1 complete; implementation awaits the Step 2 review gate in [`DEVELOPMENT_GUIDE.md`](../../DEVELOPMENT_GUIDE.md#L93-L116).  
**Current image:** `ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0`; `188,724 B` `.bin`, `218,202 B` `size`, 29,606 B under the 242 KiB SRAM limit. See the [Phase 10 M10 bench record](phase_10_m10_ist8310_compass_bench.md#L35-L59) and [optimization inventory](../../knowledgebase/codebase_evaluations/20_EVAL_ARIES_SIZE_OPPORTUNITIES.md).

## Scope and rationale

The immediate correction is to restore the workspace's **8,192 B `CONFIG_IN_RAM` buffer**, while preserving the **8,192 B stack** and all current GPS, compass, CLI, MSP, motor, and logger behavior. The first behavior-preserving code size candidate is replacing the CLI's 64-bit string parsing for 32-bit settings. The tests below define its input behavior and verify that 64-bit parsers really leave the linked image. No implementation or rebuild occurred in this step.

The 4 KiB target setting is present in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L245-L254), [`config.h`](../../src/platform/ARIES/target/ARIESV3/config.h#L43-L52), and old Phase 4/5 tests. The workspace's silicon ground truth says 4 KiB previously caused `FAILURE_CONFIG_STORE_FAILURE`. A sample serialized PG fitting in 4 KiB does not override that requirement.

## Arrange, Act, Assert cases

| Case | Arrange | Act | Assert and physical consequence |
| :--- | :--- | :--- | :--- |
| Target configuration and guard | Compile ARIES target header with active profile and inspect the guard in `config.h`. | Evaluate `CONFIG_IN_RAM` and `EEPROM_SIZE` in [target test](../../src/test/unit/aries_target_config_unittest.cc) and [Phase 4 test](../../src/test/unit/aries_phase4_opt_unittest.cc). | `CONFIG_IN_RAM` remains set; `EEPROM_SIZE=8192`; the minimum guard rejects smaller buffers. Prevents a configuration-store boot panic. |
| PG save, restore, and corruption | Initialize real PG registry; set craft/pilot names, PID, rate, and ARM mode. | Serialize, reset PGs, reload from retained `eepromData`, then flip a stored bit. | 8 KiB storage is available; exact values restore; corrupted CRC rejects the load. Prevents wrong flight gains or mode configuration after a warm reset. |
| Stack and retained buffer layout | Open the linked ELF/map and read `_sstack`, `_estack`, `.noinit`, `.stack`, and `eepromData`. | Run [ELF invariant test](../../src/test/unit/aries_elf_invariants_unittest.py). | Stack is exactly 8 KiB, 16-byte aligned, and at least 32 B above `.noinit`; `eepromData` symbol is exactly 8 KiB inside `.noinit`; `_end` stays within `0x0023E800`. Prevents stack/config collision and bootloader RAM trespass. |
| Unsigned CLI endpoints | Register a real `uint32_t` PG field with maximum `UINT32_MAX`. | Call real `cliSetSettingByName` with `0`, `4294967295`, and whitespace around `=`. | Values are accepted and stored exactly. Preserves BENCH CLI configuration semantics after parser replacement. |
| Signed CLI endpoints | Register a real `int32_t` PG field with symmetric `INT32_MAX` bound. | Set `2147483647` and `-2147483647`. | Values are accepted exactly; `-2147483648` remains rejected by the current symmetric range contract. Prevents changes to existing CLI range rules. |
| CLI invalid and overflow input | Set both PG fields to valid sentinels. | Try `-1` for unsigned; values one above signed/unsigned limits; 20-digit overflow; suffix junk; empty value. | Every input fails and leaves stored PG values unchanged. Prevents wrapped settings from reaching motor/GPS configuration. The cases live in [protocol edge tests](../../src/test/unit/aries_msp_cli_protocol_edge_unittest.cc). |
| Linked parser elimination | Link the BENCH image after an approved implementation. | Inspect ELF32 symbol table directly. | `strtoll`, `strtoull`, `_strtoll_l`, and `_strtoull_l` are absent. Other `__udivdi3` callers are permitted; this test proves actual CLI parser removal without assuming unrelated math can be removed. |
| Broad behavior and silicon regression | Use the exact same M10 BENCH/probe feature profile and toolchain before and after implementation. | Run host protocol/PG/sensor suites, `aries_elf_invariants_unittest.py`, and `build_verify.sh`; compare `.bin`, `size`, and `_end`. | CLI/MSP/GPS/IST8310 contracts remain valid, 0 RVC/M/F instructions, and footprint under 247,808 B. A later user flash must confirm UART0 Configurator and fresh UART2 GPS traffic; no VM flash. |

## Red and green evidence from Step 1

- `make -C src/test test_aries_msp_cli_protocol_edge_unittest`: **13/13 pass**, including the new 32-bit boundary case. This confirms the behavior specification runs against real `cli.c`.
- `make -C src/test test_aries_target_config_unittest`: **11/14 pass**; two new 8 KiB expectations fail on the current 4 KiB target. The third failure is the pre-existing `Flash_GUIDE.md` proxy-link assertion documented in the [M10 compass bench record](phase_10_m10_ist8310_compass_bench.md#L35-L42).
- `make -C src/test test_aries_phase4_opt_unittest`: **4/6 pass**; both updated EEPROM cases fail on current 4 KiB implementation.
- `make -C src/test test_aries_phase5_opt_unittest`: **5/6 pass**; the updated 8 KiB preprocessor check fails.
- `ARIES_EXPECT_M10_PROBE=1 ARIES_EXPECT_M10_MAG=1 python3 -m unittest src/test/unit/aries_elf_invariants_unittest.py -v`: **9/11 pass, 2 expected failures** (`eepromData=4096`; 64-bit CLI parser remains linked). Existing stack and opcode invariants pass.
- `git diff --check`: pass.

## Implementation decision after review

1. Restore `EEPROM_SIZE=8192` and a matching compile-time minimum, retaining the 8 KiB stack and 32 B guard.
2. Replace CLI 64-bit conversion only if the new boundary tests and existing command behavior remain bit-for-bit equivalent. Compare linked symbol and binary deltas; report both binary and total SRAM effects, since restoring the config buffer adds 4 KiB SRAM.
3. Leave broader MSP pruning, logger/UART buffer changes, GNSS parser changes, and flight mode changes out of this same-behavior pass because their contracts need separate measurement or physical evidence.
