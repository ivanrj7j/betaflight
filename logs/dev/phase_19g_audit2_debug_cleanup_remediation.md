# Phase 19G: Audit 2 Remediation — Debug-Probe Removal, Hook Stripping, Test Decoupling & Production Build Hygiene

## 1. Header & Traceability

- **Phase / Track:** Phase 19G — Audit 2 Debug-Session Cleanup & Bloat Remediation
- **Date / Timestamp:** 2026-12-04T18:43:21+05:30
- **Git Branch & Base Commit:** `rebuild-after` (base `69bfc63f7`, preceding commit `d7168bab8`)
- **Target Silicon:** C-DAC ARIES v3.0 — VEGA ET1031 (`THEJAS32`, `-march=rv32i_zicsr -mstrict-align` soft-float @ 100 MHz, in-SRAM execution `0x00202000..0x0023E7FF`)
- **Source Audit & Companion Specs:**
  - Read-Only Audit Report: [`knowledgebase/code_audit/17_PHASE2_DEBUG_CLEANUP_AUDIT.md`](../../knowledgebase/code_audit/17_PHASE2_DEBUG_CLEANUP_AUDIT.md)
  - Companion Audit Log: [`logs/dev/audit_phase2_debug_cleanup.md`](audit_phase2_debug_cleanup.md)
  - Prior Audit 1 Remediation Log: [`logs/dev/phase_19f_audit1_memory_atomics_remediation.md`](phase_19f_audit1_memory_atomics_remediation.md)
  - Errata Register: [`knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Erratum 20`)
  - Index & Graph: [`knowledgebase/INDEX.md`](../../knowledgebase/INDEX.md), [`knowledgebase/PORTING_KNOWLEDGE_GRAPH.md`](../../knowledgebase/PORTING_KNOWLEDGE_GRAPH.md)

---

## 2. High-Level Executive Overview

Audit 2 (`17_PHASE2_DEBUG_CLEANUP_AUDIT.md`) audited temporary instrumentation introduced across the Nov 28 and Dec 3 silicon debugging sessions (`d437b0643..d7168bab8`), identifying **`3,183` standalone removable lines**, **`~375` cross-cut hook lines across `10` active files**, **`4` coupled C++ test suites + `1` Python ELF exemption**, **`scheduler.c` `readSchedulerLocals()` loss**, **default `ARIES_DEV_LOGGING ?= 1`**, **`26,893 B` tracked `.pyc` bytecode**, and **a gitignored `tempfiles/` link in `Flash_GUIDE.md`**.

Following Audit 1's restoration of `readSchedulerLocals()` in `scheduler.c:848`, Phase 19G completed all remaining Audit 2 cleanup items via strict 5-step TDD:
1. Decoupled all **5** test targets (`aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`, `aries_elf_invariants`) from temporary probe labels/files and wrote clean-state assertions first (confirmed RED prior to cleanup edits).
2. Stripped all `ARIES_PROBE_DEBUG` / `aries_probe` / `ariesProbe*` / `gProbe*` hooks from `5` `src/main/` files (`cli.c`, `fc/tasks.c`, `io/serial.c`, `msp/msp_serial.c`, `scheduler/scheduler.c`) and `5` platform/build files (`startup.S`, `system.c`, `serial_uart_aries.c`, `pwm_motor_aries.c`, `ARIES.mk`), deleting the 41-line duplicate `.L_probe_restore_fence:` epilogue in `startup.S` and restoring the 2-argument `uartIngestRxByte(uartPort_t *s, uint8_t rxChar)` helper.
3. Deleted standalone temporary files (`aries_probe.c`, `aries_probe.h`, `bootstrap_diag.c`) while retaining required dependencies (`timer_def.h` for `timer.h:37`, and `writeDisarmedMotors()` / `syncDisarmedMotors()` in `tasks.c` / `mixer.c`).
4. Flipped production build default to `ARIES_DEV_LOGGING ?= 0` in `ARIES.mk`, added `__pycache__/` and `*.pyc` to `.gitignore`, deleted `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`), and fixed `Flash_GUIDE.md:64` to reference `scripts/com9_betaflight_proxy.py`.

All **32 host unit suites**, **10/10 ELF invariants**, and **10/10 build audits** pass cleanly on the pruned `194,788 B` `.bin` (`227,756 B` total SRAM, `20,052 B` headroom below `0x0023E800`, `0` RVC).

---

## 3. Unit Test Design Rationales (Living Documentation)

Every cleanup invariant was authored first as a RED test and verified failing before touching source/build files:

| Test File | Updated / Authored Test | Condition Under Test & AAA Layout | Real-World Flight & Silicon Failure Consequence Prevented |
| :--- | :--- | :--- | :--- |
| [`src/test/unit/aries_startup_unittest.cc`](../../src/test/unit/aries_startup_unittest.cc) | `Test_StartupS_ReleaseEpilogueHasFenceAnd4NopsBeforeMret` | Arranged `startup.S` source text; Asserted single unified `trap_entry:` -> `.L_rel_restore:` -> `addi sp, sp, 128` -> `fence` -> `>= 4x nop` -> `mret`, plus **absence** of `.L_probe_restore_fence:` and `ARIES_PROBE_DEBUG`. | Eliminates diverged trap epilogues and guarantees `Erratum 14/15` `fence; 4x nop; mret` barrier remains intact without duplicate assembly blocks. |
| [`src/test/unit/aries_silicon_runtime_edge_unittest.cc`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc) | `Runtime08_AsyncTrapEntryRepairsClearedMpie_AndPreservesSyncExceptionPath` | Inspected `startup.S` after `jal handle_trap`; Asserted unified async IRQ (`mcause < 0`) `MPIE` repair (`0x80`/`0x1880`), sync `csrw mepc, a0`, and **absence** of `.L_probe_skip_mepc:`, `probeTrapMode`, and `ARIES_PROBE_DEBUG`. | Prevents regression to diverged `probeTrapMode` conditional branches while keeping single-path `MPIE=0` hardware trap latch repair verified. |
| [`src/test/unit/aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc) | `Test_UARTRX_PollRxAndPlatformPollRx_NestedTrapSafeAndCleanSignature` | Checked [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) for **absence** of `aries_probe.h`, `gProbeFastArmed`, `ariesProbe`, and presence of 2-arg `static inline void uartIngestRxByte(uartPort_t *s, uint8_t rxChar)`, then exercised live `thejas32_uart_poll_rx()` + `uartPlatformPollRx()`. | Removes spurious probe globals/args from time-critical `420 kbaud` CRSF & `UART0` MSP RX paths without dropping frame ingestion coverage. |
| [`src/test/unit/aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc) | `Test_Audit2Cleanup_NoTemporaryProbeFilesHooksBytecodeOrStaleGuideLinks` | Audited disk existence + full-file scans across all 10 source files (`cli.c`, `tasks.c`, `serial.c`, `msp_serial.c`, `scheduler.c`, `startup.S`, `system.c`, `serial_uart_aries.c`, `pwm_motor_aries.c`, `ARIES.mk`), retention of `timer_def.h` and `writeDisarmedMotors()`, `ARIES_DEV_LOGGING ?= 0`, `.gitignore` (`__pycache__/`, `*.pyc`), absence of `.pyc`, and clean `Flash_GUIDE.md` link. | Blocks accidental reintroduction of temporary debug probes, boot ASCII banner leakage into Configurator MSP connects (`ARIES_DEV_LOGGING ?= 1`), tracked `.pyc` artifacts, or over-pruning motor bring-up helpers. |
| [`src/test/unit/aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py) | Updated `test_06` + `test_10_no_temporary_probe_symbols_in_elf_or_map` | Removed `<labRunTimer1Case>` exemption in `test_06` and asserted `aries_probe`, `gProbe`, `probeTrap`, and `labRunTimer1Case` are completely absent from `betaflight_ARIESV3.map`. | Link-level guarantee that no probe symbols or `csrc mstatus` exemptions ever ship in release firmware. |

---

## 4. Code Implementation Rationales

1. **Upstream `src/main/` Restoration (`5` files):**
   - Stripped all `#if defined(ARIES_PROBE_DEBUG)` blocks and `#include "platform/aries_probe.h"` directives from [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`fc/tasks.c`](../../src/main/fc/tasks.c), [`cli.c`](../../src/main/cli/cli.c), and [`io/serial.c`](../../src/main/io/serial.c).
   - Preserved `writeDisarmedMotors()` in `tasks.c` and [`mixer.c`](../../src/main/flight/mixer.c), keeping IMU-less Betaflight Configurator motor-slider operation functional and covered by `aries_fc_flight_safety_unittest.cc`.
2. **Platform Assembly & Driver Consolidation (`startup.S`, `system.c`, `serial_uart_aries.c`, `pwm_motor_aries.c`):**
   - Collapsed [`startup.S`](../../src/platform/ARIES/startup.S) `trap_entry` epilogue to the single verified release path (sync `csrw mepc, a0` + `mstatus = 0x1800`; async IRQ `MPIE` `0x80`/`0x1880` repair -> `.L_rel_restore:` -> `LREG` -> `addi sp, sp, 128; fence; 4x nop; mret; nop`), removing `-84` probe lines including `.L_probe_restore_fence:`.
   - Removed all `aries_probe.h`, `lastUs`/`lastMs`, `gProbeInTrap`, `ariesProbeCheckMieInline`, `ariesProbeRecordTrap`, `ariesProbeDumpReport`, and `ariesProbeRunSiliconLab` instrumentation from [`system.c`](../../src/platform/ARIES/system.c).
   - Removed all `ariesProbe*` / `gProbeFastArmed` / `probeUart*` globals from [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) and restored `static inline void uartIngestRxByte(uartPort_t *s, uint8_t rxChar)` (`-127` lines).
   - Removed all `ariesProbeRecordPwmEvent` / `ariesProbeBreadcrumb` hooks from [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) (`-23` lines).
3. **Standalone File Deletion & Build Flag Cleanup ([`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk)):**
   - Deleted [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`1,574` lines), `aries_probe.h` (`114` lines), and orphaned `bootstrap_diag.c` (`1,495` lines); retained [`timer_def.h`](../../src/platform/ARIES/timer_def.h).
   - Removed `ARIES/aries_probe.c` from `MCU_COMMON_SRC`, removed duplicate `-DARIES_PROBE_DEBUG=$(ARIES_PROBE_DEBUG)` from `ARCH_FLAGS` and `DEVICE_FLAGS`, and set `ARIES_DEV_LOGGING ?= 0` so default release builds omit boot ASCII UART banners (matching `aries_cli_entry_unittest.cc`).
4. **Repository Hygiene ([`.gitignore`](../../.gitignore), [`Flash_GUIDE.md`](../../Flash_GUIDE.md)):**
   - Deleted `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`), added `__pycache__/` and `*.pyc` to `.gitignore`, and updated `Flash_GUIDE.md:64` to link exclusively to tracked [`scripts/com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py).

---

## 5. Expected vs. Actual Outputs

| Verification Check | Command | Expected Output | Actual Captured Output | Variance / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **TDD Step 1 RED Run** | `make -C src/test -k -j4 test_aries_startup_unittest test_aries_silicon_runtime_edge_unittest test_aries_uart_rx_unittest test_aries_target_config_unittest` + `aries_elf_invariants_unittest.py -v` | All `5` targets fail RED on residual probe artifacts. | **5/5 EXPECTED RED FAILURES** (caught `.L_probe_*`, `gProbeFastArmed`, `aries_probe.{c,h}`, `bootstrap_diag.c`, `ARIES_DEV_LOGGING ?= 1`, `.pyc`, `Flash_GUIDE.md`, and `aries_probe` in `.map`). | Zero skipped checks. |
| **All 32 Host Unit Suites (Post-Cleanup)** | `make -C src/test -j4 test_aries_* test_scheduler_unittest` | **32/32 PASS** (`0` failures). | **32/32 SUITES PASSED** (`aries_startup`: 9, `aries_silicon_runtime_edge`: 12, `aries_uart_rx`: 24, `aries_target_config`: 12, `scheduler_unittest`: 12, plus all other 27 ARIES suites — `0` failures). | Clean GREEN conversion across every suite. |
| **RISC-V Target Cross-Compile** | `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4` | Clean compile without `aries_probe.c` or `ARIES_DEV_LOGGING=1` strings. | **PASS (`0` errors):** `text = 194,212 B`, `data = 576 B`, `bss = 32,968 B`, `dec = 227,756 B` (`0x379ac`), `.bin = 194,788 B`. | `-424 B` `.bin`/`.text`+.rodata reduction vs Audit 1 (`195,212 B` -> `194,788 B`); SHA-256 `50ce0087...` staged to `tempfiles/betaflight_ARIESV3.bin`. |
| **ELF Invariants Audit (`Python`)** | `python3 src/test/unit/aries_elf_invariants_unittest.py -v` | **10/10 OK** (`0` skipped, `0` failed). | **Ran 10 tests in 0.624s — OK** (`test_01`..`test_10` all `ok`). | Confirms zero `aries_probe`/`gProbe*`/`probeTrap*` symbols and strict `H19` compliance without exemptions. |
| **10-Point Build Verify Audit** | `./src/test/unit/aries/build_verify.sh` | **10/10 PASS**. | **10/10 PASS** (`rebuild-after`, `227,756 / 247,808 B`, headroom `20,052 B`, `0x00202000`, `0` RVC, `0` double float, `0x00202140` 64B-aligned, `PG = 1,092 B`, `_end = 0x002399b0 <= 0x0023E7FF`, `.bin = 194,788 B`). | Net diff vs `69bfc63f7`: `16 files changed, +14 / -3,583 lines`. |

---

## 6. 10-Point Silicon Invariant Audit Results

| Audit # | Invariant Check | Verified Result | Status |
| :---: | :--- | :--- | :---: |
| **1** | Active Git Branch | `rebuild-after` (base `69bfc63f7`) | **PASS** |
| **2** | Target ELF Presence & Integrity | `obj/main/betaflight_ARIESV3.elf` (`338,576 B`) | **PASS** |
| **3** | Total Binary Footprint (`<= 242 KB` = `247,808 B`) | `227,756 B` (Headroom: `20,052 B`) | **PASS** |
| **4** | In-SRAM Execution Origin | `_start = 0x00202000` (No external XIP) | **PASS** |
| **5** | Strictly 0 Compressed Opcodes (RV32IM / no 'C' ext) | `riscv32-esp-elf-objdump -d` 16-bit opcode grep `= 0` | **PASS** |
| **6** | Soft-Float Discipline (0 double-precision helpers) | `0` `__df*` / double float helpers | **PASS** |
| **7** | `trap_entry` 64-Byte Alignment (`mtvec`) | `0x00202140` (`0x202140 % 64 == 0`) | **PASS** |
| **8** | Parameter Group Registry Bounds (`CONFIG_IN_RAM`, `8192 B`) | `.pg_registry = 1,092 B`, `eepromData = 8,192 B` bounded | **PASS** |
| **9** | Upper SRAM Ceiling + `.noinit`/Stack Guard Band | `_enoinit = 0x00237988`, `_sstack = 0x002379b0` (`+40 B` / `0x28`), `_end = 0x002399b0 <= 0x0023E7FF` | **PASS** |
| **10** | Clean Release `.bin` & No Probe Symbols | `tempfiles/betaflight_ARIESV3.bin` (`194,788 B`), `10/10` ELF tests OK | **PASS** |

*(Note: `_enoinit` `0x00237988` to `_sstack` `0x002379b0` is `0x28 = 40 B` after section alignment padding above the `32 B` guard floor.)*

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Remediation Choice | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **Decouple all 5 test targets & convert them to anti-probe guards (TDD Step 1)** | **10/10** | Prevented breaking existing silicon tests during deletion while turning those same suites into permanent CI sentinels against future debug-probe leakage. |
| **Strip all `~375` hook lines + 41-line `startup.S` duplicate while preserving `writeDisarmedMotors()` & `timer_def.h`** | **10/10** | Reclaimed `3,583` source lines across 16 files with zero collateral feature loss for Configurator motor-tab operation or timer driver builds. |
| **Restore 2-argument `uartIngestRxByte(s, rxChar)`** | **9/10** | Eliminated three dummy `(void)` silencers and debug globals from the hot UART RX path. |
| **Flip `ARIES_DEV_LOGGING ?= 0` default (keeping `=1` opt-in override)** | **9/10** | Eliminates MSP serial contamination on release Configurator connects while letting engineers pass `ARIES_DEV_LOGGING=1` during bench sessions. |
| **Untrack `.pyc`, add `__pycache__/` + `*.pyc` to `.gitignore`, and fix `Flash_GUIDE.md`** | **10/10** | Eliminates stale `26,893 B` Python bytecode in git and ensures documented tooling links point strictly to tracked scripts. |

### Deep-Dive Critique

#### What Went Wrong Previously
- Temporary debug instrumentation (`3,583` lines) leaked across 10 active source files and 4 permanent test suites, duplicating 41 lines in `startup.S`, leaving `ARIES_DEV_LOGGING ?= 1` on by default, and committing `26,893 B` of `__pycache__` bytecode.

#### What Could Have Been Done Better
- `git rm` inside `.git` was read-only in the host sandbox, so `rm -f` cleanly deleted the working-tree files (`D` status shown in `git status -s` ready for commit).

#### What Were the Brilliant Parts
- Following the strict Step 1–5 sequence isolated what belonged to permanent motor/timer functionality (`writeDisarmedMotors()`, `timer_def.h`) from transient silicon debugging, yielding a cleaner, smaller (`194,788 B`), zero-probe firmware image with `20,052 B` SRAM headroom.
