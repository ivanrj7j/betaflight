# Phase 2 Debug-Session Cleanup Audit Log (`d437b0643..d7168bab8`)

- **Log ID**: `Audit-Phase2-Cleanup-2026-12-04` (`Code Audit Node 17`)
- **Date / Timestamp**: `2026-12-04 18:01 IST`
- **Active Branch / Commit Window**: `rebuild-after` @ `d7168bab8` (`d437b0643..06a8ff354`: `23` files, `+2429 / -126`; `06a8ff354..d7168bab8`: `44` files, `+3668 / -711`; **zero code edited**)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 (`RV32I` + `Zicsr`, `100 MHz` APB, `242K` SRAM ceiling `0x00202000..0x0023E7FF`)
- **Related Knowledgebase Nodes**: [`17_PHASE2_DEBUG_CLEANUP_AUDIT.md`](../../knowledgebase/code_audit/17_PHASE2_DEBUG_CLEANUP_AUDIT.md), [`16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`](../../knowledgebase/code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md), [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](../../knowledgebase/code_audit/12_REBUILD_AFTER_POST_DEBUG_AUDIT.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Erratum 20`)
- **Previous Development / Audit Log**: [`audit_phase1_memory_management.md`](audit_phase1_memory_management.md)

---

## 1. High-Level Executive Overview

Following Phase 1's memory management audit ([`audit_phase1_memory_management.md`](audit_phase1_memory_management.md)), this Phase 2 read-only audit inventoried every temporary probe file, upstream core hook, assembly duplicate, coupled unit test, build-flag default, and tracked bytecode/doc leftover introduced during the Nov 28 Configurator debug session (`d437b0643..06a8ff354`) and Dec 3 motor/`H19` debug session (`06a8ff354..d7168bab8`).

The audit identified **`3,183` standalone removable lines + `~375` cross-cut hook lines (`~3,558` lines total) + `1` committed `26,893 B` `.pyc` binary**, plus two non-trivial cleanup hazards:
1. Commit `97685a1af` deleted the `#if defined(UNIT_TEST) readSchedulerLocals(...)` call in [`scheduler.c#L848`](../../src/main/scheduler/scheduler.c#L848), breaking upstream [`scheduler_unittest.cc`](../../src/test/unit/scheduler_unittest.cc#L326-L466) and Clang `-Werror` (`src/test/Makefile:1655`).
2. **4 ARIES unit tests** directly assert temporary `.L_probe_*` assembly labels, `gProbeFastArmed`, or orphaned [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c), requiring decoupled updates prior to deleting temporary probe files.

---

## 2. Test-Coupling & Verification Gap Rationales

| Audited Coupling / Regression | Condition Under Audit | Expected Isolation vs. Current Defect | Consequence During Cleanup / CI |
|---|---|---|---|
| **Upstream `scheduler.c` `readSchedulerLocals()`** | `#if defined(UNIT_TEST)` block replaced with `#if !defined(UNIT_TEST)` at [`scheduler.c#L848`](../../src/main/scheduler/scheduler.c#L848). | `readSchedulerLocals()` ([`#L499-L503`](../../src/main/scheduler/scheduler.c#L499-L503)) must stay wired under `UNIT_TEST`. | Uncalled `static` function fails Clang `-Werror` (`src/test/Makefile#L1655`) and `unittest_scheduler_selectedTask` remains `NULL` across tests. |
| **Hard-Grep Coupling in `aries_startup_unittest`** | [`aries_startup_unittest.cc#L351-L381`](../../src/test/unit/aries_startup_unittest.cc#L351-L381) searches `startup.S` for `.L_probe_restore_fence:`. | Test `fence; 4x nop; mret` strictly on release `trap_entry` without requiring temporary debug labels. | Removing duplicate lines `274–314` in `startup.S` immediately fails `ASSERT_NE(probeRestoreFence, nullptr)`. |
| **Hard-Grep Coupling in `aries_silicon_runtime_edge`** | [`aries_silicon_runtime_edge_unittest.cc#L216-L241`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc#L216-L241) asserts `.L_probe_skip_mepc:` + `#else`. | Validate single unified release `trap_entry` async `MPIE` repair without assuming `#else` probe branches. | Stripping `#if ARIES_PROBE_DEBUG` from `startup.S` fails `ASSERT_NE(probeSkip, nullptr)`. |
| **Hard-Grep Coupling in `aries_uart_rx` & `aries_target_config`** | [`aries_uart_rx_unittest.cc#L1156-L1175`](../../src/test/unit/aries_uart_rx_unittest.cc#L1156-L1175) asserts `gProbeFastArmed`; [`aries_target_config_unittest.cc#L356-L371`](../../src/test/unit/aries_target_config_unittest.cc#L356-L371) opens `bootstrap_diag.c`. | Gate probe-only source greps behind existence/deprecation or drop upon Step D5 removal. | Deleting `aries_probe` / `bootstrap_diag.c` or stripping `serial_uart_aries.c` fails both unit suites. |
| **Default `ARIES_DEV_LOGGING ?= 1` vs `aries_cli_entry`** | [`ARIES.mk#L59`](../../src/platform/ARIES/mk/ARIES.mk#L59) sets `ARIES_DEV_LOGGING ?= 1` while [`aries_cli_entry_unittest.cc#L351-L352`](../../src/test/unit/aries_cli_entry_unittest.cc#L351-L352) fails if `ARIES_DEV_LOGGING == 1`. | Production builds default `ARIES_DEV_LOGGING ?= 0` (pass `=1` manually for bench CLI), silencing `THEJAS_LOG` and disabling `USE_IMMEDIATE_CLI`. | Default build leaks ASCII banners onto MSP UART0 and enters CLI on spurious `\r`/`\n` bytes. |

---

## 3. Code & Repository Bloat Audit Rationales

1. **Per-File Line & Feature Separation Analysis:**
   - **Standalone files (`3,183` lines):** [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`1,574`), [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h) (`114`), and unbuilt [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c) (`1,495`). Confirmed [`timer_def.h`](../../src/platform/ARIES/timer_def.h) (`12` lines) is genuinely included by [`timer.h#L37`](../../src/main/drivers/timer.h#L37) and must be retained.
   - **Upstream `src/main/` instrumentation (`94` lines):** [`scheduler.c`](../../src/main/scheduler/scheduler.c) (`12`), [`msp_serial.c`](../../src/main/msp/msp_serial.c) (`37`), [`tasks.c`](../../src/main/fc/tasks.c) (`26`), [`cli.c`](../../src/main/cli/cli.c) (`10`), [`serial.c`](../../src/main/io/serial.c) (`9`). Separated [`tasks.c#L158-L166`](../../src/main/fc/tasks.c#L158-L166) / [`mixer.c#L98-L136`](../../src/main/flight/mixer.c#L98-L136) (`writeDisarmedMotors()`, backed by `6` real safety tests in [`aries_fc_flight_safety_unittest.cc#L460-L665`](../../src/test/unit/aries_fc_flight_safety_unittest.cc#L460-L665)) from line `162` probe call.
   - **Platform hooks & duplicates (`~281` lines):** [`startup.S`](../../src/platform/ARIES/startup.S) (`~82` probe lines including 41-line duplicate `.L_probe_restore_fence:` at lines `274–314`), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) (`117` lines including widened 4-arg `uartIngestRxByte` at lines `294–316`), [`system.c`](../../src/platform/ARIES/system.c) (`55` lines + [`#L440-L458`](../../src/platform/ARIES/system.c#L440-L458) `ARIES_DEV_LOGGING` prints), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) (`22` lines + [`#L172-L173`](../../src/platform/ARIES/pwm_motor_aries.c#L172-L173) `THEJAS_LOG`), and [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk) (`5` probe lines + duplicate `-DARIES_PROBE_DEBUG` at lines `63` & `71`).
2. **Tracked Non-Source Artifacts & Scripts:**
   - Verified `scripts/com9_betaflight_proxy.py` (`975` lines) and `tempfiles/com9_betaflight_proxy.py` produce `0` diff lines under `diff -u`, while `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`) is tracked in git and [`Flash_GUIDE.md#L64`](../../Flash_GUIDE.md#L64) links to gitignored `tempfiles/com9_betaflight_proxy.py`. Both [`AGENT.md`](../../AGENT.md) (tracked) and `AGENTS.md` (gitignored per [`.gitignore#L66`](../../.gitignore#L66)) reside at repo root.

---

## 4. Expected vs. Actual Audit Outputs

| Check / Command | Expected Result (Clean Codebase) | Actual Observed Output (`d7168bab8`) | Finding |
|---|---|---|---|
| `wc -l src/platform/ARIES/{aries_probe.c,include/platform/aries_probe.h,bootstrap_diag.c}` | `0` temporary files in source tree | `1,574 + 114 + 1,495 = 3,183` lines (`141,141 B` disk source; `+16,024 B` `.bin` when probe enabled) | **Standalone Removal Target** |
| Python line scan of `ARIES_PROBE_DEBUG` / `ariesProbe` across `10` active files | `0` cross-cut hooks in `src/main/` & clean drivers | `cli.c` (`10`), `tasks.c` (`26`), `serial.c` (`9`), `msp_serial.c` (`37`), `scheduler.c` (`12`), `startup.S` (`~82`), `system.c` (`55`), `serial_uart_aries.c` (`117`), `pwm_motor_aries.c` (`22`), `ARIES.mk` (`5`, dual `-DARIES_PROBE_DEBUG`) | **~375 Hook Lines + 41-line `.S` Duplication** |
| `grep -rn "readSchedulerLocals\|unittest_scheduler" src/` | Called in `scheduler.c` under `UNIT_TEST` | Defined at `scheduler.c:499`, `0` call sites (`deleted in 97685a1af`), asserted `26` times in `scheduler_unittest.cc` | **Broken Upstream Test** |
| `git ls-files \| grep __pycache__` & `diff -u scripts/ tempfiles/` | Zero committed `.pyc` bytecode; clean script links | `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`) committed; `tempfiles/` proxy identical; `Flash_GUIDE.md:64` references gitignored `tempfiles/` | **Tracked Bytecode & Broken Guide Link** |
| `grep -rn "aries_probe\|bootstrap_diag\|.L_probe" src/test/` | Unit tests independent of temporary debug labels | 4 test suites (`aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`) + `aries_elf_invariants` exemption (`labRunTimer1Case`) | **Test Decoupling Required Before Strip** |

---

## 5. 10-Point Code Hygiene & Cleanup Readiness Snapshot (`d7168bab8`)

| # | Hygiene Invariant | Status | Notes |
| :---: | :--- | :--- | :--- |
| 1 | Zero upstream `src/main/` debug leaks | **FAIL (`94` lines)** | `cli.c`, `tasks.c`, `serial.c`, `msp_serial.c`, `scheduler.c` all carry `aries_probe.h` includes/hooks. |
| 2 | Upstream unit test integrity (`scheduler_unittest`) | **FAIL** | `readSchedulerLocals()` call deleted in `scheduler.c:848`. |
| 3 | Standalone temporary probe removal (`Step D5`) | **PENDING (`3,183` lines)** | `aries_probe.{c,h}` + `bootstrap_diag.c` still in tree and `aries_probe.c` still in `ARIES.mk`. |
| 4 | Platform assembly/driver single-path parity | **FAIL (`startup.S` & `serial_uart_aries.c`)** | Duplicate `.L_probe_restore_fence:` (`41` lines), divergent `probeTrapMode`, widened 4-arg `uartIngestRxByte()`. |
| 5 | Clean build flags (no duplicate `-D` / production log default) | **FAIL (`ARIES.mk`)** | `-DARIES_PROBE_DEBUG` emitted twice (`L63`, `L71`); `ARIES_DEV_LOGGING ?= 1` breaks `aries_cli_entry_unittest`. |
| 6 | Unit test decoupling from probe scaffolding | **FAIL (`4` suites + `ELF` script)** | Must update `aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`, `aries_elf_invariants`. |
| 7 | Zero committed `.pyc` / binary build clutter | **FAIL (`26,893 B` `.pyc`)** | `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` tracked; `.gitignore` misses `__pycache__/`/`*.pyc`. |
| 8 | Documentation link portability | **FAIL (`Flash_GUIDE.md:64`)** | Links to gitignored `tempfiles/com9_betaflight_proxy.py`. |
| 9 | Retention of genuine motor bring-up fix | **PASS** | `writeDisarmedMotors()` (`mixer.c`, `tasks.c`) isolated cleanly & covered by `aries_fc_flight_safety_unittest.cc`. |
| 10 | Required platform header retained | **PASS** | [`timer_def.h`](../../src/platform/ARIES/timer_def.h) verified active dependency of [`timer.h#L37`](../../src/main/drivers/timer.h#L37). |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

| Audited Cleanup Dimension | Score (0–10) | Rationale |
| :--- | :---: | :--- |
| **Gating Runtime Overhead (`ARIES_PROBE_DEBUG ?= 0`)** | **8.0 / 10** | Production binary size stayed lean (`197,280 B`), though duplicate `-DARIES_PROBE_DEBUG` and unconditional `aries_probe.c` compilation in `ARIES.mk` still add build clutter. |
| **Debug Marker Consistency & `src/main/` Isolation** | **2.5 / 10** | Untracked breadcrumbs outside `// [HARDWARE-DEBUG-PROBE]` markers and accidental deletion of `readSchedulerLocals()` turned cleanup from a clean diff revert into a careful manual strip. |
| **Test Suite Independence from Probe Artifacts** | **3.0 / 10** | Embedding assertions for `.L_probe_restore_fence:`, `.L_probe_skip_mepc:`, `gProbeFastArmed`, and `bootstrap_diag.c` inside 4 permanent unit suites blocks naive file deletion. |
| **Repository & Script Hygiene** | **4.0 / 10** | Clean helper proxy enhancements (`scripts/com9_betaflight_proxy.py`), yet `26,893 B` `.pyc` bytecode got committed and `Flash_GUIDE.md` references gitignored `tempfiles/`. |
| **Clean Audit Traceability (`Phase 2`)** | **9.5 / 10** | Exact line counts, coupled test checks, and false-positive filtering (`timer_def.h`, `writeDisarmedMotors()`) give a zero-risk execution order for cleanup. |

### 3-Part Critique
- **What Went Wrong Previously:** Rapid hypothesis iterations during Dec 3 debugging omitted `[HARDWARE-DEBUG-PROBE]` wrappers on several `src/main/` / `pwm_motor_aries.c` hooks, erased `readSchedulerLocals()` inside `scheduler.c:848`, duplicated 41 lines in `startup.S`, committed a `.pyc` binary, and locked 4 unit tests onto temporary probe symbols.
- **What Could Have Been Done Better:** Keeping all probe tests in a separate transient suite (or guarding source-text greps cleanly), running `git rm --cached` on `__pycache__`, and verifying `scheduler_unittest` after editing `scheduler.c` would have eliminated every regression before branch wrap-up.
- **What Were the Good / Brilliant Parts:** Preserving the clean `06a8ff354` checkpoint on `rebuild`, cleanly factoring `syncDisarmedMotors()` / `writeDisarmedMotors()`, and documenting `(Temporary entire file - delete at Step D5 cleanup)` right in headers made Phase 2 discovery unambiguous.
