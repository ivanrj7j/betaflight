# Code Audit Node 17: Phase 2 Read-Only Debug-Session Cleanup & Bloat Audit (`d437b0643..d7168bab8`)

## 1. Executive Summary & File Traceability
- **Audit Mode:** Strictly read-only debug-session cleanup, dead-code, test-coupling, and tracked-artifact audit (zero source or build files modified).
- **Audit Scope:** Both hardware debug sessions on `rebuild` and `rebuild-after` across `d437b0643..06a8ff354` (`23` files, `+2429 / -126`) and `06a8ff354..d7168bab8` (`44` files, `+3668 / -711`).
- **Primary Audited Files:**
  - Standalone Probe & Orphaned Harnesses: [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`1,574` lines, `64,930 B`), [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h) (`114` lines), [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c) (`1,495` lines, `76,211 B`)
  - Upstream `src/main/` Debug Leaks (`5` files): [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`tasks.c`](../../src/main/fc/tasks.c), [`cli.c`](../../src/main/cli/cli.c), [`serial.c` (io)](../../src/main/io/serial.c), plus kept no-IMU motor helper [`mixer.c`](../../src/main/flight/mixer.c) / [`mixer.h`](../../src/main/flight/mixer.h)
  - Platform Code & Flags (`5` files): [`startup.S`](../../src/platform/ARIES/startup.S), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`system.c`](../../src/platform/ARIES/system.c), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c), [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`platform.h`](../../src/platform/ARIES/include/platform/platform.h)
  - Coupled Unit Tests & Scripts: [`aries_startup_unittest.cc`](../../src/test/unit/aries_startup_unittest.cc), [`aries_silicon_runtime_edge_unittest.cc`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc), [`aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc), [`aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc), [`aries_cli_entry_unittest.cc`](../../src/test/unit/aries_cli_entry_unittest.cc), [`aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py), [`scheduler_unittest.cc`](../../src/test/unit/scheduler_unittest.cc), [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh), [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py), [`Flash_GUIDE.md`](../../Flash_GUIDE.md), [`.gitignore`](../../.gitignore)
- **Companion Log & Predecessor Audits:**
  - Dedicated Audit Log: [`logs/dev/audit_phase2_debug_cleanup.md`](../../logs/dev/audit_phase2_debug_cleanup.md)
  - Predecessor Nodes: [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](12_REBUILD_AFTER_POST_DEBUG_AUDIT.md) (`A12`, Nov 28 baseline `-2,969` lines), [`16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`](16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md) (`A16`), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Erratum 20`)
- **Domain Status (`2026-12-04`):** **`3,183` standalone lines + `~375` cross-cut hook lines (`~3,558` removable lines total) + `1` tracked `.pyc` (`26,893 B`)** inventoried across `10` active source files, `4` coupled unit test suites, and an active `scheduler.c` upstream test regression (`readSchedulerLocals()` orphaned).

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Debug Artifact / Decision Audited | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **Gating Probe Bloat Under `ARIES_PROBE_DEBUG ?= 0`** | **8.0 / 10** | Wrapping `gProbe`, Boot Silicon Lab, and `MAIN_FREEZE` behind `ARIES_PROBE_DEBUG ?= 0` kept production `betaflight_ARIESV3.bin` compact (`197,280 B` vs `213,304 B`, `-16,024 B`). Penalized for still compiling empty `aries_probe.c` in `MCU_COMMON_SRC` and defining `-DARIES_PROBE_DEBUG` twice in `ARIES.mk`. |
| **Dec 3 Debug-Hook Discipline Across Upstream `src/main/`** | **2.5 / 10** | Nov 28 hooks mostly carried `// [HARDWARE-DEBUG-PROBE]` fences, whereas Dec 3 commits (`efffeaa09`, `97685a1af`) added untagged breadcrumbs in `tasks.c`, `serial.c`, `msp_serial.c`, and `scheduler.c`, AND deleted `#if defined(UNIT_TEST) readSchedulerLocals(...)` in `scheduler.c:848`—breaking upstream `scheduler_unittest` under Clang `-Werror` (`src/test/Makefile:1655`). |
| **Assembly Epilogue Hygiene (`startup.S`)** | **3.5 / 10** | `.L_probe_restore_fence:` (`startup.S:274-314`) duplicates 41 lines verbatim after `lines 232-272` already gained `fence; 4x nop; mret; nop`, while `ARIES_PROBE_DEBUG > 0` branches diverge on `MPIE=0` repair (`probeTrapMode & 8`) vs unconditional release repair. |
| **Test Decoupling & Step D5 Cleanup Readiness** | **3.0 / 10** | Four unit test files (`aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`) directly grep temporary `.L_probe_restore_fence:`, `.L_probe_skip_mepc:`, `gProbeFastArmed`, and orphaned `bootstrap_diag.c`, creating hidden CI traps during Step D5 removal. |
| **Flight Feature Isolation (`writeDisarmedMotors()` vs `ARIES_DEV_LOGGING ?= 1`)** | **5.5 / 10** | Separating `syncDisarmedMotors()` / `writeDisarmedMotors()` (`mixer.c`, `tasks.c`) for IMU-less Configurator motor testing was cleanly tested (`6` cases in `aries_fc_flight_safety_unittest.cc`), unlike leaving `ARIES_DEV_LOGGING ?= 1` default in `ARIES.mk` (which fails `aries_cli_entry_unittest` & `aries_target_config_unittest`). |
| **Repo & Script Hygiene (`__pycache__`, `Flash_GUIDE.md`)** | **4.0 / 10** | `scripts/com9_betaflight_proxy.py` is identical to `tempfiles/com9_betaflight_proxy.py` and clean in source, but `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`) is committed in git without `.gitignore` rules, and `Flash_GUIDE.md` links to gitignored `tempfiles/`. |

---

## 3. Deep-Dive Critique

### What Went Wrong

#### Cleanup-1 (Upstream Regression): `scheduler.c` Deleted `readSchedulerLocals()` Call
- **Evidence ([`scheduler.c#L499-L503`](../../src/main/scheduler/scheduler.c#L499-L503), [`scheduler.c#L848`](../../src/main/scheduler/scheduler.c#L848), [`scheduler_unittest.cc#L326-L466`](../../src/test/unit/scheduler_unittest.cc#L326-L466), [`src/test/Makefile#L1655`](../../src/test/Makefile#L1655)):** Commit `97685a1af` replaced `#if defined(UNIT_TEST) readSchedulerLocals(selectedTask, selectedTaskDynamicPriority); UNUSED(taskExecutionTimeUs); #else` with `#if !defined(UNIT_TEST)`. `static void readSchedulerLocals(...)` now has zero callers (`-Werror=unused-function` failure under Clang) and `unittest_scheduler_selectedTask` is never populated for upstream scheduler assertions.

#### Cleanup-2 (Test Coupling Trap): 4 Unit Tests Lock Temporary Probe Symbols/Files in Tree
- Deleting temporary files blindly will fail the host suite:
  1. [`aries_startup_unittest.cc#L351-L381`](../../src/test/unit/aries_startup_unittest.cc#L351-L381): asserts `.L_probe_restore_fence:` exists inside [`startup.S`](../../src/platform/ARIES/startup.S#L274-L314).
  2. [`aries_silicon_runtime_edge_unittest.cc#L216-L241`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc#L216-L241): asserts `.L_probe_skip_mepc:` + `#else` exist inside [`startup.S`](../../src/platform/ARIES/startup.S#L194-L213).
  3. [`aries_uart_rx_unittest.cc#L1156-L1175`](../../src/test/unit/aries_uart_rx_unittest.cc#L1156-L1175): asserts `gProbeFastArmed` guards exist in both `thejas32_uart_poll_rx()` and `uartPlatformPollRx()` inside [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c#L327-L633).
  4. [`aries_target_config_unittest.cc#L356-L371`](../../src/test/unit/aries_target_config_unittest.cc#L356-L371): reads [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c) (`F6`).
  5. Additionally, [`aries_elf_invariants_unittest.py#L306`](../../src/test/unit/aries_elf_invariants_unittest.py#L306) keeps a `<labRunTimer1Case>` exemption (`aries_probe.c`), omits an absent-`gProbe*` check, and [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) rejects `rebuild-after`.

#### Cleanup-3 (3,183 Standalone + ~375 Hook Lines): Unpruned Debug Code Across 10 Active Files
1. **Standalone removable files (`3,183` lines):**
   - [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`1,574` lines, `64,930 B`) + [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h) (`114` lines) — temporary probe expanded `+726` lines on Dec 3 (`06a8ff354..d7168bab8`).
   - [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c) (`1,495` lines, `76,211 B`) — unbuilt milestone diagnostic harness.
   - *(Keep [`timer_def.h`](../../src/platform/ARIES/timer_def.h) — required by [`timer.h#L37`](../../src/main/drivers/timer.h#L37).)*
2. **Upstream `src/main/` leaks (`94` lines across `5` files):**
   - [`scheduler.c`](../../src/main/scheduler/scheduler.c) (`12` lines), [`msp_serial.c`](../../src/main/msp/msp_serial.c) (`37` lines), [`tasks.c`](../../src/main/fc/tasks.c) (`26` lines; keep `writeDisarmedMotors()` at `L158-L166` / [`mixer.c#L98-L136`](../../src/main/flight/mixer.c#L98-L136), strip `L162` probe call), [`cli.c`](../../src/main/cli/cli.c) (`10` lines), [`serial.c`](../../src/main/io/serial.c) (`9` untagged lines).
3. **Platform leftovers (`~281` lines across `5` files):**
   - [`startup.S`](../../src/platform/ARIES/startup.S): `~82` probe lines including the 41-line verbatim duplicate `.L_probe_restore_fence:` ([`#L274-L314`](../../src/platform/ARIES/startup.S#L274-L314)).
   - [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c): `117` probe lines including unconditional `aries_probe.h` include ([`#L37`](../../src/platform/ARIES/serial_uart_aries.c#L37)), 4-arg `uartIngestRxByte()` signature (`#L294-L316` with 3 `(void)` silencers), and unguarded `ariesProbeRecord*` calls.
   - [`system.c`](../../src/platform/ARIES/system.c): `55` probe lines (unconditional `aries_probe.h`, `lastUs`/`lastMs` race trackers, `gProbeInTrap` & `ariesProbe*` calls) plus `ARIES_DEV_LOGGING` boot UART banners ([`#L440-L458`](../../src/platform/ARIES/system.c#L440-L458)).
   - [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c): `22` untagged probe lines in ISRs/sliders + `THEJAS_LOG` banner ([`#L172-L173`](../../src/platform/ARIES/pwm_motor_aries.c#L172-L173)).
   - [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk): `-DARIES_PROBE_DEBUG=$(ARIES_PROBE_DEBUG)` duplicated in both `ARCH_FLAGS` ([`#L63`](../../src/platform/ARIES/mk/ARIES.mk#L63)) and `DEVICE_FLAGS` ([`#L71`](../../src/platform/ARIES/mk/ARIES.mk#L71)), unconditional `ARIES/aries_probe.c` ([`#L106`](../../src/platform/ARIES/mk/ARIES.mk#L106)), and debug default `ARIES_DEV_LOGGING ?= 1` ([`#L59`](../../src/platform/ARIES/mk/ARIES.mk#L59)) conflicting with [`aries_cli_entry_unittest.cc#L351-L352`](../../src/test/unit/aries_cli_entry_unittest.cc#L351-L352).

#### Cleanup-4 (Repo & Guide Drift): Tracked `.pyc` & Broken Gitignored Guide Links
- `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`) is committed in git and [`.gitignore`](../../.gitignore) lacks `__pycache__/` and `*.pyc`.
- [`Flash_GUIDE.md#L64`](../../Flash_GUIDE.md#L64) links to `tempfiles/com9_betaflight_proxy.py` (gitignored per [`.gitignore#L72`](../../.gitignore#L72)) instead of relying solely on tracked [`scripts/com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py). (`35M` in `tempfiles/` is local/gitignored.)

---

### What Could Have Been Done Better
1. **Enforcing `[HARDWARE-DEBUG-PROBE]` Blocks Consistently & Preserving `UNIT_TEST` Hooks:** Dec 3 breadcrumbs spliced without marker comments and inside `#if !defined(UNIT_TEST)` accidentally wiped `readSchedulerLocals()`.
2. **Never Writing Tests Against Temporary `.L_probe_*` Labels:** Coupling permanent regression tests (`aries_startup_unittest`, `aries_silicon_runtime_edge_unittest`, `aries_uart_rx_unittest`) to probe labels turns Step D5 cleanup into a breaking edit.

### What Were the Good / Brilliant Parts
1. **`06a8ff354` Cleanly Preserved Pre-Session Snapshot on `rebuild`:** All motor/`H19` debug churn stayed isolated on `rebuild-after`, and clean extraction of `writeDisarmedMotors()` (`syncDisarmedMotors()`) makes separating permanent functionality from debug breadcrumbs straightforward.

---

## 4. Prioritized Phase 2 Cleanup Target Ledger *(Read-Only Inventory)*

| Step | Cleanup Action | Exact Targets | Impact / Safety Note |
| :---: | :--- | :--- | :--- |
| **1** | **Restore `readSchedulerLocals()`** | [`scheduler.c#L848`](../../src/main/scheduler/scheduler.c#L848) | Fixes upstream `scheduler_unittest` & `-Werror` build immediately |
| **2** | **Decouple 4 unit tests + ELF/verify guards** | [`aries_startup_unittest.cc#L351-L381`](../../src/test/unit/aries_startup_unittest.cc#L351-L381), [`aries_silicon_runtime_edge_unittest.cc#L216-L241`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc#L216-L241), [`aries_uart_rx_unittest.cc#L1156-L1175`](../../src/test/unit/aries_uart_rx_unittest.cc#L1156-L1175), [`aries_target_config_unittest.cc#L356-L371`](../../src/test/unit/aries_target_config_unittest.cc#L356-L371), [`aries_elf_invariants_unittest.py#L306`](../../src/test/unit/aries_elf_invariants_unittest.py#L306), [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) | Prevents test breakage before deleting probe code |
| **3** | **Strip `~375` hook lines & restore `uartIngestRxByte` 2-arg** | [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`tasks.c`](../../src/main/fc/tasks.c) *(keep `writeDisarmedMotors`)*, [`cli.c`](../../src/main/cli/cli.c), [`serial.c`](../../src/main/io/serial.c), [`startup.S`](../../src/platform/ARIES/startup.S) *(drop `.L_probe_restore_fence:`)*, [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`system.c`](../../src/platform/ARIES/system.c), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c), [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk) *(remove duplicate `-DARIES_PROBE_DEBUG`)* | Removes all upstream leakage & assembly duplication |
| **4** | **Delete `3,183` standalone lines (`aries_probe` + `bootstrap_diag`)** | [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h), [`bootstrap_diag.c`](../../src/platform/ARIES/bootstrap_diag.c) | Reclaims repo hygiene (`1,688 + 1,495` lines) & `-1` object in `MCU_COMMON_SRC` |
| **5** | **Flip release logging default & clean `.pyc` / guide** | [`ARIES.mk#L59`](../../src/platform/ARIES/mk/ARIES.mk#L59) (`ARIES_DEV_LOGGING ?= 0`), `scripts/__pycache__/*.pyc`, [`.gitignore`](../../.gitignore), [`Flash_GUIDE.md#L64`](../../Flash_GUIDE.md#L64) | Aligns default build with `aries_cli_entry_unittest`, removes `26,893 B` `.pyc` & broken `tempfiles/` link |
