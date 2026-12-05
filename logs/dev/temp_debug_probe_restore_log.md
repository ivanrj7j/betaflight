# Temporary Branch Log: `temp/debug-probe-restore` — Graceful File-by-File Probe Restoration & Re-Merge Audit

## 1. Header & Traceability

- **Target Branch:** `temp/debug-probe-restore` (`HEAD` after `8acd7d4bd` -> this log commit)
- **Untouched Baseline Branch:** `rebuild-after` at `fb0c10dd4` (`9cd243ba8` `uart/i2c fixes and restore debug probe` + `fb0c10dd4` `update knowledgebase`)
- **Historical Debug Source Commit:** `69bfc63f7` (pre-Audit-2 state prior to `181a60d08` which removed `3,592` debug lines)
- **Date / Timestamp:** 2026-12-04T20:49:03+05:30
- **Target Silicon:** C-DAC ARIES v3.0 — VEGA ET1031 (`THEJAS32`, `-march=rv32i_zicsr -mstrict-align` soft-float @ 100 MHz, SRAM `0x00202000..0x0023E7FF`)
- **Related Logs:**
  - Audit 2 Cleanup Log: [`logs/dev/phase_19g_audit2_debug_cleanup_remediation.md`](phase_19g_audit2_debug_cleanup_remediation.md)
  - Audit 3 Remediation Log: [`logs/dev/phase_19h_uart_i2c_accuracy_remediation.md`](phase_19h_uart_i2c_accuracy_remediation.md)

---

## 2. Executive Summary (Two-Stage Restoration & Pruning)

Rather than merging historical commit `69bfc63f7` blindly back onto `rebuild-after`, restoration was performed on an isolated branch **`temp/debug-probe-restore`** branched off **`fb0c10dd4`** across two explicit commits:

1. **Stage 1 (`edbaa843b` — Full Restoration Baseline):** Restored all **19 files / +3,539 insertions, -77 deletions** removed in `181a60d08`, layered on top of all Phase `19H` UART/I2C fixes with safety guards preventing stack-watermark corruption (`0xA5A5A5A5U`), SRAM overflow, and duplicate cold-boot `__enable_irq()`.
2. **Stage 2 (`8acd7d4bd` — Graceful File-by-File Evaluation & Pruning):** Reviewed every single file in `fb0c10dd4..edbaa843b` and pruned **14 files (-2,060 / +69 lines)** down to a regression-free net delta of **11 files (+1,508 / -37 lines)** (`fb0c10dd4..8acd7d4bd`), leaving `rebuild-after` completely untouched until hardware confirmation.

All **32/32 host unit suites**, **10/10 ELF invariants** (default `ARIES_PROBE_DEBUG=0`), and **10/10 build audits** pass cleanly in both default (`195,108 B`) and optional probe (`205,908 B`) build modes.

---

## 3. Complete File-by-File Ledger (Restored, Deleted, Reverted, Modified & Kept)

### A. Files Restored in Stage 1 (`edbaa843b`) and Deleted / Reverted Back to `fb0c10dd4` in Stage 2 (`8acd7d4bd`)
*(Net diff vs. `rebuild-after` `fb0c10dd4`: **0 lines** — zero pollution merged back.)*

| File | Stage 1 (`edbaa843b`) | Stage 2 (`8acd7d4bd`) | Exact Reason Dropped / Reverted |
| :--- | :---: | :---: | :--- |
| `src/platform/ARIES/bootstrap_diag.c` | **Added (`+1,495`)** | **Deleted (`-1,495`)** | Orphaned Phases 01–18 standalone bring-up harness; never compiled by `ARIES.mk` into `TARGET=ARIESV3` and superseded by 32 real driver unit suites. |
| [`src/platform/ARIES/startup.S`](../../src/platform/ARIES/startup.S) | Modified (`+35`) | **Reverted (`-35`)** | `probeTrapMode` was only used for Dec 3 `tm=1/5/15` CSR experiments. Unified `tm=15` epilogue is permanently active; trap counts moved cleanly into `ariesProbeRecordTrap()`. |
| [`src/platform/ARIES/pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) | Modified (`+23`) | **Reverted (`-23`)** | Motors (`PA1..PA4`) are already verified on physical hardware (`18m36s` / `572` `MSP_SET_MOTOR` soak); keeps Timer 1 ISR critical path minimal. |
| [`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c) | Modified (`+12`) | **Reverted (`-12`)** | Scheduler breadcrumbs (`'u'/'s'/'q'/'e'`) diagnosed `MAIN_FREEZE` (solved by `H19` MMIO atomics); keeps core upstream scheduler untouched (`readSchedulerLocals()` retained). |
| [`src/main/io/serial.c`](../../src/main/io/serial.c) | Modified (`+9`) | **Reverted (`-9`)** | Removed single `'W'` wait breadcrumb to preserve clean upstream `src/main/io/serial.c` isolation. |
| [`src/test/unit/aries_startup_unittest.cc`](../../src/test/unit/aries_startup_unittest.cc) | Modified (`+2/-4`) | **Reverted (`-6`)** | Reverted strictly to `fb0c10dd4` since `startup.S` now stays 100% free of `ARIES_PROBE_DEBUG` and `.L_probe_restore_fence:`. |
| [`src/test/unit/aries_silicon_runtime_edge_unittest.cc`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc) | Modified (`+6/-9`) | **Reverted** | Reverted strictly to `fb0c10dd4` (`Runtime08` enforces clean `#else`-free single `startup.S` async `MPIE` repair path). |
| [`src/test/unit/aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py) | Modified (`+11/-10`) | **Reverted** | Reverted strictly to `fb0c10dd4`; default `ARIES_PROBE_DEBUG=0` builds pass strict `test_06` (`Erratum 15`) and strict `test_10` (0 probe symbols in `.elf`/`.map`). |

---

### B. Files Restored / Kept on `temp/debug-probe-restore` (`fb0c10dd4..8acd7d4bd`: `11` Files, `+1,508 / -37` Lines)

| File | Stage 1 -> Stage 2 Net Diff | Exact Changes & Regression Guards Applied |
| :--- | :---: | :--- |
| [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c) | **Added `+1,175`** (`-405` pruned from `1,580`) | Deleted ~385 lines of retired Dec 3 `labTimer1Isr()` / `labRunTimer1Case()` `csrc mstatus` CSR stress code (fixing `+816 B` SRAM overflow & `Erratum 15`); updated `PROBE_STACK_CANARY0/1` from `0xCAFEBABE`/`0xDEADBEEF` to `0xA5A5A5A5U` so `USE_STACK_CHECK` (`stack_check.c`) stays accurate; removed redundant second `__enable_irq()` at end of `ariesProbeRunSiliconLab()`; incremented `probeTrapEnterCnt++` inside `ariesProbeRecordTrap()`; preserved all UART0/1/2 RX/TX/ISR rings, MSP rings, CLI counters, Trap/IRQ rings, `[HB]`, and Timer 2 `1.5 s` Deadman monitor. |
| [`src/platform/ARIES/include/platform/aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h) | **Added `+114`** | Restored declarations and zero-cost `((void)0)` fallback macros gated strictly under `#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST)`. |
| [`src/platform/ARIES/mk/ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk) | **Modified `+5/-2` (`+8`)** | Kept production defaults **`ARIES_PROBE_DEBUG ?= 0`** and **`ARIES_DEV_LOGGING ?= 0`**, passed `-DARIES_PROBE_DEBUG=$(ARIES_PROBE_DEBUG)` once in `DEVICE_FLAGS`, and wrapped `MCU_COMMON_SRC += ARIES/aries_probe.c` inside `ifeq ($(ARIES_PROBE_DEBUG),1)` so default builds compile zero probe code while `ARIES_PROBE_DEBUG=1` turns on full probe telemetry. |
| [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c) | **Modified `+61/-3` -> net `+23`** | Dropped the `lastUs`/`lastMs` ISR-race hooks & `ariesProbeCheckMieInline()` from `micros()`/`millis()` and `ariesProbeNoteAtom()` from `thejas32_interrupt_update_bit()`. Kept `TRAP_PANIC` (`handle_trap_panic`), `UNEXP_INTR` + `ariesProbeRecordIrq()` + `ariesProbeRecordTrap()` (`handle_trap`), and `ariesProbeRunSiliconLab()` (`targetPreInit`), alongside all Phase `19F`/`19H` fixes (`__getreent`/`__errno`, `THEJAS32_UART(2).UART_IE = 0U`). |
| [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) | **Modified `+88` -> net `+86`** | Dropped obsolete `ariesProbeRecordCsr('T'/'P', prev)` calls. Kept UART0/1/2 RX/TX/ISR/poll ring instrumentation (`uartReconfigure`, `uartEnableTxInterrupt`, `thejas32_uart_poll_rx`, `uartIrqHandler`, `thejas32_uart_isr_common`), preserved clean 2-arg `uartIngestRxByte(uartPort_t *s, uint8_t rxChar)` + single `UART_LSR` read via `probeUartLastLsr`, and kept all Audit 3 (`SERIAL_PARITY_ODD`, `PB0..PB5`, `UART2`, `>=460800->420000`, zero `%`) fixes intact. |
| [`src/main/fc/tasks.c`](../../src/main/fc/tasks.c) | **Modified `+30` -> net `+22`** | Dropped `'M'` motor breadcrumb and `ariesProbeCheckMieInline('H'/'h')`; kept `'T'`/`'H'`/`'h'` breadcrumbs and `ariesProbeTickMain()` gated under `!UNIT_TEST`, plus `writeDisarmedMotors()`. |
| [`src/main/cli/cli.c`](../../src/main/cli/cli.c) | **Modified `+11`** | Restored `aries_probe.h` include and `ariesProbeRecordCliEnter(interactive)` behind `!UNIT_TEST` for CLI freeze diagnosis. |
| [`src/main/msp/msp_serial.c`](../../src/main/msp/msp_serial.c) | **Modified `+38`** | Restored `ariesProbeTickSerial()`, `ariesProbeRecordMspByte()`, `ariesProbeRecordMspCmdOk()`, `ariesProbeRecordMspCrcErr()`, and `'C'` breadcrumb behind `!UNIT_TEST` on top of Audit 3's `totalFrameLength` check. |
| [`src/test/unit/aries/build_verify.sh`](../../src/test/unit/aries/build_verify.sh) | **Modified `+2/-2`** | Allowed branch `temp/debug-probe-restore` alongside `rebuild` and `rebuild-after` in `[Audit 1/10]`. |
| [`src/test/unit/aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc) | **Modified `+37/-12` net** | Enforces: `bootstrap_diag.c` deleted; `startup.S`/`scheduler.c`/`pwm_motor_aries.c`/`io/serial.c` and `micros()`/`millis()` free of probes; `ARIES_PROBE_DEBUG ?= 0` & `ARIES_DEV_LOGGING ?= 0` in `ARIES.mk`; conditional `ifeq ($(ARIES_PROBE_DEBUG),1)`; `0xA5A5A5A5U` stack canary & zero `labRunTimer1Case` in `aries_probe.c`; `timer_def.h`, `writeDisarmedMotors()`, `.gitignore`, 0 `.pyc`, valid `Flash_GUIDE.md` link retained. |
| [`src/test/unit/aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc) | **Modified `+6/-13` net** | Kept clean 2-arg `uartIngestRxByte(uartPort_t *s, uint8_t rxChar)` + single `UART_LSR` checks while allowing optional `!UNIT_TEST`-gated `aries_probe.h`. |

### C. Transient Workspace Helpers Cleaned Up (Never Committed)
- `tempfiles/_probe_wt/` (temporary detached git worktree used for the initial pre-branch compile) — removed cleanly via `git worktree remove --force tempfiles/_probe_wt`.
- `temp.py` (one-shot restore helper requested during branch setup) — removed immediately after use.
- All Audit 3 (`Phase 19H`) production files (`io_def_generated.h`, `bsp_thejas32.h`, `platform.h`, `io_aries.c`, `ARIESV3/target.h`, `ARIESV3/target.mk`, `serial.c`, `serial_uart.c`) and `knowledgebase/` / `logs/dev/phase_19h_uart_i2c_accuracy_remediation.md` remained **100% unmodified** on `temp/debug-probe-restore`.

---

## 4. Verification Summary (Both Build Modes + 32 Host Suites)

| Check / Build Mode | Command | Captured Output |
| :--- | :--- | :--- |
| **32 Host Unit Suites** | `make -C src/test -j4 test_aries_* test_scheduler_unittest` | **32/32 PASSED** (`0` failed, `0` skipped, `0` disabled) |
| **Default Production Build (`probe=0`)** | `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4` | `text=194,540`, `data=568`, `bss=34,392`, `dec=229,500 B`, `.bin=195,108 B` (`18,308 B` headroom, `_end=0x0023a080`, `0` RVC); **10/10 ELF invariants OK**, **10/10 build audit PASS**; saved at [`tempfiles/betaflight_ARIESV3_clean.bin`](../../tempfiles/betaflight_ARIESV3_clean.bin) (SHA-256 `1a44d35e18c52d98c222b177d05b163be97632c64a6a8bf514408c39fb07afe2`) |
| **Active Probe Build (`probe=1, log=1`)** | `make TARGET=ARIESV3 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=1 -j4` | `text=205,330`, `data=576`, `bss=36,152`, `dec=242,058 B`, `.bin=205,908 B` (`5,750 B` headroom, `_end=0x0023d190 <= 0x0023E7FF`, `0` RVC, `PROBE_CSRC_MSTATUS=0`, `PROBE_CSRS_MSTATUS_ARM=1`); **10/10 build audit PASS**; staged at [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) & [`tempfiles/betaflight_ARIESV3_probe.bin`](../../tempfiles/betaflight_ARIESV3_probe.bin) (SHA-256 `70c6fe45cecae31b7224c01028df5f8e8120e88f0ffe0fd0a40a53e8a5cefbcb`) |

---

## 5. 10-Point Silicon Invariant Audit Results (Both Modes)

| Audit # | Invariant Check | Default (`ARIES_PROBE_DEBUG=0`) | Opt-In Probe (`ARIES_PROBE_DEBUG=1`) | Status |
| :---: | :--- | :--- | :--- | :---: |
| **1** | Active Git Branch (`build_verify.sh`) | `temp/debug-probe-restore` | `temp/debug-probe-restore` | **PASS** |
| **2** | Target ELF Presence & Integrity | `obj/main/betaflight_ARIESV3.elf` | `obj/main/betaflight_ARIESV3.elf` | **PASS** |
| **3** | Total SRAM Footprint (`<= 247,808 B`) | `229,500 B` (`18,308 B` headroom) | `242,058 B` (`5,750 B` headroom) | **PASS** |
| **4** | Execution Origin (`0x00202000`) | `0x00202000` | `0x00202000` | **PASS** |
| **5** | Compressed Opcodes (`RVC`) | `0` | `0` | **PASS** |
| **6** | Soft-Float Discipline (`0` `__df*`) | `0` | `0` | **PASS** |
| **7** | Trap Vector Alignment (`mtvec` 64B) | `0x00202140` | `0x00202140` | **PASS** |
| **8** | PG Registry Bounds (`<= 8192 B`) | `1,092 B` | `1,092 B` | **PASS** |
| **9** | Bootloader Ceiling (`_end <= 0x0023E7FF`) | `0x0023a080` | `0x0023d190` | **PASS** |
| **10** | `.bin` Output & CSR Safety (`Erratum 15`) | `195,108 B` (`10/10` ELF PASS) | `205,908 B` (`0` `csrc mstatus`, `1` arm) | **PASS** |

---

## 6. Retrospective, Decision Scoring Rubric & Safe Re-Merge Checklist

| Decision / Action | Score (0–10) | Technical Rationale |
| :--- | :---: | :--- |
| **1. Conditional `ifeq ($(ARIES_PROBE_DEBUG),1)` + Default `?= 0` in `ARIES.mk`** | **10/10** | Eliminates probe code size/symbols completely from default `rebuild` / release builds (`test_10` strict pass) while preserving one-command `ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=1` diagnostics. |
| **2. Deleting `labRunTimer1Case()` CSR Lab & Redundant `__enable_irq()`** | **10/10** | Resolved both the `+816 B` SRAM overflow and `Erratum 15` (`test_06` 2-arm violation); obsolete Dec 3 `H1..H21` CSR stress tests stay archived safely in `69bfc63f7`/`edbaa843b`. |
| **3. Dropping `bootstrap_diag.c`, `startup.S`, `pwm_motor_aries.c`, `scheduler.c`, `io/serial.c`** | **9.5/10** | Avoids restoring `1,495` dead orphaned lines and retired `probeTrapMode`/motor/scheduler hooks while keeping every Phase `19H` UART/I2C/MSP fix intact. |
| **4. Aligning `PROBE_STACK_CANARY0/1` to `0xA5A5A5A5U`** | **10/10** | Prevents `ariesProbeRunSiliconLab()` from corrupting `.stack` `0xA5A5A5A5` watermarks checked by `USE_STACK_CHECK` (`stackUsedSize()`). |
| **5. Preserving 2-Arg `uartIngestRxByte()` & Single `UART_LSR` Read** | **9.5/10** | Avoided double `LSR` clearing in `thejas32_uart_poll_rx()` by caching `probeUartLastLsr` instead of altering function signatures or reading `UART_LSR` twice. |

### Deep-Dive Critique & Notes for Returning Later
- **What Went Wrong Previously (`69bfc63f7` / `edbaa843b`):** Combining `UART2` (`+1,424 B` `.bss`) with full `aries_probe.c` overflowed `242 KB` SRAM by `816 B`; `_sstack[0..1] = 0xCAFEBABE/0xDEADBEEF` clashed with `USE_STACK_CHECK`; `micros()`/`millis()` `lastUs`/`lastMs` had an ISR race; and `ariesProbeRunSiliconLab()` called a redundant `__enable_irq()`.
- **What Could Have Been Done Better:** Always keep retired silicon root-cause labs (`labRunTimer1Case`) out of general runtime probe files once the hardware erratum (`H19`) is closed, so probe builds stay fast, small, and compliant with `Erratum 15` (`CSRC_MSTATUS = 0`).
- **How to Return or Merge Back Later:**
  - Full pre-pruned `3,539`-line snapshot remains intact in git commit **`edbaa843b`** (if `bootstrap_diag.c` or motor/scheduler hooks are ever needed).
  - Clean regression-free optional probe branch stays at **`8acd7d4bd`..HEAD (`temp/debug-probe-restore`)**, ready to merge directly into `rebuild-after` (`fb0c10dd4`) once physical `COM9` testing confirms runtime stability — default `make TARGET=ARIESV3` will continue producing clean zero-probe firmware (`ARIES_PROBE_DEBUG ?= 0`).
