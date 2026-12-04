# Phase 19F: Audit 1 Remediation — Bare-Metal Newlib `errno`, `H19` `BASEPRI`/Fence Composition, EEPROM/UART Bounds, Stack Guarding & Startup Packing

## 1. Header & Traceability

- **Phase / Track:** Phase 19F — Post-H19 Audit 1 Remediation (preceding Audit 2 debug cleanup)
- **Date / Timestamp:** 2026-12-04T18:30:46+05:30
- **Git Branch & Base Commit:** `rebuild-after` (base `d7168bab8`)
- **Target Silicon:** C-DAC ARIES v3.0 — VEGA ET1031 (`THEJAS32`, RV32IM hardware, compiled `-march=rv32i_zicsr -mstrict-align` soft-float @ 100 MHz, in-SRAM execution `0x00202000..0x0023E7FF`)
- **Source Audit & Companion Specs:**
  - Read-Only Audit Report: [`knowledgebase/code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`](../../knowledgebase/code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md)
  - Companion Audit Log: [`logs/dev/audit_phase1_memory_management.md`](audit_phase1_memory_management.md)
  - Prior H19 MMIO Proof: [`logs/dev/phase_19e_h19_mmio_intr_en_atomics.md`](phase_19e_h19_mmio_intr_en_atomics.md)
  - Errata Register: [`knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Errata 17–19`)
  - Index & Graph: [`knowledgebase/INDEX.md`](../../knowledgebase/INDEX.md), [`knowledgebase/PORTING_KNOWLEDGE_GRAPH.md`](../../knowledgebase/PORTING_KNOWLEDGE_GRAPH.md)

---

## 2. High-Level Executive Overview

Audit 1 (`16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`) audited the linked `TARGET=ARIESV3` ELF, map file, and SRAM bounds on `rebuild-after`, identifying **9 actionable findings** (`2` Critical, `3` High, `3` Medium, `1` Low). While `malloc`/`free` were absent and total SRAM fit below the `242 KB` (`0x0023E800`) bootloader ceiling, several latent store-fault (`mcause = 7`), ISR-lock-leak, buffer-overrun, and stack-observability defects existed:

1. **Critical-1 (`libnosys.a(__getreent)` NULL dereference):** Newlib soft-float `sqrtf` (`acos_approx`, `quadraticBezier`, `imuUpdateAttitude`, `mixTable`, `performGyroCalibration`) and 64-bit CLI parsers (`strtoll`/`strtoull` in `cli.c`) referenced `__errno` -> `libnosys.a(__getreent)` returning `NULL` (`0x00000000`), causing a fatal Store Access Fault (`mcause = 7`) on `EDOM`/`ERANGE`.
2. **Critical-2 (`H19` `BASEPRI` composition & unlock fence ordering):** `ATOMIC_BLOCK` inside `__disable_irq()` leaked `lock_depth = 1U` because `__set_BASEPRI_MAX()` only checked `lock_depth == 0U` rather than `global_disabled == 0U`, `thejas32_atomic_exit()` / `__enable_irq()` placed `THEJAS32_MEMORY_FENCE()` *after* writing `THEJAS32_INTR_CTRL.INTR_EN`, and `UNIT_TEST` in `atomic.h` masked `platform.h`'s real implementation.
3. **High-1 (Unchecked `.noinit` EEPROM writes & `+2 B` pointer stride bug):** `write_word()` in `config_streamer.c` did not clamp against `eepromData + EEPROM_SIZE` (`8192 B`), `findEEPROM()` omitted 2-byte remaining bounds, and `isEEPROMStructureValid()` in `config_eeprom.c` lacked 4-byte remaining bounds before reading `footer`/`storedCrc` while advancing `p += sizeof(storedCrc)` (`+4` pointer bytes instead of `+2`).
4. **High-2 (UART0 `512 B` TX ring wrap on `518–521 B` MSP frames):** Max `MSP_PORT_OUTBUF_SIZE` (`512 B`) framed replies (`518–521 B`) overflowed `UART_TX_BUFFER_SIZE = 512` (`511 B` max ring capacity), while `uartWrite()` and `uartWriteBuf()` lacked capacity checks against `txBufferTail` (and used `(void *)memcpy` + modulo `%` instead of volatile ring indexing).
5. **High-3 (`THEJAS32_TIMER(2)` disarm in reset/bootloader path):** `thejas32_disarm_peripherals_for_reset()` in `system.c` disarmed Timer 0 and UART0/1 but left `THEJAS32_TIMER(2)` armed across soft resets. (Probe file removal remains scoped to Audit 2.)
6. **Medium-1 (`aries_motors[]` sparse indexing):** `motorPwmDevInit()` in `pwm_motor_aries.c` indexed by raw loop `i` instead of compact `aries_motor_count`, creating dead holes if an early motor tag was invalid/missing.
7. **Medium-2 (`__global_pointer$` placement):** `aries_v3.ld` placed `.sbss` *after* full `.bss` and left `__global_pointer$` at `_sdata + 0x800` beyond signed 12-bit offset reach of `.sbss` globals.
8. **Medium-3 (`USE_STACK_CHECK`, `startup.S` `0xA5A5A5A5` painting & `.noinit` guard band):** `USE_STACK_CHECK` was disabled in `target.h`, `startup.S` did not paint `_sstack.._estack`, and `.stack` abutted `_enoinit` (`eepromData`) with `0 B` separation.
9. **Low-1 (`scheduler.c` `readSchedulerLocals()` regression & `build_verify.sh` branch check):** `scheduler.c` omitted `#if defined(UNIT_TEST) readSchedulerLocals(...)`, and `build_verify.sh` rejected `rebuild-after`.

All 9 Audit 1 findings were remediated strictly under 5-step TDD, passing all **32 host unit test suites** (`31` ARIES C++ suites + `scheduler_unittest`), **9/9 ELF invariant tests**, and **10/10 build verification checks**, producing a `195,212 B` binary (`_end = 0x00239b50`, `19,636 B` headroom below `0x0023E800`, `0` RVC compressed opcodes).

---

## 3. Unit Test Design Rationales (Living Documentation)

Every fix began as a failing RED test before implementation edits, following Arrange-Act-Assert (AAA):

| Test File | Test Case(s) Added / Updated | Condition Under Test & AAA Layout | Real-World Flight & Silicon Failure Consequence Prevented |
| :--- | :--- | :--- | :--- |
| [`src/test/unit/aries_atomics_unittest.cc`](../../src/test/unit/aries_atomics_unittest.cc) | `Test_11_RealBasepriAtomicBlock_InsideDisableIrq_DoesNotLeakLockDepthAndRestoresIntrEn`<br>`Test_12_RealBasepriAtomicBlock_UnlockedNestedEarlyReturnAndDisableComposition`<br>`Test_13_PreUnlockFenceOrderAndBaremetalReentErrnoContract`<br>`Test_14_SystemResetAndBootloader_DisarmTimer2AlongsideTimer0AndUarts` | Enabled `#define ARIES_HOST_REAL_BASEPRI 1` with `build/atomic.h` to exercise real `platform.h` `BASEPRI` macros instead of host stubs; asserted `global_disabled` / `lock_depth` state across `__disable_irq() -> ATOMIC_BLOCK -> __enable_irq()`, nested early returns, and verified `Timer 2 Control == 0` on `systemReset()` / bootloader path. | Prevents `INTR_EN` permanently staying `0` after init (`__disable_irq()` wrapping PG/`ATOMIC_BLOCK`), preventing silent total interrupt loss (no UART/Timer1/Gyro IRQs), and stops lingering Timer 2 IRQs across soft reset. |
| [`src/test/unit/aries_pg_bounds_unittest.cc`](../../src/test/unit/aries_pg_bounds_unittest.cc) | `Test_ConfigStreamer_RejectsWritePastConfiguredSizeAndEepromUpperBound` | Arranged `CONFIG_IN_RAM` streamer past `eepromData + EEPROM_SIZE` (`c->size == 0` and out-of-range write address); Acted via `configStreamerWriteWord()`; Asserted non-zero `CONFIG_RESULT_ADDRESS_INVALID` rejection without modifying bytes past upper bound. | Prevents `save` config overflow from corrupting `.noinit` neighbors or smashing `.stack` (`0x00237b50..0x00239b50`) above `eepromData`. |
| [`src/test/unit/aries_pg_eeprom_migration_unittest.cc`](../../src/test/unit/aries_pg_eeprom_migration_unittest.cc) | `Pg13_IsEepromStructureValid_ExactConfigSizeAndTruncatedFooterCrcRejected` | Constructed exact valid EEPROM image right at `&__config_end` (requiring `+2` `sizeof(*storedCrc)` stride to pass) and truncated buffers lacking 2-byte/4-byte header/footer space; Asserted valid exact-size image passes and truncated images reject safely without out-of-bounds read. | Eliminates false checksum invalidation at exact buffer boundary and eliminates out-of-bounds SRAM reads past `eepromData` (`_enoinit`). |
| [`src/test/unit/aries_uart_tx_drain_unittest.cc`](../../src/test/unit/aries_uart_tx_drain_unittest.cc)<br>[`src/test/unit/aries_preflight_uart_msp_unittest.cc`](../../src/test/unit/aries_preflight_uart_msp_unittest.cc) | `Test_UARTTX_MaxMspFrame521Bytes_FitsSingleTxBufferWithoutWrapOrTruncation`<br>`Test_UARTTX_WriteAndWriteBuf_FullRingSaturationNeverCollidesHeadWithTail`<br>Parameterized `B11` & `Preflight_03` (`sp0->txBufferSize`) | Arranged full `521 B` MSP packet write and deliberately saturated TX ring (`txBufferSize - 1`); Acted via `uartWriteBuf()` and `uartWrite()`; Asserted full `521 B` frame fits contiguously without overwrite, and surplus writes drop cleanly without `txBufferHead == txBufferTail` wrap collision. | Prevents silent Configurator MSP frame corruption (`518–521 B` responses clobbering queued header bytes in a `512 B` ring). |
| [`src/test/unit/aries_pwm_motor_unittest.cc`](../../src/test/unit/aries_pwm_motor_unittest.cc) | `Test_MotorInit_SparseInvalidMotorTag_PacksContiguouslyWithoutDeadHole` | Configured motor output array with an `IO_TAG_NONE` slot followed by active motor tags; Acted via `motorPwmDevInit()`; Asserted `thejas32_pwm_diag_get_motor_count()` and slot indices pack contiguously (`0..N-1`) with no dead slot hole. | Prevents skipped PWM scheduling slots and motor channel mismatch when a board output pin is unmapped. |
| [`src/test/unit/aries_linker_unittest.cc`](../../src/test/unit/aries_linker_unittest.cc) | `Test_LinkerScript_SbssBeforeBssNearGlobalPointerAndNoinitStackGuard`<br>`Test_BuildVerifyScript_AcceptsRebuildAndRebuildAfterWhileRejectingMaster` | Parsed `aries_v3.ld` & `build_verify.sh`; Asserted `.sbss` ordering ahead of `.bss`, `__global_pointer$` formula, `ASSERT(_sstack >= (_enoinit + 32))`, and branch gate allowing `rebuild` / `rebuild-after` while blocking `master`. | Enforces link-time SRAM safety barrier above `eepromData` and prevents CI/verification script false failures on `rebuild-after`. |
| [`src/test/unit/aries_startup_unittest.cc`](../../src/test/unit/aries_startup_unittest.cc) | `Test_StartupS_PaintsStackWatermark0xA5A5A5A5BeforeMain` | Inspected `startup.S` source flow; Asserted `0xA5A5A5A5` watermark loop over `_sstack.._estack` executes before `call main`. | Enables `USE_STACK_CHECK` high-water detection from boot word 0 without false 0% readings or uninitialized SRAM garbage. |
| [`src/test/unit/aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc) | `Test_TargetConfig_TxBuffer1024AndUseStackCheckEnabled` | Checked `target.h` compiled configuration macros; Asserted `UART_TX_BUFFER_SIZE >= 1024` and `#ifdef USE_STACK_CHECK`. | Prevents accidental regression back to `512 B` MSP wrap or blind stack usage telemetry. |
| [`src/test/unit/aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py) | Updated `test_06` + added:<br>`test_07_baremetal_reent_errno_no_libnosys_null_sink`<br>`test_08_global_pointer_covers_sdata_and_sbss_within_12bit_range`<br>`test_09_stack_check_watermark_and_noinit_guard_band` | Audited compiled ELF disassembly & `.map`: verified `fence` appears *before* `INTR_EN` unlock store, verified `libnosys.a(getreent.o)` is absent and `__getreent`/`__errno` return `.bss` addresses (`>= 0x00231a8c`), verified all `.sdata`/`.sbss` symbols lie within `[-2048, +2047]` of `__global_pointer$`, and verified `_sstack - _enoinit >= 32`, `taskStackCheck`/`stackUsedSize` symbols, and `0xa5a5a` pattern in `<_start>`. | Binary-level gate ensuring no compiler upgrade, LTO flag, or linker change can silently reintroduce `libnosys` NULL `errno`, post-unlock `fence`, GP overflow, or unguarded stack overlap. |

---

## 4. Code Implementation Rationales

Consultation of VEGA SDK (`bsp/common/mbl.lds`, `drivers/timer/timer.c`, `drivers/interrupt/interrupt.c`), STM32 (`startup_stm32f40xx.s`, `pwm_output_hw.c`, `platform.h`), and ESP32 (`system.c`, `platform.h`, `target/*/target.h`, `pwm_motor_esp32.c`, `link/esp32c5.ld`) informed each production fix:

1. **Bare-Metal Newlib `reent` & `errno` ([`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c)):**
   - Guarded by `#ifndef UNIT_TEST`, defined `static struct _reent thejas32_reent;`, `struct _reent *__getreent(void) { return &thejas32_reent; }`, and `int *__errno(void) { return &thejas32_reent._errno; }`.
   - Places `_reent` in `.bss` (linked `__getreent` at `0x00205570`, `__errno` at `0x00205578`), matching single-core bare-metal newlib expectations (`ESP32` model) without `malloc` or multi-thread overhead, completely excluding `libnosys.a(getreent.o)`.
2. **`H19` `BASEPRI` Composition, Pre-Unlock `fence` & Host Fidelity ([`src/platform/ARIES/include/platform/platform.h`](../../src/platform/ARIES/include/platform/platform.h), [`src/main/build/atomic.h`](../../src/main/build/atomic.h)):**
   - Changed `atomic.h` guard to `#if defined(UNIT_TEST) && !defined(ARIES_HOST_REAL_BASEPRI)` and `platform.h` guard to `#if !defined(UNIT_TEST) || defined(ARIES_HOST_REAL_BASEPRI)` so host tests can exercise real `H19` `BASEPRI` state transitions.
   - Updated `__set_BASEPRI()` and `__set_BASEPRI_MAX()` to check `global_disabled == 0U` alongside `lock_depth == 0U`, preventing `ATOMIC_BLOCK` inside `__disable_irq()` from incrementing `lock_depth` to `1U`.
   - Moved `THEJAS32_MEMORY_FENCE()` (compiler `"memory"` + `fence`) **before** restoring `THEJAS32_INTR_CTRL.INTR_EN` in `thejas32_atomic_exit()` and `__enable_irq()`, and retained fencing on masked paths so RVWMO stores in critical sections are globally visible before any interrupt can fire.
3. **Timer 2 Disarm Across Reset/Bootloader ([`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c)):**
   - Added `THEJAS32_TIMER(2).Control = 0U; (void)THEJAS32_TIMER(2).EOI;` in `thejas32_disarm_peripherals_for_reset()` alongside Timer 0 and UART0/1, preventing stale Timer 2 interrupts during warm reset or bootloader transitions.
4. **EEPROM Bounds & `storedCrc` Stride Fix ([`src/main/config/config_streamer.c`](../../src/main/config/config_streamer.c), [`src/main/config/config_eeprom.c`](../../src/main/config/config_eeprom.c)):**
   - In `write_word()` (`CONFIG_IN_RAM`), validated `c->address` against `[ramStart, ramEnd]` in `eepromData`, `CONFIG_STREAMER_BUFFER_SIZE`, and decremented `c->size`, returning `CONFIG_RESULT_ADDRESS_INVALID` on violation.
   - In `isEEPROMStructureValid()`, added 4-byte remaining guards before `record->size` and before `footer`/`storedCrc`, and fixed `p += sizeof(*storedCrc);` (`+2` uint16_t stride instead of `+4` pointer stride). Added 2-byte remaining check in `findEEPROM()`.
5. **UART0 `1024 B` TX Ring & Wrap Protection ([`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`src/main/drivers/serial_uart.c`](../../src/main/drivers/serial_uart.c)):**
   - Set `UART_TX_BUFFER_SIZE 1024` (matching ESP32 and easily fitting a full `521 B` MSP frame with `~502 B` reserve).
   - Added ring free-space guards in `uartWrite()` and `uartWriteBuf()` using volatile ring-index reads and explicit branch wraparound (replacing `(void *)memcpy` + modulo `%`), dropping excess bytes safely instead of advancing `txBufferHead` onto `txBufferTail`.
6. **Dense Motor Slot Packing ([`src/platform/ARIES/pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c)):**
   - Indexed `aries_motors[aries_motor_count]` sequentially in `motorPwmDevInit()` instead of sparse `aries_motors[i]`, preventing dead gaps if a pin/tag is omitted.
7. **Linker `.sbss` / `__global_pointer$` & Stack Guard Band ([`src/platform/ARIES/link/aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), [`src/platform/ARIES/startup.S`](../../src/platform/ARIES/startup.S), [`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h)):**
   - Moved `*(.sbss .sbss.* .scommon)` first in `.bss` and set `PROVIDE(__global_pointer$ = (_sbss + 0x400));` (`0x00231e8c`), centering `.sdata` (`0x0023184c..0x00231a8c`) and `.sbss` cleanly inside the signed 12-bit RV32I GP window (`+/-2048 B`).
   - Added `. = . + 32;` before `_sstack` with `ASSERT((_sstack >= (_enoinit + 0x20)), ...)` (`_enoinit = 0x00237b30`, `_sstack = 0x00237b50`), enabled `#define USE_STACK_CHECK` in `target.h`, and added an `0xA5A5A5A5` watermark fill loop across `_sstack.._estack` in `startup.S` (`0x2020dc..0x202104`) before `call main` (matching STM32 `startup_stm32f40xx.s`).
8. **`scheduler.c` & `build_verify.sh` Low-1 Remediation ([`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c), [`src/test/unit/aries/build_verify.sh`](../../src/test/unit/aries/build_verify.sh)):**
   - Restored `#if defined(UNIT_TEST) readSchedulerLocals(selectedTask, selectedTaskDynamicPriority); UNUSED(taskExecutionTimeUs); #else ...` at `scheduler.c:848` (unblocking `scheduler_unittest` `12/12 PASS`).
   - Updated Audit 1/10 in `build_verify.sh` to accept both `rebuild` and `rebuild-after` while rejecting `master`.

---

## 5. Expected vs. Actual Outputs

| Verification Check | Command | Expected Output | Actual Captured Output | Variance / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Host Unit Suites (All 31 ARIES + `scheduler_unittest`)** | `make -C src/test -j4 test_aries_* test_scheduler_unittest` | `32/32` suites compile, link, and pass with `0` failures. | **32/32 SUITES PASSED** (`aries_atomics`: 14, `aries_pg_bounds`: 14, `aries_pg_eeprom_migration`: 13, `aries_uart_tx_drain`: 28, `aries_preflight_uart_msp`: 20, `aries_pwm_motor`: 27, `aries_linker`: 13, `aries_startup`: 9, `aries_target_config`: 12, `aries_msp_cli_protocol_edge`: 12, `scheduler_unittest`: 12, plus all remaining 21 ARIES suites — `0` failures). | Required adding `uint32_t stackUsedSize(void)` stub in `aries_msp_cli_protocol_edge_unittest.cc` once `USE_STACK_CHECK` was enabled in `target.h`. |
| **RISC-V Target Cross-Compile** | `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4` | Clean RV32I compile (`_reent` `.bss`, `USE_STACK_CHECK` linked), SRAM `<= 247,808 B`. | **PASS (`0` errors):** `text = 194,636 B`, `data = 576 B`, `bss = 32,960 B`, `dec = 228,172 B` (`0x37b4c`), `.bin = 195,212 B` (`obj/betaflight_2026.12.0-alpha_ARIESV3.bin`). | Copied fresh binary (`195,212 B`) to `obj/main/betaflight_ARIESV3.bin` and `tempfiles/betaflight_ARIESV3.bin` (replacing stale Dec 3 `197,280 B` `.bin`). |
| **ELF Section Layout** | `riscv32-esp-elf-objdump -h obj/main/betaflight_ARIESV3.elf` | `_start` at `0x00202000`; `.noinit` `<= _sstack - 32`; `_end <= 0x0023E7FF`. | `.text` `0x00202000` (`0x27f94`), `.rodata` `0x00229f94` (`0x7338`), `.pg_registry` `0x002312cc` (`0x444`), `.pg_resetdata` `0x00231710` (`0x13c`), `.data` `0x0023184c` (`0x240`), `.bss` `0x00231a8c` (`0x4060`), `.noinit` `0x00235af0` (`0x2040`, `_enoinit = 0x00237b30`), `.stack` `0x00237b30..0x00239b50` (`_sstack = 0x00237b50`, `_end = 0x00239b50`). | Exact `32 B` (`0x20`) guard band verified between `_enoinit` and `_sstack`; `19,636 B` headroom below `0x0023E800`. |
| **ELF Invariants Audit (`Python`)** | `python3 src/test/unit/aries_elf_invariants_unittest.py -v` | **9/9 OK** (`0` skipped, `0` failed). | **Ran 9 tests in 0.651s — OK** (`test_01`..`test_09` all `ok`). | Fixed `<_start>` regex stop boundary in `test_09` from `<` to `<trap_entry>:` so `<copy_done>` / `<bss_done>` local labels did not truncate `<stack_fill_loop>` inspection. |
| **10-Point Build Verify Audit** | `./src/test/unit/aries/build_verify.sh` | **10/10 PASS**. | **10/10 PASS** (`rebuild-after`, `228,172 / 247,808 B`, headroom `19,636 B`, `0x00202000`, `0` RVC, `0` double float, `trap_entry = 0x00202140` 64B-aligned, `PG = 1,092 B`, `_end = 0x00239b50 <= 0x0023E7FF`, `.bin = 195,212 B`). | Zero variance. |

---

## 6. 10-Point Silicon Invariant Audit Results

| Audit # | Invariant Check | Verified Result | Status |
| :---: | :--- | :--- | :---: |
| **1** | Active Git Branch (`rebuild` / `rebuild-after`, never `master`) | `rebuild-after` (base `d7168bab8`) | **PASS** |
| **2** | Target ELF Presence & Integrity | `obj/main/betaflight_ARIESV3.elf` (`339,008 B`) | **PASS** |
| **3** | Total Binary Footprint (`<= 242 KB` = `247,808 B`) | `228,172 B` (Headroom: `19,636 B`) | **PASS** |
| **4** | In-SRAM Execution Origin | `_start = 0x00202000` (No external XIP) | **PASS** |
| **5** | Strictly 0 Compressed Opcodes (RV32IM / no 'C' ext) | `riscv32-esp-elf-objdump -d` 16-bit opcode grep `= 0` | **PASS** |
| **6** | Soft-Float Discipline (0 double-precision helpers) | `0` `__df*` / double float helpers | **PASS** |
| **7** | `trap_entry` 64-Byte Alignment (`mtvec`) | `0x00202140` (`0x202140 % 64 == 0`) | **PASS** |
| **8** | Parameter Group Registry Bounds (`CONFIG_IN_RAM`, `8192 B`) | `.pg_registry = 1,092 B`, `eepromData = 8,192 B` bounded | **PASS** |
| **9** | Upper SRAM Ceiling + `.noinit`/Stack Guard Band | `_enoinit = 0x00237b30`, `_sstack = 0x00237b50` (`+32 B`), `_end = 0x00239b50 <= 0x0023E7FF` | **PASS** |
| **10** | Bootable `.bin` Artifact & Staging | `obj/main/betaflight_ARIESV3.bin` & `tempfiles/betaflight_ARIESV3.bin` (`195,212 B`) | **PASS** |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Remediation Choice | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **Override `__getreent()` + `__errno()` returning `.bss` `struct _reent` (vs `#define errno` hack)** | **10/10** | Cleanly intercepts all precompiled newlib archive callers (`wf_sqrt.o`, `strtoll`, `strtoull`) at link time without modifying upstream newlib headers or patching individual call sites; `test_07` proves `getreent.o` is completely dead-stripped. |
| **Unmask real `platform.h` `BASEPRI` helpers in unit tests via `ARIES_HOST_REAL_BASEPRI`** | **10/10** | Exposes the exact `global_disabled` / `lock_depth` interaction with Betaflight's `ATOMIC_BLOCK()` macro on host, guaranteeing `atomic.h` host mocks never mask real target state-machine bugs again. |
| **Fix pre-unlock `THEJAS32_MEMORY_FENCE()` ordering in `platform.h`** | **10/10** | Prevents RVWMO store-reordering past the MMIO `INTR_EN` unmask store; directly checked via ELF instruction ordering in `test_06`. |
| **Bump `UART_TX_BUFFER_SIZE` `512 -> 1024` AND add `uartWrite`/`uartWriteBuf` capacity guards** | **9/10** | Doubles TX headroom above `521 B` max MSP frame (`~0.5 KB` cost well within `19.6 KB` free SRAM) while eliminating silent ring-head collision unconditionally via byte-level tail bounds. |
| **Pack `aries_motors[]` contiguously + defer probe cleanup to Audit 2** | **9/10** | Fixes runtime motor indexing hole cleanly without introducing brittle test coupling to temporary `aries_probe.{c,h}` files ahead of Audit 2's full probe strip. |
| **Center `__global_pointer$` at `_sbss + 0x400` + add `32 B` stack guard + `0xA5A5A5A5` startup fill** | **10/10** | Places `.sdata` + `.sbss` cleanly inside the `[-2048, +2047]` GP window (`test_08`) and pairs link-time `ASSERT` protection above `eepromData` with live `USE_STACK_CHECK` telemetry (`cli status`). |

### Deep-Dive Critique

#### What Went Wrong Previously
- Precompiled `libnosys.a(getreent.o)` returned `NULL` silently at `0x0022a7d8` because `system.c` only defined `__errno` nowhere and relied on newlib defaults, creating an armed `mcause = 7` bomb on negative `sqrtf` or CLI integer overflow.
- `atomic.h` replaced `__get_BASEPRI` / `__set_BASEPRI*` completely under `UNIT_TEST`, hiding `lock_depth` leakage inside `__disable_irq()` and post-unlock MMIO fences.
- A classical pointer-vs-pointee bug (`sizeof(storedCrc)` = `4` instead of `sizeof(*storedCrc)` = `2`) sat immediately below an unguarded stack with `0 B` separation from `.noinit`.

#### What Could Have Been Done Better
- `obj/main/betaflight_ARIESV3.bin` was a manually copied artifact from Dec 3 (`197,280 B`), whereas `make TARGET=ARIESV3` outputs `obj/betaflight_2026.12.0-alpha_ARIESV3.bin` (`195,212 B`) — we caught the stale `.bin` timestamp during `ls -la` verification and synchronized both `obj/main/betaflight_ARIESV3.bin` and `tempfiles/betaflight_ARIESV3.bin` cleanly.

#### What Were the Brilliant Parts
- Binary-level ELF invariant gates (`aries_elf_invariants_unittest.py` `test_01`..`test_09`) now mechanically verify `0` RVC, `0` M-ext, absent `getreent.o`, pre-unlock `fence`, `gp` 12-bit coverage, `>= 32 B` stack guard band, and `0xA5A5A5A5` stack painting automatically on every build.
