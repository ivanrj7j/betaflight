# Code Audit Node 16: Phase 1 Read-Only Memory Management, Concurrency & Buffer Audit (`rebuild-after` / `19E`)

## 1. Executive Summary & File Traceability
- **Audit Mode:** Strictly read-only memory management and post-`19E` concurrency/buffer audit (zero source modifications performed; Phase 2 debug-session cleanup audit pending).
- **Audit Baseline:** Branch `rebuild-after` (`d7168bab8`, diff window `06a8ff354..d7168bab8` across `44` files, `+3668 / -711`) and prebuilt release ELF [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) (`344,780 B`) / [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) (`197,280 B`) / [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map).
- **Primary Audited Files:**
  - Linker, Startup & Runtime Primitives: [`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), [`startup.S`](../../src/platform/ARIES/startup.S), [`platform.h`](../../src/platform/ARIES/include/platform/platform.h), [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h), [`system.c`](../../src/platform/ARIES/system.c), [`stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c), [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`atomic.h`](../../src/main/build/atomic.h)
  - Config Persistence, Serial Buffers, CLI & Actuators: [`config_streamer.c`](../../src/main/config/config_streamer.c), [`config_eeprom.c`](../../src/main/config/config_eeprom.c), [`serial_uart.c`](../../src/main/drivers/serial_uart.c), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`msp_serial.h`](../../src/main/msp/msp_serial.h), [`cli.c`](../../src/main/cli/cli.c), [`cli.h`](../../src/main/cli/cli.h), [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h)
  - Debug Probe, Scheduler & Verification Harness: [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`scheduler.c`](../../src/main/scheduler/scheduler.c), [`stack_check.c`](../../src/main/drivers/stack_check.c), [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh)
- **Companion Log & Predecessor Audits:**
  - Dedicated Audit Log: [`logs/dev/audit_phase1_memory_management.md`](../../logs/dev/audit_phase1_memory_management.md)
  - Predecessor Nodes: [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](12_REBUILD_AFTER_POST_DEBUG_AUDIT.md) (`A12`), [`15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md) (`A15`), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Errata 17–19`)
- **Domain Status (`2026-12-03`):** **9 Actionable Findings (`2` Critical, `3` High, `3` Medium, `1` Low)** identified across the compiled ELF, linker map, and `19E` `H19` runtime despite `0` dynamic heap allocations and `18,928 B` SRAM headroom.

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Architectural Decision / Area Audited | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **Static SRAM Layout & Zero-Heap Discipline (`aries_v3.ld`, `betaflight_ARIESV3.elf`)** | **8.0 / 10** | Zero `malloc`/`calloc`/`free`/`sbrk` linked; `.noinit` (`8,256 B`) properly preserves `persistentObjects` (`64 B`) and `eepromData` (`8,192 B`); total `MemSiz = 228,880 B` leaves `18,928 B` below `0x0023E800`. Penalized for placing `.noinit` directly beneath `.stack` without a guard band and positioning `__global_pointer$` `+12.5–13.6 KB` away from `.sbss`. |
| **Newlib Math & `errno` Runtime Linking (`ARIES.mk`, `libnosys.a`, `libm.a`, `libc.a`)** | **1.5 / 10** | Despite soft-float RV32I and bare-metal execution, `-fno-math-errno` does not suppress newlib `wf_sqrt.o` (`sqrtf`) or `strtoll`/`strtoull` from calling `__errno()` / `__getreent()`. Linking `libnosys.a(getreent.o)` (`addi a0, zero, 0`) causes negative `sqrtf` or 64-bit CLI overflow to write `33`/`34` directly to address `0x00000000` (`mcause = 7`). |
| **`H19` `BASEPRI` & Compiler Barrier Composition (`platform.h`, `atomic.h`)** | **4.0 / 10** | While MMIO `INTR_EN` solved ET1031 CSR corruption (`Erratum 15`), `__set_BASEPRI_MAX(1U)` ignores `global_disabled == 1U` and leaks `lock_depth = 1U` across `ATOMIC_BLOCK` exit inside `__disable_irq()`, permanently preventing `__enable_irq()` from restoring `INTR_EN`. Both `thejas32_atomic_exit()` and `__enable_irq()` also place `THEJAS32_MEMORY_FENCE()` *after* writing `INTR_EN`, and host tests stub `BASEPRI` out (`#if defined(UNIT_TEST)`). |
| **Config Persistence & Serial Ring Buffer Bounds (`config_streamer.c`, `config_eeprom.c`, `serial_uart.c`)** | **3.5 / 10** | `write_word()` advances `c->address += 32` without checking `EEPROM_SIZE` (`8192 B`); `isEEPROMStructureValid()` has no post-loop 4-byte check and advances `p += sizeof(storedCrc)` (`+4` pointer size instead of `+2`, overcounting `eepromConfigSize` by `+2 B` in ELF at `0x2050c4`); `uartWriteBuf()` / `uartWrite()` wrap `518–521 B` MSP frames across `UART_TX_BUFFER_SIZE = 512` without checking `txBufferTail`. |
| **Debug-Build State & Harness Hygiene (`aries_probe.c`, `scheduler.c`, `build_verify.sh`)** | **4.5 / 10** | `ARIES_PROBE_DEBUG=0` keeps `gProbe` out of release `.bss`, but enabling `ARIES_PROBE_DEBUG=1` writes raw `INTR_EN` bypassing `thejas32_intr_state` (`L341`) and feeds `lock_depth` into `mstatus`-expecting `ariesProbeRecordCsr()`. Debug commits also deleted `readSchedulerLocals()` under `#if defined(UNIT_TEST)` in `scheduler.c`, and `build_verify.sh` still rejects `rebuild-after`. |

---

## 3. Deep-Dive Critique

### What Went Wrong

#### Critical-1: Newlib `__getreent()` Stub Returns `NULL` -> Store Access Fault (`mcause = 7`) on `sqrtf` / `strtoll` / `strtoull`
1. **Compiled Machine Code Proof ([`betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) & [`betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map)):**
   - `libnosys.a(getreent.o)` is linked at `0x0022a7d8 __getreent` (`8 B`): `addi a0, zero, 0` followed by `jalr zero, 0(ra)`, unconditionally returning `NULL`.
   - Live `.text` `jal` scan confirms `__getreent` is called by `__errno` (`0x00228444`), `strtoll` (`0x002280f0`), and `strtoull` (`0x00228378`).
   - `sqrtf` (`0x00227b10`, `libm_a-wf_sqrt.o`) is called at `0x207f3c` (`acos_approx+0x30`), `0x2126c4` (`quadraticBezier+0x1d0`), `0x21d790` / `0x21dbc0` (`imuUpdateAttitude`), `0x21eaac` (`mixTable+0xa14`), and `0x221928` (`performGyroCalibration.constprop.0+0xc4`). For any input `< 0.0f` (e.g., floating-point rounding slightly below zero), `0x00227b4c` jumps to `__errno`, loads `33` (`EDOM`), and executes `sw a5, 0(a0)` (`0x00227b58`) to address **`0x00000000`**.
   - `_strtoll_l.isra.0` (`0x00228054`: `sw a5, 0(s2)` with `34` = `ERANGE`) and `_strtoull_l.isra.0` (reached from [`cli.c#L5968-L5977`](../../src/main/cli/cli.c#L5968-L5977) `cliSetVar` via `0x2272b4`/`0x227388`, alongside [`cli.c#L3063`](../../src/main/cli/cli.c#L3063) `errno = 0`) similarly write `34` to `0x00000000` on 64-bit integer overflow. *(`libm_a-wf_fmod.o` also imports `__errno` in `.map`, though `.text.fmodf` was garbage-collected at `0x00000000`.)*

#### Critical-2: `H19` `ATOMIC_BLOCK` + `__disable_irq()` Leaks `lock_depth = 1U` Forever & Lacks Pre-Unlock Barrier
1. **State Machine Deadlock ([`platform.h#L134-L165`](../../src/platform/ARIES/include/platform/platform.h#L134-L165)):**
   - `__get_BASEPRI()` returns `(lock_depth != 0U || global_disabled != 0U) ? 1U : 0U`.
   - When `__disable_irq()` sets `global_disabled = 1U` while `lock_depth == 0U`, entering any `ATOMIC_BLOCK(prio)` ([`atomic.h#L121-L122`](../../src/main/build/atomic.h#L121-L122)) calls `__set_BASEPRI_MAX(1U)`, which checks only `lock_depth == 0U` (ignoring `global_disabled`) and calls `thejas32_atomic_enter()`, raising `lock_depth` to `1U`.
   - Exiting the `ATOMIC_BLOCK` calls `__set_BASEPRI(1U)` (restoring the saved `__get_BASEPRI()` value), which does nothing because `basePri != 0U && lock_depth != 0U`. `lock_depth` remains permanently stuck at `1U`, so subsequent `__enable_irq()` ([`platform.h#L195-L199`](../../src/platform/ARIES/include/platform/platform.h#L195-L199)) never restores `THEJAS32_INTR_CTRL.INTR_EN`.
   - Host testing misses this because [`atomic.h#L44-L85`](../../src/main/build/atomic.h#L44-L85) replaces `BASEPRI` macros with `atomic_BASEPRI` under `#if defined(UNIT_TEST)`.
2. **Barrier Ordering ([`platform.h#L106-L117`](../../src/platform/ARIES/include/platform/platform.h#L106-L117), [`platform.h#L195-L199`](../../src/platform/ARIES/include/platform/platform.h#L195-L199)):**
   - `thejas32_atomic_exit()` and `__enable_irq()` emit `THEJAS32_MEMORY_FENCE()` *after* `THEJAS32_INTR_CTRL.INTR_EN = thejas32_intr_state.saved_en;` (ELF `IOHi` `0x2067ec` store then `0x2067f0` `fence`), with no compiler `"memory"` barrier before unlocking IRQs.

#### High-1: Unbounded `config_streamer` SRAM Writes & `isEEPROMStructureValid` `+4` Pointer Bug Adjacent to `.stack`
1. **Stack-Adjacent Layout ([`aries_v3.ld#L125-L144`](../../src/platform/ARIES/link/aries_v3.ld#L125-L144)):**
   - `.noinit` (`persistentObjects` `0x00235dd0`, `64 B` + `eepromData` `0x00235e10`, `8,192 B`, ending at `_enoinit = 0x00237e10`) abuts `.stack` (`_sstack = 0x00237e10.._estack = 0x00239e10`).
2. **Unchecked Writes ([`config_streamer.c#L118-L140`](../../src/main/config/config_streamer.c#L118-L140), ELF `0x002091d0`):**
   - `write_word()` resets `eepromData` only when `c->address == eepromData` (`0x2091f4`), copies 32 bytes via `uint64_t *`, and increments `c->address += 32` (`0x209230`) without bounds checking against `EEPROM_SIZE` (`8192`). Current serialized PG size (`1,765 B` across 69 groups) hides this until config streams exceed `8,192 B` or stream corruption occurs.
3. **`sizeof(storedCrc)` Pointer Over-Advance ([`config_eeprom.c#L359-L379`](../../src/main/config/config_eeprom.c#L359-L379), ELF `0x00205028`):**
   - After exiting the record loop (which bounds-checks `p + record->size >= &__config_end` at `0x20509c`), lines `370–376` read `2 B` `footer` + `2 B` `storedCrc` without checking 4 bytes remain before `0x00237e10`.
   - Line `377` writes `p += sizeof(storedCrc);` where `const uint16_t *storedCrc` is a **4-byte pointer**, producing **`0x2050c4: addi x8, x8, 6`** (`2 B` footer + `4 B` pointer) instead of `4`, overcounting `eepromConfigSize` (`0x2050d8`) by `+2 B` and permitting 1–3 byte out-of-bounds reads into `.stack` on corrupt `.noinit` SRAM.

#### High-2: `uartWriteBuf()` / `uartWrite()` Overrun `UART_TX_BUFFER_SIZE = 512` on Max MSP Frames
1. **Evidence ([`target.h#L222`](../../src/platform/ARIES/target/ARIESV3/target.h#L222), [`msp_serial.h#L112-L119`](../../src/main/msp/msp_serial.h#L112-L119), [`msp_serial.c#L381-L390`](../../src/main/msp/msp_serial.c#L381-L390), [`serial_uart.c#L471-L546`](../../src/main/drivers/serial_uart.c#L471-L546)):**
   - `UART_TX_BUFFER_SIZE` is `512` (`511 B` max free ring capacity), whereas max MSP TX frames (`MSP_PORT_OUTBUF_SIZE = 512` + `6–9 B` header) total `518–521 B`. *(Note: CLI [`cliWriteBuffer`](../../src/main/cli/cli.c#L200) is `64 B` per [`cli.h#L37`](../../src/main/cli/cli.h#L37), so CLI output does not trigger this.)*
   - When TX looks empty, `mspSerialSendFrame()` calls `serialWriteBufNoFlush()` -> `uartWriteBuf()` (ELF `0x002263a4`), whose loop `0x2263f8..0x226444` calls `memcpy` (`0x2059c0`) modulo `txBufferSize` (`0x22a2d4`) without checking `txBufferTail`, wrapping `head` over `tail` (collapsing `head == tail` or overwriting queued TX bytes, plus stripping `volatile` in `memcpy`). `uartWrite()` similarly omits a `(head + 1) % size == tail` check.

#### High-3: `ARIES_PROBE_DEBUG=1` Interrupt Mask Desync & Stale `mstatus` Telemetry
1. **Evidence ([`aries_probe.c#L341`](../../src/platform/ARIES/aries_probe.c#L341), [`aries_probe.c#L816-L849`](../../src/platform/ARIES/aries_probe.c#L816-L849), [`aries_probe.c#L1237-L1240`](../../src/platform/ARIES/aries_probe.c#L1237-L1240), [`serial_uart_aries.c#L287`](../../src/platform/ARIES/serial_uart_aries.c#L287), [`system.c#L461-L478`](../../src/platform/ARIES/system.c#L461-L478)):**
   - `aries_probe.c:341` writes `THEJAS32_INTR_CTRL.INTR_EN &= ~badMask` directly without syncing `thejas32_intr_state.saved_en` / `mirror_en`.
   - `aries_probe.c:816,849` and `serial_uart_aries.c:287,359,620` pass `thejas32_atomic_enter()`'s `lock_depth` return (`0`/`1`) into `ariesProbeRecordCsr(..., prev)` expecting raw `mstatus` (`prev & 8U == 0U`), causing false `prevDrops++` under `H19`.
   - `thejas32_disarm_peripherals_for_reset()` (`system.c:461-478`) omits stopping `THEJAS32_TIMER(2)`, and `PROBE_BC_RING_LEN` (`aries_probe.c:36`) is non-power-of-two `12U`.

#### Medium-1..3 & Low-1: Motor Hole, GP Relaxation Range, Unchecked Stack & Test Drift
1. **Medium-1 (`motorPwmDevInit` sparse index hole):** [`pwm_motor_aries.c#L391-L407`](../../src/platform/ARIES/pwm_motor_aries.c#L391-L407) uses `continue` when `!tag || !io` while counting valid `aries_motor_count`, leaving empty `aries_motors[k]` slots reachable when writing `0..aries_motor_count - 1`.
2. **Medium-2 (`__global_pointer$` vs `.sbss`):** [`aries_v3.ld#L152`](../../src/platform/ARIES/link/aries_v3.ld#L152) places `gp` at `0x00232878` while `.sbss` lies at `0x0023598c..0x00235dd0` (`+0x3114..+0x3558` from `gp`, outside signed 12-bit `[-2048, +2047]` GP-relative offsets).
3. **Medium-3 (No stack guard / `USE_STACK_CHECK` disabled):** `stackTotalSize` / `stackHighMem` are absent in `.elf`. Static frames fit inside `8,192 B` today (`mspFcProcessOutCommandWithArg` `576 B`, `printPortClaimSettings` `400 B`, `cliPeripherals` `400 B`, `printValuePointer` `304 B`, `cliParseArrayValue` `272 B`, `subTaskPidController` `176 B`, `trap_entry` `128 B`; ~`1.7 KB` release depth), but overflow silently corrupts `eepromData` first.
4. **Low-1 (Harness & `scheduler.c` drift):** Debug commits deleted `#if defined(UNIT_TEST)` `readSchedulerLocals(...)` at [`scheduler.c#L839-L853`](../../src/main/scheduler/scheduler.c#L839-L853); [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) rejects `rebuild-after` and line `58` checks `size -B` (`text+data+bss` omitting `.noinit`+`.stack` = `16,448 B`) before line `133` separately validates `_end <= 0x0023E7FF`.

---

### What Could Have Been Done Better
1. **Provide Custom Bare-Metal `__errno()` / `-fno-math-errno` Wrapper Verification:** Relying on `-ffast-math` did not stop soft-float libm calls (`sqrtf`) or libc `strtoll`/`strtoull` from resolving `__errno` -> `libnosys.a(__getreent)` (`NULL`). Checking `.map` for `libnosys.a` (`getreent.o`) and libc/libm `__errno` edges in `aries_elf_invariants_unittest.py` would have flagged this immediately.
2. **Real Host Coverage of ARIES `BASEPRI` Adapter & Upstream Stream Bounds:** Testing `platform.h` `BASEPRI` inline functions directly under `H19` (`__disable_irq()` + `ATOMIC_BLOCK`) instead of replacing them in `atomic.h` `#if defined(UNIT_TEST)` catches nesting leaks immediately.

### What Were the Good / Brilliant Parts
1. **Zero Heap Fragmentation & Disciplined In-SRAM Footprint:** Eliminating dynamic allocation entirely and stripping optional Betaflight subsystems holds `betaflight_ARIESV3.bin` at `197,280 B` with `_end = 0x00239e10` (`18,928 B` headroom below the `0x0023E800` bootloader ceiling).
2. **`H19` MMIO `INTR_EN` Architecture Eliminated Hardware CSR Pipeline Traps (`Erratum 15`):** Keeping `mstatus.MIE` constant after cold boot while synchronizing via `THEJAS32_INTR_CTRL.INTR_EN` resolved all runtime CSR corruption failures (`phase_19e_h19_mmio_intr_en_atomics.md`), leaving only localized software composition (`__set_BASEPRI_MAX`) and pre-unlock barrier ordering to tighten next.

---

## 4. Prioritized Memory Management Remediation Matrix *(Read-Only Target List)*

| Priority | Finding | Primary Fix Target(s) |
| :---: | :--- | :--- |
| **CRITICAL-1** | `libnosys.a(__getreent)` returns `NULL` -> `0x00000000` store fault in `sqrtf` / `strtoll` / `strtoull` | Provide static single-core `int *__errno(void)` / `_impure_ptr` or safe `sqrtf` wrapper + ban `getreent.o` in `aries_elf_invariants_unittest.py` |
| **CRITICAL-2** | `ATOMIC_BLOCK` inside `__disable_irq()` leaks `lock_depth = 1U`; fence after `INTR_EN` | [`platform.h#L106-L199`](../../src/platform/ARIES/include/platform/platform.h#L106-L199), real host test in `aries_atomics_unittest.cc` |
| **HIGH-1** | Unbounded `write_word()` + `isEEPROMStructureValid()` `sizeof(storedCrc)` (`+4` pointer) next to `.stack` | [`config_streamer.c#L118-L140`](../../src/main/config/config_streamer.c#L118-L140), [`config_eeprom.c#L370-L379`](../../src/main/config/config_eeprom.c#L370-L379) |
| **HIGH-2** | `uartWriteBuf()` / `uartWrite()` overrun `UART_TX_BUFFER_SIZE = 512` on `518–521 B` MSP frames | [`serial_uart.c#L471-L546`](../../src/main/drivers/serial_uart.c#L471-L546), [`msp_serial.c#L381-L390`](../../src/main/msp/msp_serial.c#L381-L390) |
| **HIGH-3** | `ARIES_PROBE_DEBUG=1` `INTR_EN` desync, `lock_depth` passed as `mstatus`, `Timer 2` reset omit | [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`system.c#L461-L478`](../../src/platform/ARIES/system.c#L461-L478) *(Phase 2 cleanup)* |
| **MEDIUM-1** | Sparse `aries_motors[i]` gap when missing intermediate pin (`continue`) | [`pwm_motor_aries.c#L391-L407`](../../src/platform/ARIES/pwm_motor_aries.c#L391-L407) |
| **MEDIUM-2** | `__global_pointer$` (`0x00232878`) `> 12 KB` away from `.sbss` (`0x0023598c..0x00235dd0`) | [`aries_v3.ld#L152`](../../src/platform/ARIES/link/aries_v3.ld#L152) |
| **MEDIUM-3** | `USE_STACK_CHECK` disabled above `.noinit` (`eepromData`) | Optional `USE_STACK_CHECK` / canary before `_enoinit` |
| **LOW-1** | `scheduler.c` missing `readSchedulerLocals()` (`UNIT_TEST`); `build_verify.sh` `rebuild` lock | [`scheduler.c#L848`](../../src/main/scheduler/scheduler.c#L848), [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) *(Phase 2 cleanup)* |
