# Phase 1 Memory Management Audit Log (`rebuild-after` / Post-`19E`)

- **Log ID**: `Audit-Phase1-Memory-2026-12-03` (`Code Audit Node 16`)
- **Date / Timestamp**: `2026-12-03 17:40 IST`
- **Active Branch / Commit**: `rebuild-after` @ `d7168bab8` (diff window `06a8ff354..d7168bab8`, `44` files changed, `+3668 / -711`; working tree clean, **zero code edited**)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 (`RV32I` + `Zicsr`, `100 MHz` APB, `242K` bootloader-safe SRAM ceiling `0x00202000..0x0023E7FF`)
- **Related Knowledgebase Nodes**: [`16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`](../../knowledgebase/code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md), [`15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](../../knowledgebase/code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md), [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](../../knowledgebase/code_audit/12_REBUILD_AFTER_POST_DEBUG_AUDIT.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Errata 17–19`)
- **Previous Development Log**: [`phase_19e_h19_mmio_intr_en_atomics.md`](phase_19e_h19_mmio_intr_en_atomics.md)
- **Audited Artifacts**: [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) (`344,780 B`), [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) (`197,280 B`), [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map), [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) (`197,280 B`)

---

## 1. High-Level Executive Overview

Before starting Phase 20 (`MDP_SPI_3`) or stripping temporary motor-debug scaffolding (`Phase 2`), this Phase 1 read-only audit systematically hunted memory management, stack/buffer boundary, linker-layout, newlib-runtime, and `H19` concurrency bugs introduced or exposed across `06a8ff354..d7168bab8` and the full `19E` firmware image (`197,280 B` `.bin`).

Even though the binary avoids dynamic heap allocations (`malloc`/`free` absent) and sits `18,928 B` below the `0x0023E800` SRAM ceiling (`_end = 0x00239e10`), binary-level inspection across 7 audit lenses (Linker Layout, Map/Newlib Pulls, Stack Frames, Buffer Bounds, `H19` Atomics/Barriers, Probe Telemetry, and Verification Scripts) uncovered **9 concrete defects (`2` Critical, `3` High, `3` Medium, `1` Low)**:
- **Critical-1:** `libnosys.a(getreent.o)` (`__getreent`) returns `NULL`, turning negative `sqrtf()` calls or overflowing CLI `strtoll`/`strtoull` writes into `sw ..., 0(0x0)` (`mcause = 7`).
- **Critical-2:** Exiting an `ATOMIC_BLOCK` inside `__disable_irq()` permanently leaks `lock_depth = 1U` in [`platform.h`](../../src/platform/ARIES/include/platform/platform.h#L134-L165), preventing `__enable_irq()` from restoring `INTR_EN`; unlock fences also run *after* restoring `INTR_EN`.
- **High-1..3:** Unbounded `write_word()` in [`config_streamer.c`](../../src/main/config/config_streamer.c#L118-L140), `+2 B` `sizeof(storedCrc)` pointer over-advance in [`config_eeprom.c`](../../src/main/config/config_eeprom.c#L375-L379) directly below `.stack`, unguarded TX ring wrap in [`serial_uart.c`](../../src/main/drivers/serial_uart.c#L471-L546) for `518–521 B` MSP frames (`UART_TX_BUFFER_SIZE = 512`), and `H19` desync bugs when `ARIES_PROBE_DEBUG=1`.

---

## 2. Test Coverage & Verification Gap Rationales

| Audited Gap | Condition / Mechanism Examined | Expected Protection vs. Current Gap | Real-World Flight / Silicon Consequence |
|---|---|---|---|
| **Bare-Metal `libnosys.a` & `errno` Writes** | Calling `sqrtf(x < 0.0f)` (`imuUpdateAttitude`, `mixTable`, `acos_approx`, `quadraticBezier`, `performGyroCalibration`) or CLI `set` `strtoll`/`strtoull` overflow. | `-fno-math-errno` / custom `__errno()` should guarantee `errno` points to valid `.bss` or is never dereferenced. Today `libnosys.a(__getreent)` returns `0x00000000` (`addi a0, zero, 0`). | Writing `EDOM` (`33`) or `ERANGE` (`34`) stores to address `0x00000000` -> hardware Store Access Fault (`mcause = 7`) mid-flight or during CLI tuning. |
| **Host `UNIT_TEST` Mock Masking `BASEPRI`** | [`atomic.h#L44-L85`](../../src/main/build/atomic.h#L44-L85) replaces platform `BASEPRI` helpers with host `atomic_BASEPRI` under `UNIT_TEST`. | Unit tests should exercise `platform.h`'s `__get_BASEPRI()`, `__set_BASEPRI()`, `__set_BASEPRI_MAX()` directly under `__disable_irq()`. | Host suite (`503/503`) passes while real targets deadlock `lock_depth = 1U` when `ATOMIC_BLOCK` runs inside `__disable_irq()`. |
| **Stack Watermark & `.noinit` Adjacency** | `.stack` (`8,192 B` `0x00237e10..0x00239e10`) abuts `.noinit` (`eepromData` ending `0x00237e10`) with `USE_STACK_CHECK` disabled. | Descending stack or ascending `config_streamer` writes should hit an explicit bounds check or canary before crossing `0x00237e10`. | Unchecked PG writes smash `.stack`, and stack excursions corrupt `eepromData` / `persistentObjects` before raising any fault. |
| **Scheduler `UNIT_TEST` & `build_verify.sh`** | [`scheduler.c#L839-L853`](../../src/main/scheduler/scheduler.c#L839-L853) dropped `readSchedulerLocals()`; [`build_verify.sh#L20,L58`](../../src/test/unit/aries/build_verify.sh#L20) enforces strict `rebuild` branch and sums `size -B` (`text+data+bss`). | Verification scripts should support `rebuild-after`, preserve upstream `UNIT_TEST` hooks, and inspect total SRAM `MemSiz`. | Fails CI/local runs on `rebuild-after` and breaks upstream `scheduler` unit tests. |

---

## 3. Audit Inspection & ELF Disassembly Rationales

1. **Linker Sections & Object Footprint ([`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), `readelf -Ws`):**
   - Verified `RAM` (`242K`: `0x00202000..0x0023E800`), `.noinit` (`0x00235dd0..0x00237e10`, `8,256 B`), `.stack` (`0x00237e10..0x00239e10`, `8,192 B`), `_end = 0x00239e10`, and `__global_pointer$ = 0x00232878` vs `.sbss` (`0x0023598c..0x00235dd0`, `+0x3114..+0x3558` from `gp`).
   - Verified top SRAM residents in `readelf -Ws` (`eepromData` `8192 B`, `valueTable` `3906 B`, `pidProfiles_{Copy,System}Array` `936 B` each, `tasks` `780 B`, `pidRuntime` `740 B`, `mspPorts` `720 B`, `gyro` `688 B`, `cmdTable` `608 B`, `mspSerialOutBuf.0`/`uart0TxBuffer`/`uart1TxBuffer`/`ioRecs` `512 B` each, `uart0RxBuffer` `256 B`).
2. **RV32I `.text` Callgraph & Opcode Decoding (`obj/main/betaflight_ARIESV3.elf`):**
   - Decoded `__getreent` (`0x0022a7d8`), `sqrtf` (`0x00227b10`), `_strtoll_l` (`0x00227e70`), and scanned every `jal ra/t0` across `.text` to confirm live callers (`acos_approx`, `quadraticBezier`, `imuUpdateAttitude`, `mixTable`, `performGyroCalibration`, `mspFcProcessOutCommandWithArg`).
   - Decoded `isEEPROMStructureValid` (`0x00205028`) confirming `0x2050c4: addi x8, x8, 6` (`sizeof(*footer)=2` + `sizeof(storedCrc)=4` on `const uint16_t *storedCrc` at [`config_eeprom.c#L377`](../../src/main/config/config_eeprom.c#L377)), `write_word` (`0x002091d0`) confirming zero upper-bound check against `eepromData + 8192`, `IOHi` (`0x00206728`) confirming `fence` (`0x2067f0`) occurs *after* writing `INTR_EN` (`0x2067ec`), and `uartWriteBuf` (`0x002263a4`) confirming unconditional modulo `txBufferHead` wrap via `memcpy` (`0x2059c0`) + `__modsi3` (`0x22a2d4`).
   - Audited worst-case RV32I function stack allocations (`addi sp, sp, -N`): `mspFcProcessOutCommandWithArg` (`576 B`), `printPortClaimSettings` (`400 B`), `cliPeripherals` (`400 B`), `printValuePointer` (`304 B`), `cliParseArrayValue` (`272 B`), `subTaskPidController` (`176 B`), `cliTasks` (`160 B`), `mixTable`/`taskHandleSerial`/`taskUpdateRxMain`/`updateRcCommands`/`printMotorMix`/`writeUnmodifiedConfigToEEPROM` (`144 B` each), `imuUpdateAttitude`/`printConfig`/`main`/`trap_entry` (`128 B` each).

---

## 4. Expected vs. Actual Verification Outputs

| Check Command / Artifact Inspected | Expected Result | Actual Observed Output | Verdict / Variance |
|---|---|---|---|
| `stat -c '%n %s' obj/main/betaflight_ARIESV3.{elf,bin} tempfiles/betaflight_ARIESV3.bin` | Synced artifacts `<= 242 KB` | `.elf = 344,780 B`; `.bin = 197,280 B`; `tempfiles/.bin = 197,280 B` | **MATCH**: `.bin` synced with `Phase 19E` (`197,280 B`). |
| `readelf -Ws` & `obj/main/betaflight_ARIESV3.map` C-runtime symbols | Zero heap allocators; zero `NULL` `errno`/`reent` sinks | Zero `malloc`/`free`/`sbrk`; **FAIL**: `libnosys.a(getreent.o)` linked at `0x0022a7d8` (`a0 = 0`), called by `__errno` (`0x00228444`), `sqrtf` (`0x00227b4c`), `strtoll`/`strtoull` | **CRITICAL-1 PROVEN**: Real flight/CLI call sites reach `sw ..., 0(0x0)`. |
| `USE_STACK_CHECK` grep & `readelf -Ws` `stackTotalSize`/`stackHighMem` | Stack canary symbols present above `.noinit` | 0 matches in `src/platform/ARIES/`; symbols absent from `.elf` | **MEDIUM-3 CONFIRMED**: `8,192 B` stack unchecked above `eepromData`. |
| `cli.h` `CLI_OUT_BUFFER_SIZE` vs `UART_TX_BUFFER_SIZE` | CLI & MSP TX buffers `<= 511 B` ring capacity | `CLI_OUT_BUFFER_SIZE = 64` (safe); `MSP_PORT_OUTBUF_SIZE = 512` + `6..9 B` frame vs `UART_TX_BUFFER_SIZE = 512` | **HIGH-2 ISOLATED**: CLI safe; max MSP frames can wrap `uartWriteBuf`. |
| Compiled ELF instructions: `isEEPROMStructureValid`, `write_word`, `IOHi`, `uartWriteBuf` | Bounded EEPROM read/write & pre-unlock `fence` | `0x2050c4: addi x8, x8, 6`; `write_word` unchecked past `0x237e10`; `IOHi` `fence` at `0x2067f0` after `0x2067ec`; `uartWriteBuf` ignores `txBufferTail` | **HIGH-1, HIGH-2 & CRITICAL-2 VERIFIED** in linked machine code. |

---

## 5. 10-Point Silicon Invariant Audit Snapshot (`betaflight_ARIESV3.elf`)

| # | Silicon Invariant | Observed Status (`d7168bab8`) | Notes |
| :---: | :--- | :--- | :--- |
| 1 | Git branch (`rebuild*`, never `master`) | **PASS (Drift in script)** | Active branch `rebuild-after`; [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) rejects `rebuild-after` (Low-1). |
| 2 | Footprint ceiling (`<= 247,808 B` / `242K`) | **PASS** | `MemSiz = 228,880 B`, `.bin = 197,280 B`, `_end = 0x00239e10` (`18,928 B` headroom). |
| 3 | Entry origin `_stext` | **PASS** | `0x00202000`. |
| 4 | Zero RVC compressed instructions | **PASS** | Enforced by `-march=rv32i_zicsr` & `Phase 19E` (`0` `c.` opcodes). |
| 5 | Zero M-extension hardware instructions | **PASS** | Enforced by `ARIES.mk` (`-march=rv32i_zicsr`). |
| 6 | Parameter group `.noinit` (`CONFIG_IN_RAM`) | **PARTIAL / ACTION REQUIRED** | `.noinit = 8,256 B` (`eepromData` `8,192 B` vs `1,765 B` PGs), **but** `write_word` unbounded & `isEEPROMStructureValid` `+6` bug (High-1). |
| 7 | Stack bounds (`8,192 B`) & `.noinit` isolation | **PARTIAL** | Static frames safe (~`1.7 KB`), **but** `USE_STACK_CHECK` disabled above `.noinit` (Medium-3). |
| 8 | Bare-metal C runtime / `errno` pointer safety | **FAIL (Action Required)** | `libnosys.a(__getreent)` returns `0x0` -> `mcause = 7` on `sqrtf` / `strtoll` / `strtoull` (Critical-1). |
| 9 | `H19` atomics / `BASEPRI` & barriers | **FAIL (Action Required)** | `__disable_irq()` + `ATOMIC_BLOCK` leaks `lock_depth = 1U`; fence follows `INTR_EN` restore (Critical-2). |
| 10 | Serial/DMA/Motor bounds & heap freedom | **PARTIAL** | `0` dynamic heap allocs; `uartWriteBuf` misses tail check (High-2); `motorPwmDevInit` `continue` hole (Medium-1). |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

| Audited Area / Finding | Score (0–10) | Rationale |
| :--- | :---: | :--- |
| **Static Memory Budget & Zero-Heap Architecture** | **8.0 / 10** | Clean static sizing (`228,880 B` total `MemSiz`), `.noinit` retention, and `18,928 B` headroom below `0x0023E800`; docked for unchecked `.noinit`/`.stack` boundary and `.sbss` outside `gp` range. |
| **C Library `errno` & Soft-Float Guarding** | **1.5 / 10** | Leaving `libnosys.a(__getreent)` (`NULL`) active alongside `sqrtf` (`libm_a-wf_sqrt.o`) and `strtoll`/`strtoull` creates silent `NULL` store traps (`mcause = 7`) reachable during IMU/mixer rounding dips or CLI overflow. |
| **`H19` `BASEPRI` Nesting & Fence Placement** | **4.0 / 10** | MMIO `INTR_EN` elimination of CSR toggles (`19E`) was a major win, yet `__set_BASEPRI_MAX()` leaks `lock_depth = 1U` inside `__disable_irq()` and unlocks before `fence`. |
| **EEPROM Streamer & UART TX Ring Bounds** | **3.5 / 10** | Unbounded `write_word()`, upstream `sizeof(storedCrc)` (`+4` pointer) bug, and missing `uartWriteBuf()` tail guard leave latent corruption paths when limits are approached. |
| **Audit Coverage & Disassembly Grounding** | **9.5 / 10** | Combining `.map` archive cross-references, `readelf -Ws`, live `.text` `jal` traces, and RV32I instruction decoding eliminated speculation without touching source files. |

### 3-Part Critique
- **What Went Wrong Previously:** Relying on `-ffast-math` to avoid newlib `errno`, mocking `BASEPRI` away under `UNIT_TEST`, and shipping upstream `config_eeprom.c` / `config_streamer.c` / `serial_uart.c` assumptions into non-MMU single-SRAM silicon left latent traps (`0x0` `errno` writes, stack-adjacent `.noinit` overflows, `518 B` MSP wrap) undetected by unit tests.
- **What Could Have Been Done Better:** Adding ELF `.map` assertions against `libnosys.a(getreent.o)` / `__errno` in `aries_elf_invariants_unittest.py` and exercising `platform.h` `BASEPRI` wrappers under `H19` in host tests would have caught Critical-1 and Critical-2 at build time.
- **What Were the Good / Brilliant Parts:** Zero dynamic heap (`malloc`/`free` completely excluded), clean static allocation visibility in `readelf`/`map`, and the `H19` MMIO `INTR_EN` design reducing interrupt synchronization bugs to a clean, easily patchable state-machine fix.
