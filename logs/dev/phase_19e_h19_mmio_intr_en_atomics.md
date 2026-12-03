# Phase 19E (`H19` MMIO `INTR_EN` Atomics & Runtime CSR Isolation): Composable Critical Sections Eliminating ET1031 `MAIN_FREEZE` & GPR Leaks

## 1. Header & Traceability
* **Date:** 2026-12-03
* **Base Commit / Branch:** `97685a1af` + Phase 19E `H19` Implementation (Active branch: `rebuild-after`)
* **Target Silicon:** C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 `mimpid=0x80000004`, pure RV32I soft-float @ 100 MHz, `0x00202000` SRAM, `<= 242 KB` bootloader ceiling)
* **Consulted Micro-Plans, Audits & Knowledgebase Nodes:**
  * [`PLAN/01_BOOT_LINKER_AND_CORE_PRIMITIVES.md`](../../PLAN/01_BOOT_LINKER_AND_CORE_PRIMITIVES.md)
  * [`knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (Erratum 15 & Erratum 16)
  * [`knowledgebase/code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](../../knowledgebase/code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md)
  * [`logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md`](hurdle_et1031_csr_freeze_and_h19_mmio_proof.md)
* **Triple-Reference Implementation Consultation:**
  * **C-DAC VEGA SDK:** [`lib/vega-sdk/vega-sdk/bsp/include/interrupt.h`](../../lib/vega-sdk/vega-sdk/bsp/include/interrupt.h), [`lib/vega-sdk/vega-sdk/bsp/drivers/interrupt/interrupt.c`](../../lib/vega-sdk/vega-sdk/bsp/drivers/interrupt/interrupt.c)
  * **STM32 Implementation:** [`src/platform/STM32/include/platform/platform.h`](../../src/platform/STM32/include/platform/platform.h), [`logs/hardware_inspection/01_STM32_COMMON_SYSTEM.md`](../hardware_inspection/01_STM32_COMMON_SYSTEM.md)
  * **ESP32 Implementation:** [`src/platform/ESP32/include/platform/platform.h`](../../src/platform/ESP32/include/platform/platform.h), [`logs/hardware_inspection/20_ESP32_INTERRUPT_MODEL.md`](../hardware_inspection/20_ESP32_INTERRUPT_MODEL.md)

---

## 2. High-Level Executive Overview & Silicon Context

Physical hardware captures (`tempfiles/com9_proxy_20261203_135814.txt`, `9` boots) proved that VEGA ET1031 (`mimpid=0x80000004`, `mie=0x00000800`) corrupts pipeline GPR operands/results whenever runtime firmware executes CSR writes toggling `mstatus.MIE` or `mie.MEIE` under active external interrupts — causing even fenced `H16_FEN_ATOM` (`csrc/csrs mstatus, 8` + `fence; 4x nop`), `H17_MIE_ATOM`, `H20_NODIV` (`mul`-only, literal `mstatus` leak `q=0x00001808` into `a0`), `H21_NOP_AT` (`16x nop`, `badM=31`), and all 3 `MAIN_FREEZE` jumps (`FRZ.ra == currentTimeUs` -> `0xFFFFFFFF -> 0x00000000` Boot ROM `TRAP`) to fail. Conversely, keeping `mstatus.MIE = 1` and `mie = 0x800` static after cold boot while performing critical sections in MMIO via **`THEJAS32_INTR_CTRL.INTR_EN` (`0x20010008`)** (`H19_INTR_AT` / `H19_TM1`) achieved **0 errors, 0 drops, and 0 `badM`** across `6,949` iterations and `3,748` IRQs.

Switching runtime atomics from `mstatus.MIE` to `THEJAS32_INTR_CTRL.INTR_EN` introduces three subtle software hazards if implemented naively (`prev = INTR_EN; INTR_EN = 0; ...; INTR_EN = prev;`):
1. **Nested `enable`/`disable` clobber:** [`EXTIEnable`](../../src/platform/ARIES/exti_aries.c#L156-L173), [`EXTIDisable`](../../src/platform/ARIES/exti_aries.c#L187-L205), and [`thejas32_uart_poll_rx`](../../src/platform/ARIES/serial_uart_aries.c#L317-L355) (via [`uartIrqHandler`](../../src/platform/ARIES/serial_uart_aries.c#L451) suppressing noisy `PA17` `UART1`) all call `thejas32_interrupt_enable`/`disable` **inside** an outer `thejas32_atomic_enter()` / `exit()` block. Naive restore overwrites `INTR_EN`, erasing `GPIO0`/`GPIO1` or resurrecting a suppressed `PA17` storm.
2. **Hardcoded `8U` & unconditional mask in `BASEPRI`:** Prior `__set_BASEPRI(0U)` called `thejas32_atomic_exit(8U)` (bit `3 = 0x08` in `mstatus`, which in `INTR_EN` is **`THEJAS32_IRQ_SPI0`**, wiping `UART0 | TIMER0 | TIMER1`), and `__set_BASEPRI_MAX(0U)` masked IRQs even for priority `0`.
3. **`handle_trap()` & `systemReset()` desync:** Direct `INTR_EN &= ~(1UL << i)` in `handle_trap()` could be undone by a peer ISR's `atomic_exit` shadow, and `__enable_irq()` re-executing `csrs mstatus, 8` at runtime recreates the CSR hazard.

All issues were captured first as **RED** tests in TDD Step 1, approved at Step 2, resolved cleanly in [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h), [`platform.h`](../../src/platform/ARIES/include/platform/platform.h), [`system.c`](../../src/platform/ARIES/system.c), and [`aries_host_mmio.c`](../../src/test/unit/aries_host_mmio.c), verified **503/503** across 31 C++ host suites + **6/6** ELF invariants (`509/509` total), compiled cleanly into [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) (`197,280 B`, `0` RVC), and **verified on physical ARIES v3.0 silicon** in [`tempfiles/com6_proxy_20261203_163049.txt`](../../tempfiles/com6_proxy_20261203_163049.txt) (**`1,116.188 s` / `18m36s` continuous uptime, `36,465 / 36,465` MSP frames, `0` CRC errors, `0` mismatches, `345` staggered motor slider tests, manual disconnect**).

---

## 3. Unit Test Design Rationales (RED-First Step 1 -> GREEN Step 4)

* **[`src/test/unit/aries_atomics_unittest.cc`](../../src/test/unit/aries_atomics_unittest.cc)** (`AriesAtomicsH19Test`, 10 tests, linked against real `platform.h`, `system.c`, `stub_drivers.c`, `io_aries.c`):
  * Replaced legacy C++ `MockCpuState` mocks and superseded `H16_FEN_ATOM` barrier checks with 9 genuine **RED-first** tests (`Test_01`–`Test_08`, `Test_10`, plus `Test_09` `'Bef1'`/`ADC=0`) that all failed against unpatched `platform.h`/`system.c`:
  * `Test_01`–`Test_03`: Verify `thejas32_atomic_enter()` masks `INTR_EN` to `0U` with fence without altering `mstatus=0x1888` or `mie=0x800`, 3-level nesting never unmasks prematurely, and `__disable_irq()` / `__enable_irq()` protect `mstatus` once armed at cold boot. *Consequence:* eliminates `H20`/`H21` CSR GPR leaks and `MAIN_FREEZE`.
  * `Test_04`–`Test_06`: Verify `thejas32_interrupt_enable`/`disable` inside nested critical sections stay masked until outer exit and compose without overwrite (plus direct MMIO setup compatibility and `handle_trap` unhandled-IRQ `14` masking surviving peer ISR atomics). *Consequence:* prevents `PA17` break storms from resurrecting and EXTI DRDY from vanishing.
  * `Test_07`–`Test_08`: Exercise all 8 real `stub_drivers.c` `__atomic_*_4` shims inside outer locks/trap `0x1880` and verify `systemReset()`/`failureMode()` keep `INTR_EN == 0U` across subsequent atomic calls.
  * `Test_10`: Enforces source-level `H19` invariants (zero `csrc mstatus` / `csrrci`, `(mstatus & 8U)` cold-boot guard in `__enable_irq()`, `INTR_EN = 0U` + fence + `(void)INTR_EN` readback, no hardcoded `8U` in `__set_BASEPRI`, `basePri != 0U` guard in `__set_BASEPRI_MAX`, and synchronized `handle_trap` mask).
* **[`src/test/unit/aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc#L1217-L1281)** (`Test_H19_UartPollRx_SuppressionAndIdleRearmInsideAtomicSection_PreservesUart1State`): Triggers `PA17` `UART1` noise suppression inside `thejas32_uart_poll_rx()`'s `thejas32_atomic_enter()/exit()` section and then idle re-arm, verifying `INTR_EN == 0` during the lock, `mstatus == 0x1888`, `UART1` remains suppressed (`0`) on exit, and re-arms cleanly after idle ticks.
* **[`src/test/unit/aries_exti_unittest.cc`](../../src/test/unit/aries_exti_unittest.cc#L894-L950)** (`Test_H19_ExtiEnableDisableInsideOuterAtomicBlock_StaysMaskedUntilOuterExit`): Calls real `EXTIEnable` and `EXTIDisable` (`PA0`/`PA20`) inside an outer `thejas32_atomic_enter()` lock, verifying `INTR_EN == 0U` until outermost exit and exact `GPIO0`/`GPIO1` preservation.
* **Shutdown & Runtime Edge Alignments:** Updated `Runtime05`, `Runtime09`–`Runtime12` ([`aries_silicon_runtime_edge_unittest.cc`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc)), `Edge07`/`Edge12` ([`aries_bus_gpio_trap_edge_unittest.cc`](../../src/test/unit/aries_bus_gpio_trap_edge_unittest.cc)), `A2` ([`aries_pwm_motor_unittest.cc`](../../src/test/unit/aries_pwm_motor_unittest.cc)), `Test_RealSystemC`/`D4`/`D5` ([`aries_system_time_unittest.cc`](../../src/test/unit/aries_system_time_unittest.cc)), and reset checks in [`aries_msp_cli_full_protocol_unittest.cc`](../../src/test/unit/aries_msp_cli_full_protocol_unittest.cc), [`aries_msp_cli_protocol_edge_unittest.cc`](../../src/test/unit/aries_msp_cli_protocol_edge_unittest.cc), and [`aries_preflight_uart_msp_unittest.cc`](../../src/test/unit/aries_preflight_uart_msp_unittest.cc) from CSR `mstatus & 8 == 0` checks to `INTR_EN == 0U` + CSR immutability + lock persistence.
* **[`src/test/unit/aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py#L221-L397)** (`test_05` & `test_06`): Audits compiled `betaflight_ARIESV3.elf` `.text` for **0** `csrc/csrrci mstatus`, **0** unguarded/runtime `csrs mstatus, 8` (`<= 1` guarded cold-boot arm inside `<main>`/`<targetPreInit>`/`<__enable_irq>`), **0** `csrc mie` outside `<handle_trap>`, MMIO `0x20010` + `fence` + zero `mstatus` inside linked driver symbols (`thejas32_interrupt_update_bit.part.0.lto_priv.0`, `uartEnableTxInterrupt`, `__atomic_fetch_add_4`), and intact `<trap_entry>` MPIE/`mret` barriers.

---

## 4. Code Implementation Rationales

1. **Packed Lock State & Single Latch/Mask Helper ([`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L77-L85), [`platform.h`](../../src/platform/ARIES/include/platform/platform.h#L64-L185)):**
   * **Decision:** Defined `thejas32_intr_lock_state_t` (`lock_depth`, `saved_en`, `mirror_en`, `seq`, `global_disabled`) in SRAM (`.bss` via [`system.c`](../../src/platform/ARIES/system.c#L311-L313); host backing zeroed in [`aries_host_mmio.c`](../../src/test/unit/aries_host_mmio.c#L9-L27)), with unified inline primitives in `platform.h` delegating masking to `thejas32_intr_latch_and_mask_hw()`.
   * **Silicon Rationale:** On RV32I `-mcmodel=medany`, a single struct allows `-Os` to compute one PC-relative base pointer rather than 5 separate `auipc` pairs per inlined critical section. Masking writes `THEJAS32_INTR_CTRL.INTR_EN = 0U; THEJAS32_MEMORY_FENCE(); (void)THEJAS32_INTR_CTRL.INTR_EN;` matching silicon-proven `H19_INTR_AT` (`135814.txt`), where post-fence APB readback guarantees bus write completion before any critical-section instruction executes. Checking `thejas32_intr_state.seq != seq0` after `INTR_EN = 0U` closes the single-core ISR preemption window between reading `INTR_EN` and zeroing it by taking `mirror_en` from any racing ISR.
2. **One-Shot Cold-Boot CSR Arm in `__enable_irq()` & Clean `BASEPRI` (`platform.h`):**
   * **Decision:** `__enable_irq()` checks `(cur_mstatus & 8U) == 0U` before setting `mie |= 0x800` and `mstatus |= 8` (`fence; 4x nop`), and only restores `INTR_EN = saved_en` if `global_disabled != 0U`. `__set_BASEPRI()` / `__set_BASEPRI_MAX()` delegate cleanly to `lock_depth` (`basePri == 0U` exits to `0U`; `basePri != 0U` masks only if unmasked).
   * **Silicon Rationale:** Disassembly in `<main+0x1cc>` (`0x202478`..`0x2024c8`) confirms exactly one guarded cold-boot `csrs mstatus, 8` (`0x202490`) across the entire `.text` section, while preserving direct `INTR_EN` writes during boot/tests when `global_disabled == 0`.
3. **Synchronized Interrupt Bitmask & Reset Cleanup ([`system.c`](../../src/platform/ARIES/system.c#L322-L351), [`L400`](../../src/platform/ARIES/system.c#L400), [`L472-L476`](../../src/platform/ARIES/system.c#L472-L476)):**
   * **Decision:** Unified `thejas32_interrupt_enable()` / `disable()` around `thejas32_interrupt_update_bit()` updating `saved_en` + `mirror_en` + `seq++` inside `thejas32_atomic_enter()/exit()`, updated `handle_trap()`'s unhandled-IRQ path to call `thejas32_interrupt_disable((uint8_t)i)`, and wiped `saved_en`/`mirror_en` in `thejas32_disarm_peripherals_for_reset()`.
   * **Silicon Rationale:** Preserves `Hardware INTR_EN == ((lock_depth == 0 && !global_disabled) ? saved_en : 0U)` across arbitrary driver/ISR nesting while keeping `systemReset()` free of stale IRQ resurrection.

---

## 5. Expected vs. Actual Outputs

| Command / Check | Expected Metric | Observed Actual Output | Variance / Status |
| :--- | :--- | :--- | :--- |
| `make -C src/test test_aries_*_unittest` (All 31 ARIES C++ targets) | All `503` host tests pass across all 31 C++ suites after final C/H/C++ edits | **31 / 31 suites, 503 / 503 PASSED** (`6+10+12+18+24+24+12+22+6+19+18+11+5+6+12+18+13+12+20+26+29+13+16+12+28+8+24+11+18+24+26`) | **0 failures, 0 skipped** |
| `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j$(nproc)` | Clean RV32I link at `0x00202000` within `242 KB` SRAM ceiling (`_end <= 0x0023E800`) | `text=196728`, `data=552`, `bss=31600`, `dec=228880 (0x37e10)`, `.bin = 197,280 B`, `_end = _estack = 0x00239e10` | **0 errors**; `18,928 B` below `0x0023E800`; `50,528 B` below `247,808 B` `.bin` limit |
| `python3 src/test/unit/aries_elf_invariants_unittest.py` | `6/6` structural & `H19` ELF opcode invariants pass | **6 / 6 PASSED (`OK` in 0.484s)**: `0` `csrc mstatus`, `1` guarded cold-boot `csrs mstatus, 8` (`0x202490`), `0` `csrc mie` outside `handle_trap` | Exact match |
| `riscv32-esp-elf-objdump -d obj/main/betaflight_ARIESV3.elf \| grep -cE "^\s*[0-9a-f]+:\s+[0-9a-f]{4}\s+"` | Strictly `0` 16-bit RVC instructions | **`0`** (`RVC_CNT=0`) | Exact `0` |
| Physical bench test (`tempfiles/betaflight_ARIESV3.bin`, SHA-256 `ce198f96...`, capture [`com6_proxy_20261203_163049.txt`](../../tempfiles/com6_proxy_20261203_163049.txt)) | Zero `MAIN_FREEZE`/ROM reset, sustained Configurator MSP soak & staggered motor sliders | **`PASS` (`18m36s`, `1,116.188 s` span, `177,456` lines)**: `1` clean boot (`16:30:59`, fw `Dec 3 2026 14:56:37`), `2` manual Configurator WS connects (`16:31:35–16:47:51` + `16:48:05–16:49:09`), **`36,465` TX / `36,465` RX valid MSP1+MSP2 frames** (`228,056 B` TX / `1,113,025 B` RX, `0` CRC errors, `0` req/reply diffs, `0` gaps `> 1.5 s`), **`572` `MSP_SET_MOTOR` (`345` staggered M1–M4 slider commands up to `(1270,1270,1270,1370)`)**, `0` traps/panics/resets | **SILICON CONFIRMED** (manual disconnect) |

---

## 6. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Verification Method | Result |
| :---: | :--- | :--- | :---: |
| 1 | **Active Development Branch (`rebuild-after`)** | `git branch --show-current` (`rebuild-after`, base `97685a1af`); `0` edits on `master` | **PASS** |
| 2 | **Pure RV32I / Strictly `0` RVC Instructions** | `objdump -d` `grep` count `== 0` & Python `STT_FUNC` scan (`e_flags=0x0`, `rv32i_zicsr_zifencei/ilp32`) | **PASS** |
| 3 | **In-SRAM Execution Origin `0x00202000`** | `readelf -h -S` (`Entry point 0x202000`, `.text = 0x00202000`, `LMA == VMA` for `.data`) | **PASS** |
| 4 | **SRAM Footprint `<= 248 KB` (`_end <= 0x0023E800`)** | `.bin = 197,280 B`, `dec = 228,880 B`, `_end = 0x00239e10` (`18,928 B` headroom) | **PASS** |
| 5 | **Stack Depth (`8192 B`, 16B Aligned)** | `.map`: `_sstack = 0x00237e10`, `_estack = 0x00239e10` (`_stack_size = 0x2000`) | **PASS** |
| 6 | **Soft-Float ABI & Zero HW M-Ext** | `aries_elf_invariants_unittest.py` `test_02`: `0` HW FP, `0` `mul`/`div` ops | **PASS** |
| 7 | **`H19` MMIO `INTR_EN` Critical Sections (0 Runtime CSR Toggles)** | `test_06`: `0` `csrc mstatus`, `<= 1` guarded cold-boot `csrs mstatus, 8` (`0x202490`), MMIO `0x20010` + `fence` verified | **PASS** |
| 8 | **Trap Epilogue MPIE Repair & `mret` Barrier** | `test_05` & `test_06`: `bgez s1`, `0x1880` repair, `fence; 4x nop; mret` verified | **PASS** |
| 9 | **Host Regression & Real-Driver Collisions (`UART1`/`EXTI`)** | `503 / 503` host tests across `31` ARIES C++ suites PASS (`509/509` with `6` ELF checks, `0` skipped) | **PASS** |
| 10 | **Binary Staged & Relative Documentation Paths** | [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) (`197,280 B`) copied; `0` absolute paths | **PASS** |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **Replace Runtime CSR Atomics (`mstatus.MIE`) With `H19` MMIO `INTR_EN`** | **10.0 / 10** | Directly eliminates the silicon-proven ET1031 CSR-to-GPR corruption root cause (`135814.txt`: `H19` = `0/0/0` across `6,949` iters / `3,748` IRQs). |
| **Track `lock_depth` + `saved_en` + `seq` Instead of Naive `prev = INTR_EN; INTR_EN = prev`** | **10.0 / 10** | Prevents `EXTIEnable`/`EXTIDisable` and `uartIrqHandler` `PA17` suppression inside `thejas32_uart_poll_rx` from being clobbered or prematurely unmasked, and closes the single-core ISR preemption window cleanly. |
| **Pack State Into One `thejas32_intr_lock_state_t` Struct + Unified `platform.h` Code** | **9.8 / 10** | Eliminates host/`target` divergence in `platform.h` and minimizes `-mcmodel=medany` `auipc` overhead (`197,280 B` `.bin`). |
| **RED-First Suite Overhaul Eliminating `MockCpuState` & `H16` Checks** | **10.0 / 10** | Produced genuine initial RED failures across 9/10 `atomics` tests, 4/12 `runtime_edge` tests, `uart_rx`, `exti`, reset suites, and ELF `test_06` (23 `csrc mstatus` hits) before touching runtime code. |

**Three-Part Critique:**
* **What went wrong previously:** Initial tests used self-mirroring `MockCpuState` mocks and later encoded the Stage 2 `H16_FEN_ATOM` CSR model, while naive `H19` substitution would have broken nested `EXTIEnable`, `PA17` suppression inside `thejas32_uart_poll_rx()`, and `__set_BASEPRI(0)` (`8U`).
* **What could have been done better:** [`aries_atomics_unittest.cc`](../../src/test/unit/aries_atomics_unittest.cc) still validates `BASEPRI` target guards via source inspection in `Test_10` alongside runtime tests because `src/main/build/atomic.h` owns `ATOMIC_BLOCK` under `-DUNIT_TEST` (`atomic_BASEPRI`) for unrelated core tests.
* **Good / Brilliant Parts:** Tracing real callers (`exti_aries.c`, `serial_uart_aries.c`, `system.c`, `atomic.h`) during TDD Step 1 caught every nesting/overwrite/hardcoded-`8U` edge case *before* writing a single line of Step 3 code.
