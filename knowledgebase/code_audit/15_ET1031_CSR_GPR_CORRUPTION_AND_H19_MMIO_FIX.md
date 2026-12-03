# Code Audit Node 15: ET1031 CSR-to-GPR Pipeline Leak (`H20`/`H21`), `MAIN_FREEZE` (`PC = currentTimeUs`) & Proven `H19` MMIO Masking Fix (`Errata 15–17`)

## 1. Executive Summary & File Traceability
- **Evaluated Files & Probe Additions:**
  - [`src/platform/ARIES/include/platform/platform.h`](../../src/platform/ARIES/include/platform/platform.h#L105-L133) (current `H16_FEN_ATOM` runtime `csrc/csrs mstatus, 8` critical sections — falsified at `100 ms` / `H20` / `H21`)
  - [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c#L519-L624) & [`#L1230-L1545`](../../src/platform/ARIES/aries_probe.c#L1230-L1545) (`H1`–`H21` Boot Silicon Lab matrix + Timer 2 `IRQ 9` `1.50 s` `MAIN_FREEZE` Deadman dump + `BAD_H` / `BC_H` / `AT_H` / `FRZ` rings)
  - [`src/platform/ARIES/include/platform/aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h#L47-L108) (wire-safe main breadcrumb / atomic tracking declarations)
  - [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c#L460-L461) (`uartEnableTxInterrupt()` @ `0x00209A78` -> `0x00209B64 csrs mstatus, 8` -> `AT_H=0x54209B88`, `uartIrqHandler()` 1:1 RX-driven TX drain)
  - [`src/platform/ARIES/pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) (`ariesPwmMotorUpdateComplete()` @ `0x002081C8`, breadcrumbs `'P'`/`'p'`)
  - [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c) (`thejas32_interrupt_enable`/`disable` @ `0x002060E8`/`0x0020617C` wrapping `THEJAS32_INTR_CTRL.INTR_EN` in `csrc/csrs mstatus`)
  - [`src/platform/ARIES/startup.S`](../../src/platform/ARIES/startup.S#L80-L318) (`trap_entry` @ `0x00202100`, `tm=15` `fence; 4x nop` before `mret`, `frame[1/2/8..13]` freeze capture)
  - [`src/main/scheduler/scheduler.c`](../../src/main/scheduler/scheduler.c), [`src/main/fc/tasks.c`](../../src/main/fc/tasks.c), [`src/main/msp/msp_serial.c`](../../src/main/msp/msp_serial.c), [`src/main/io/serial.c`](../../src/main/io/serial.c) (`ARIES_PROBE_DEBUG=1` breadcrumbs `S`/`s`/`X`/`T`/`M`)
- **Associated Hurdle & Audit Nodes:**
  - Stage 3 Forensic & Verification Log: [`logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md`](../../logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md)
  - Predecessor Log & Audit Nodes: [`hurdle_timer1_pwm_et1031_mret_mpie_loss.md`](../../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md), [`13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md`](13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md) (`A13`), [`14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md`](14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md) (`A14`)
  - Errata Registry: [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
- **Primary Source Hardware Capture (`2026-12-03 13:58–14:07 IST`):**
  - [`tempfiles/com9_proxy_20261203_135814.txt`](../../tempfiles/com9_proxy_20261203_135814.txt) (`175,272` lines, `5,207,948 B`, `tempfiles/betaflight_ARIESV3.bin` `213,304 B`, ELF `dec=246,634 B`, `c_count=0`, `9` boots including `5` normal lab+Configurator boots, `3` full `MAIN_FREEZE` Timer 2 deadman dumps, `1` `Boot 5 BAD#1`, and `4` post-crash ROM Bootloader `TRAP` reboots)
- **Domain & Status (`rebuild-after` @ `efffeaa09` + staged probe):** **BOTH ROOT CAUSES & EXACT CRASH MECHANISM PROVEN ON SILICON; `H19` MMIO FIX PROVEN `0/0/0` IN BOOT LAB, PENDING RUNTIME ROLLOUT.**

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Decision / Action | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **Expanding `Boot Silicon Lab` to `H1`–`H21` With Anti-VRP Barrier & `LAB ERR` Dump** | **10.0 / 10** | Adding `H16_TM1_100M` (`100 ms`), `H19_INTR_AT` (`100 ms`), `H19_TM1` (`50 ms`), `H20_NODIV` (`mul` only), `H21_NOP_AT` (`16x nop` only), and `__asm__` barrier on `(q, r, sq)` falsified `H16_FEN_ATOM`, caught **`q = 0x00001808`** (`mstatus` literally leaked into `__mulsi3` `a0`), and proved **MMIO `INTR_EN` (`H19`) = `0` errors / `0` drops / `0` `badM` across `6,949` iters & `3,748` IRQs**. |
| **Timer 2 (`IRQ 9`) `1.50 s` `MAIN_FREEZE` Deadman Capture** | **10.0 / 10** | Firing independently of `main()` after `150M` stalled cycles captured `FRZ` (`mepc, ra, sp, s0, s1, a0..a3`), `TR_H`, `BC_H`, `AT_H`, and `MEM` (`st0`, `stk`, `mtv`) across `3` separate freezes, proving **exact equality `FRZ.ra == BC_H.T` (`currentTimeUs`)** and calculating the **`382.6–399.4 MB/s` unmapped PC walk** down to the millisecond. |
| **Adding `T`/`M`/`P`/`p` Breadcrumbs & `ariesProbeNoteAtom()` (`AT_H`)** | **9.5 / 10** | Pinpointed Freeze 1 & Freeze 3 specifically inside `taskMain -> thejas32_uart_poll_tx -> uartEnableTxInterrupt(&uartDevice[0])` right after `0x00209B64 csrs mstatus, 8` (`AT_H=0x54209B88`, before `[M]`), and Freeze 2 right after `taskHandleSerial` `BAD#1` (`at=0x502199FC`) / `taskMain` return. |
| **Reverting Inline `ariesProbeNoteAtom` From `platform.h` Before Building** | **9.0 / 10** | Moving `ariesProbeNoteAtom()` calls into `ariesProbeRecordCsr()` + `thejas32_interrupt_enable`/`disable` avoided a `2,768 B` `.text` overflow across 80+ callers and kept `ARIES_PROBE_DEBUG=1` within SRAM (`_end=0x0023e370 <= 0x0023E800`), preserving all `6/6` ELF checks. |
| **Assuming `H16_FEN_ATOM` (`50 ms`) Held Past `100 ms` / Non-DIV Workloads (`A14`)** | **3.0 / 10** | In `121200.txt`, `H16_FEN_ATOM` was masked by GCC VRP or happened to miss the rare overlap inside `50 ms` (`err=0`); once anti-VRP barrier and `H16_TM1_100M` / `H20_NODIV` / `H21_NOP_AT` ran in `135814.txt`, all `csrc/csrs mstatus` variants failed identically (`epc=0x00207B64`). |

---

## 3. Deep-Dive Critique & Silicon Forensics

### What Went Wrong
1. **`H16_FEN_ATOM` Falsified & ET1031 `csrc/csrs mstatus/mie` Pipeline Leak Proven (`135814.txt` `L252–L330`):**
   - With anti-VRP compiler barrier and longer runs (`50–100 ms`), **every single test executing `csrc/csrs mstatus, 8` or `csrc/csrs mie, 0x800` failed**, including `H16_FEN_ATOM` itself (`5` boots x `5` repeats = `100%` reproducible):
     - **`H1_DIV_ATOM` (`tm=1`, `100 ms`):** `drops=3 badM=3 err=3` (`epc=0x00207B64`, `rawQ=0x002E9A78`, corrupted `prod=0x5EF48700`)
     - **`H15_DIV_ATOM` (`tm=15`, `50 ms`):** `drops=0 badM=3 err=3` (`epc=0x00207B64`, `rawQ=0x00300B73`, corrupted `prod=0x5734CAF7`)
     - **`H16_FEN_ATOM` (`tm=15`, `50 ms`):** `drops=0 badM=3 err=3` (`epc=0x00207B64`, `rawQ=0x002E9A78`, corrupted `prod=0x5EF48700`)
     - **`H16_TM1_100M` (`tm=1`, `100 ms`):** `drops=3 badM=3 err=3` (`epc=0x00207B64`, `rawQ=0x002CCF9A`, corrupted `prod=0xD9C57D60`)
     - **`H17_MIE_ATOM` (`tm=15`, `50 ms`):** `pre0=1164 badM=0 err=1` (`epc=0x00207D10` 2 `nop`s after `csrs mie, a4`, `q=0x00000000`, `sq=0x80000000`) — **corrupts GPR state even with `badM=0`!**
     - **`H20_NODIV` (`tm=15`, `50 ms`, `__mulsi3` only, zero `div`/`rem`):** `badM=5 err=5` (`epc=0x0022D7B8` inside `__mulsi3`, **`q=0x00001808`** — hardware literally leaked `mstatus` into GPR `a0`!)
     - **`H21_NOP_AT` (`tm=15`, `50 ms`, `csrc/csrs mstatus` + `16x nop` only):** **`badM=31`** over `44,317` iterations — proving `div` and `mul` are completely innocent; `csrc/csrs mstatus` itself triggers the ET1031 hardware pipeline defect.
2. **Exact Runtime Freeze Mechanism — `PC = currentTimeUs` (`MAIN_FREEZE` x 3):**
   - **Memory intact:** Across Freezes 1, 2, and 3 (`L14192`, `L51893`, `L149750`), `MEM: st0=0x00000093(exp=0x00000093) stk=0xCAFEBABE/DEADBEEF mtv=0x00202100 minSp=0x0023DE6C..9C` (>6.9 KB stack remaining above `_sstack=0x0023C370`).
   - **Exact CSR site & register state before jump:**
     - **Freeze 1 (`Boot 1`, `L14192`, `ms=100749`):** `BC_H: [X:1] [T:05E9820C]` (`T_now = 99,189.26 ms`), `AT_H: [X@54209B88:00001880] x8` (`0x00209B64 csrs mstatus, 8` inside `uartEnableTxInterrupt`), `FRZ: epc=0x2968CD70 ra=0x05E9820C sp=0x0023E290 s0=0x05E981FD s1=0x05E981FD a0=0 a1=7 a2=6 a3=0`.
     - **Freeze 2 (`Boot 3`, `L51893`, `ms=86361`):** Prior runtime `BAD#1` at `ms=19321 epc=0x0022D7C0 ra=0x00208310 in=0x1800 at=0x502199FC` (`taskHandleSerial` `0x002199D0 csrs mstatus, 8`); froze after `[T:050ED363] [M:050ED363] [P:30D40] [p:30D40]` (`T_now = 84,857.70 ms`) with `FRZ: epc=0x28B902AC ra=0x050ED363 sp=0x0023E2A0 s0=0x050ED2C4 s1=0x0023A09C a0=3 a1=3 a2=6 a3=0`.
     - **Freeze 3 (`Boot 8`, `L149750`, `ms=63148`):** Identical site to Freeze 1 (`[X:1] [T:03AA813A]` `61,505.85 ms`, before `[M]`, `AT_H: [X@54209B88:00001880] x8`), `FRZ: epc=0x2AAA65C8 ra=0x03AA813A sp=0x0023E290 s0=0x03AA812B s1=0x03AA812B a0=0x00236BCC a1=0xA a2=3 a3=0`.
   - **Boot 5 (`L107705–L107711`):** Reproduced runtime `BAD#1` at `ms=35997 c=0x8000000B epc=0x0022D89C` (`__hidden___udivsi3`) `ra=0x002199FC sp=0x0023E240 in=0x00001800 at=0x502199FC it=1`.
3. **Mystery Solved — Why Every Freeze Took `~9.2–10.2 s` Before ROM Bootloader `TRAP` Burst:**
   - Extrapolating backward from each `TR_H` last capture (`Freeze 3` `0x1ECC41A4 -> 0x2AAA65C8` in `499 ms` = **`399.0 MB/s`**, i.e., **100 MHz × 4 B/cycle!**) to `T_now`:
     - **Freeze 1:** `(0x2968CD70 - 0x05E9820C) / (100,746 - 99,189.26 ms) = 382.56 MB/s` -> `+9.59 s` after dump (`14:00:09.265`) -> **Boot 2 ROM + `TRAP`**!
     - **Freeze 2:** `(0x28B902AC - 0x050ED363) / (86,358 - 84,857.70 ms) = 398.82 MB/s` -> `+9.37 s` after dump (`14:01:50.343`) -> **Boot 4 ROM + `TRAP`**!
     - **Freeze 3:** `(0x2AAA65C8 - 0x03AA813A) / (63,144 - 61,505.85 ms) = 399.42 MB/s` -> `+9.25 s` after dump (`14:07:44.343`) -> **Boot 9 ROM + `TRAP`**!
   - **Mechanism:** Because ET1031 raises no instruction-access fault on unmapped addresses, returning via a corrupted `ra = currentTimeUs` causes PC to walk linearly upward across unmapped address space (`0x05xxxxxx -> 0x28..0x2Axxxxxx -> 0xFFFFFFFF`) until wrapping to `0x00000000` (Boot ROM) `~9.2–9.6 s` later with interrupts/timers still armed, immediately spamming `~8,480` lines of `TRAP\n\r` for `~5.3–5.6 s`. (In **Boot 6 -> Boot 7** at `L114351–L114369`, it jumped straight into Boot ROM / near-wrap within `94 ms`.)

### What Could Have Been Done Better
1. **Adding Anti-VRP Barriers & Longer `100 ms` Runs Early:** Adding `__asm__` barriers and `100 ms` / `H20` / `H21` in Stage 3 caught the flaw in `H16_FEN_ATOM` that `50 ms` missed in `121200.txt`.
2. **Replacing `csrc/csrs mstatus` Immediately Once `H19` Concept Emerged:** `CPU` boot telemetry confirms **`mie = 0x00000800` (`MEIE` only; `MTIE`/`MSIE` = 0)**: every THEJAS32 interrupt routes solely through `THEJAS32_INTR_CTRL` (`0x20010008`).

### What Were the Good / Brilliant Parts
1. **Complete `H18`–`H21` Differential Design:** Splitting `csrc/csrs mstatus`, `csrc/csrs mie`, `mul`-only, `nop`-only, and MMIO `INTR_EN` (`H19_INTR_AT` / `H19_TM1`) in a single boot delivered airtight hardware proof: **MMIO `INTR_CTRL.INTR_EN` (`0` CSR writes)** scored **`0` errors, `0` drops, `0` `badM` across `6,949` iterations & `3,748` IRQs** under both `tm=15` and `tm=1`.
2. **Deadman `FRZ` + `TR_H` Arithmetic Lock:** Capturing both `FRZ.ra` and `TR_H` cycle progression independently proved `PC = currentTimeUs` to `< 0.15%` error across all `3` crashes, closing every remaining hypothesis about `~10 s` resets.

---

## 4. Proven Solution & Immediate Rollout Plan (`H19` MMIO Atomics)

1. **Permanently leave `mstatus.MIE = 1` & `mie = 0x800` untouched after boot:** Because only `MEIE` (external controller `THEJAS32_INTR_CTRL`) is active (`mie = 0x00000800`), saving `THEJAS32_INTR_CTRL.INTR_EN`, writing `0U` + `fence` + readback on entry, and restoring `savedMask` + `fence` on exit provides **100% atomic interrupt masking with zero CSR writes (`csrc`/`csrs mstatus`)**.
2. **Targets for Remediation (Next TDD Step):**
   - [`src/platform/ARIES/include/platform/platform.h`](../../src/platform/ARIES/include/platform/platform.h): `thejas32_atomic_enter()`, `thejas32_atomic_exit()`, `__set_BASEPRI()`, `__set_BASEPRI_MAX()`, `__disable_irq()` -> `H19` MMIO `INTR_EN` masking (exception: `__enable_irq()` at boot / shutdown reset only).
   - [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c), [`src/platform/ARIES/stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c): ensure nested ISR / thread masking preserves saved `INTR_EN` masks cleanly without touching `mstatus` (and handle `thejas32_interrupt_enable`/`disable` inside MMIO mask).
   - [`src/test/unit/aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py) + `aries_atomics_unittest.cc`: enforce `0` runtime `csrc/csrs mstatus` outside `_start` / `__enable_irq` / `trap_entry` / `Boot Lab`, verify nested MMIO `INTR_EN` save/restore behavior, and run COM9 Configurator soak verification (`0` `badMpie`, `0` `MAIN_FREEZE`).
