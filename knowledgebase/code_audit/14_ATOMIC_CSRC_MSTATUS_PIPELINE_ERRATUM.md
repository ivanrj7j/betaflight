# Code Audit Node 14: Atomic `csrc mstatus, 8` Pipeline Hazard (`Erratum 15`), Main-Thread Freeze & `~10 s` Auto-Reset Forensics

## 1. Executive Summary & File Traceability
- **Evaluated Files:**
  - [`src/platform/ARIES/include/platform/platform.h`](../../src/platform/ARIES/include/platform/platform.h#L113-L128) (`thejas32_atomic_enter()` executing unfenced `csrc mstatus, 8`; `thejas32_atomic_exit()` executing `csrs mstatus, 8; nop x4` without leading/trailing `fence`)
  - [`src/platform/ARIES/startup.S`](../../src/platform/ARIES/startup.S#L80) (`_start` `0x00202000`, `trap_entry` `0x00202100`, `tm=15` `fence + 4x nop` before `mret` + `MPIE=0` repair present in probe path, `#else` release epilogue pending sync)
  - [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c#L460-L461) (`uartIrqHandler()` calling `uartEnableTxInterrupt()` on RX edges, exposing `IRQ 7` 1:1 tail-drain proof after main-thread freeze; `thejas32_uart_poll_rx()` `gProbeFastArmed` suppression)
  - [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c) (`thejas32_interrupt_enable`/`disable` atomic `INTR_EN` protection; `systemReset()` warm jump to `_start`)
  - [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`Boot Silicon Lab` `H5`/`H15`/`H16_FEN_ATOM`/`H17_MIE_ATOM`/`H18_NO_ATOM`, wire-safe `[HB]` ticker, `minSpSeen` stack tracker)
  - `lib/vega-bsp/bootloaders/arduflasher/flasher_arduino.bin` (`0x00200000` SRAM resident Arduino flasher whose `0x0A` banner prefix and `0x200094 -> 0x200110 -> 0x20095c` `\n\rTRAP\n\r` loop explain post-crash signatures)
- **Associated Hurdle & Audit Nodes:**
  - Hurdle Verification Log (Stage 1 & Stage 2): [`logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md`](../../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md)
  - Predecessor Audit Node: [`13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md`](13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md) (`A13`)
  - Errata Registry: [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
- **Source Hardware Captures (`2026-12-03` Afternoon D3/D4 Verification):**
  - [`tempfiles/com9_proxy_20261203_111003.txt`](../../tempfiles/com9_proxy_20261203_111003.txt) (`50,565` lines, `tm=13`: `2m 13s`, `114` staggered `cmd=214`, `103.5 s` steady `[1330,1480,1620,1750]`; mid-`cmd=116` direct jump to `0x00200000` `flasher_arduino.bin` -> `\n\rTRAP\n\r` at lines `25058–25060`)
  - [`tempfiles/com9_proxy_20261203_111624.txt`](../../tempfiles/com9_proxy_20261203_111624.txt) (`50,410` lines, `ARIES_PROBE_DEBUG=0` `Dec 3 2026 11:04:32`: `4m 40s`, `270` `cmd=214` -> freeze at `11:21:24.093` -> `+10.001 s` ROM bootloader reset at `11:21:34.094`)
  - [`tempfiles/com9_proxy_20261203_114215.txt`](../../tempfiles/com9_proxy_20261203_114215.txt) (`98,244` lines, `ARIES_PROBE_DEBUG=0` `Dec 3 2026 11:04:32`: `6m 50s`, `610` `cmd=214` -> `922 ms` stutter `$M<\x00ff` `6B -> 6B` `\x00\x00\x00\x00\x00t` -> `+9.640 s` ROM reset `Copying 250KB` -> `TRAP\n\r`)
  - [`tempfiles/com9_proxy_20261203_115554.txt`](../../tempfiles/com9_proxy_20261203_115554.txt) (`34,662` lines, `tm=15` + `[HB]` `11:39` build: `206 s`, `bad=0` / `173,945` traps, `minSp=0x0023CE3C`, `mtv=0x00202100` -> `126 ms` stutter `$M<\x00nn` `6B -> 5B` -> `+10.234 s` ROM reset)
  - [`tempfiles/com9_proxy_20261203_121200.txt`](../../tempfiles/com9_proxy_20261203_121200.txt) (`58,247` lines, `tm=15` + `[HB]` + `H15..H18` lab `Dec 3 2026 12:10:01`, `210,324 B` `.bin`: `218 s`, `bad=0` / `137,049` traps, `minSp=0x0023D0DC`, `mtv=0x00202100`; main thread froze `12:16:03.921` while `IRQ 7` drained TX 1:1 for `2.24 s` -> `+10.157 s` ROM reset `+--------------` -> `\n\rTRAP\n\r`)
- **Domain & Status (`rebuild-after`):** **STAGE 1 RESOLVED (`bad=0`); `ERRATUM 15` (`csrc mstatus, 8`) ROOT-CAUSED & `H16_FEN_ATOM` VERIFIED IN BOOT LAB, PENDING PROMOTION TO `platform.h` + SOAK CHECK FOR `~10 s` AUTO-RESET.**

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Decision / Action | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **Runtime `tm=15` + Idle-Gap `[HB]` Telemetry (`115554`, `121200`)** | **10.0 / 10** | Emitting `[HB]` strictly when `txBufferTail == txBufferHead && (UART0.UART_LSR & 0x40)` yielded zero Configurator frame corruption while proving `bad=0` across `173,945` and `137,049` traps, `minSp >= 0x0023CE3C` (`~868 B` used of `8 KB` stack), and intact `mtv=0x00202100`. |
| **4-Way `Boot Silicon Lab` `H15`–`H18` Isolation (`121200.txt`)** | **10.0 / 10** | Proved on ET1031 silicon that unfenced `csrc mstatus, 8` (`H15`: `badM=2, err=2, d-1=100` at `0x0022CC94`) and masking `mie.MEIE` (`H17`: `pre0=3175, err=1, d-1=102` at `0x0022CC8C`) both corrupt arithmetic/CSR state, whereas **`H16_FEN_ATOM`** (`fence; 4x nop` around `csrc`/`csrs mstatus, 8`) achieved **`drops=0, pre0=0, badM=0, err=0`**. |
| **Main-Thread vs. `IRQ 7` Isolation Proof (`121200.txt` lines `40997–41070`)** | **9.5 / 10** | Capturing Configurator poll bursts after `12:16:03.921` (`12B->12B`, `6B->6B`, ..., `6B->3B` `\x00\x00\xF5`) proved `thejas32_uart0_isr()` -> `uartEnableTxInterrupt()` (`serial_uart_aries.c:460–461`) stayed live under `MIE=1` while thread-mode `taskHandleSerial()` / `scheduler()` had halted. |
| **Disassembling `flasher_arduino.bin` (`0x00200000`) & Timing All `~10 s` Resets** | **9.0 / 10** | Pinpointed `0x0A` prefix + `0x200094 -> 0x200110 -> 0x20095c` (`"\n\rTRAP\n\r"`), distinguishing a direct `0x00200000` SRAM jump (`111003`) from `~10.0 s` ROM bootloader reboots (`111624` `+10.001 s`, `114215` `+9.640 s`, `115554` `+10.234 s`, `121200` `+10.157 s`) while keeping the hardware/SW reset trigger explicitly open. |
| **Testing `H16_FEN_ATOM` Only in `aries_probe.c` Instead of `platform.h`** | **3.5 / 10** | Leaving runtime `thejas32_atomic_enter()` unfenced meant `115554` and `121200` still ran production critical sections on the failing `H15` primitive, keeping the `~3.5 min` main-thread freeze active until `platform.h` and `startup.S` release paths are patched together. |

---

## 3. Deep-Dive Critique

### What Went Wrong
1. **ET1031 Hardware `Erratum 15` — Unfenced `csrc mstatus, 8` Pipeline & Operand Shadow Hazard:**
   - Earlier remediation (`A11`) guarded `csrc mstatus, 8` with `(prev_mstatus & 8U)` and placed `4x nop` **only after `csrs mstatus, 8`** (`thejas32_atomic_exit()`), leaving **`csrc mstatus, 8` in `thejas32_atomic_enter()` completely unfenced** and omitting a preceding/trailing `fence` around `csrs`.
   - Under `50 ms` (`5,000,000`-cycle) Timer 1 stress in [`com9_proxy_20261203_121200.txt`](../../tempfiles/com9_proxy_20261203_121200.txt#L328-L342):
     - **`H15_DIV_ATOM` (`csrc mstatus, 8`, unfenced, `tm=15`):** Recorded **`badM=2`** and **`err=2`**:
       ```text
       k=0x00000020 a=0x123456AC d=101 q=0x123516BC r=0x1234567D sq=0xFFD16589 epc=0x0022CC94
       ```
       Exact arithmetic forensics shows `-(0x123456AC / 100) = 0xFFD16589` — the pipeline/register state used stale **`d - 1 = 100`** instead of **`d = 101`**, failing inside `__mulsi3` check (`epc=0x0022CC94`).
     - **`H17_MIE_ATOM` (`csrc mie, 0x800; fence; 4x nop`, `tm=15`):** Proved masking `mie.MEIE` is **worse**, losing `mie.MEIE` permanently after `328` traps (`~13 ms`) for **`pre0=3175`** iterations AND still corrupting live operands (`err=1` at `epc=0x0022CC8C`): `-(0x12345726 / 102) = 0xFFD24F76`, `0x123456FC = sq * (-102)` (`d - 1 = 102` used across both `__divsi3` and `__mulsi3` while `d = 103`, `a - r = 0x123456FD`).
2. **Thread-Mode Freeze Under Live Interrupts (`121200.txt` lines `40997–41070`, `114215`, `115554`):**
   - With `Erratum 14` solved (`bad=0` across `173,945` and `137,049` traps, `minSp >= 0x0023CE3C`), sessions still stalled in thread mode (`2m 13s`–`6m 50s`):
     - In `121200`, main-thread `taskHandleSerial()` / `scheduler()` halted mid-`cmd=116` (`DISABL`) at `12:16:03.921`, while incoming Configurator polls (`12B`, `6B`, ..., `6B`) continued triggering [`uartIrqHandler()`](../../src/platform/ARIES/serial_uart_aries.c#L460-L461) -> `uartEnableTxInterrupt()` (`IRQ 7`), draining `uart0TxBuffer` **1 TX byte per RX byte** (`12->12`, `6->6`, ..., `6->3` `\x00\x00\xF5`) for `2.24 s` until empty.
     - Identical partial ISR tail-drains preceded or marked failures in `114215` (`922 ms` stutter: `$M<\x00ff` `6B -> 6B` `\x00\x00\x00\x00\x00t`) and `115554` (`126 ms` stutter: `$M<\x00nn` `6B -> 5B` `\x00\x00\x00\x00]`).
3. **`flasher_arduino.bin` Jumps & Unexplained `~10 s` ROM Bootloader Auto-Resets:**
   - `111003` (`L25058–L25060`) jumped directly to `0x00200000` (`flasher_arduino.bin`, `0x0A` + `csrw mtvec, 0x200110` -> `0x20095c` `\n\rTRAP\n\r`) mid-`cmd=116` (`$M>YtARM;FAILSAFE;`).
   - All four subsequent crashes (`111624` `+10.001 s`, `114215` `+9.640 s`, `115554` `+10.234 s`, `121200` `+10.157 s`) cold-rebooted into the ROM Bootloader (`0x00001000` -> `Copying 250KB` / `+--------------` -> `TRAP\n\r`) almost exactly `10 s` after thread freeze with **zero user reset press**. Whether caused by secondary register/PC corruption from runtime `H15` or an undocumented board/SoC timeout remains open until runtime `H16_FEN_ATOM` is soaked.

### What Could Have Been Done Better
1. **Symmetric Serialization on Both Critical-Section Edges (`csrc` AND `csrs`):**
   - `A11` treated CSR hazard settling as asymmetric (`csrs` only). Testing `H16_FEN_ATOM` proved ET1031 needs **`fence; 4x nop` immediately after `csrc mstatus, 8` on entry** AND **`fence` before + `4x nop; fence` after `csrs mstatus, 8` on exit**, mirroring `tm=15` (`fence; 4x nop` before `mret`).
2. **Release `#else` Parity in `startup.S`:**
   - Keeping `ARIES_PROBE_DEBUG=1` `tm=15` fixes inside `#ifdef ARIES_PROBE_DEBUG` risks forgetting the `#else` release epilogue when compiling flight builds (`ARIES_PROBE_DEBUG=0`).

### What Were the Good / Brilliant Parts
1. **Wire-Safe Idle-Gap `[HB]` & `minSpSeen` Watermarking:** Printing `[HB ...]` only when TX ring and UART LSR shift register (`0x40`) are both empty avoided protocol pollution across `340+` combined seconds while mathematically proving `H2` (stack overflow), `mtvec` corruption, and `badMpie` (`bad=0`) are NOT the cause of the `2–7 min` freeze.
2. **Exact Arithmetic Canary (`d - 1` Signature) in `Boot Silicon Lab`:** Logging `(k, a, d, q, r, sq, epc)` caught subtle operand/product corruption (`100` instead of `101`; `102` instead of `103`) that would silently scramble PID/scheduler math or return addresses on real flight silicon.
3. **`H16_FEN_ATOM` Achieving Zero Faults Across `1,249` Concurrent IRQs:** Matching `H18_NO_ATOM` (`drops=0, pre0=0, badM=0, err=0`) provides a concrete, silicon-verified primitive ready to deploy into `platform.h`.

---

## 4. Verification Matrix & Applied Stage 2 Remediation (Host + ELF Verified, Flash Pending)

| Item / Target | Prior Silicon Defect (`121200`) | Applied Remediation & Verified Result (`507/507` PASS) |
| :--- | :--- | :--- |
| **`thejas32_atomic_enter()` / `exit()` (`platform.h`)** | Ran `H15` (unfenced `csrc mstatus, 8`, `24` bare `.elf` sites) -> `badM=2, err=2` | **Implemented & Verified:** Promoted `H16_FEN_ATOM` (`fence; 4x nop` after `csrc`; `fence` + `csrs` + `4x nop; fence`); confirmed RED then GREEN in `Test_PlatformH_EnforcesH16FenAtomBarriersOnEnterAndExit`, `Test_Et1031AtomicShadowModel_RejectsH15H17AndValidatesH16Arithmetic`, `Runtime11`, and ELF `test_06`. |
| **`startup.S` `#else` Release Trap Epilogue** | `.L_rel_restore` jumped directly into `mret` without `fence; 4x nop` | **Implemented & Verified:** Added `fence; 4x nop` before `mret` + `.p2align 3` (fixing `0x202344` zero-padding); both `ARIES_PROBE_DEBUG=0` (`195,264 B` `.text`, `227,404 B` dec) and `ARIES_PROBE_DEBUG=1` (`210,944 B` `.bin`, `c_count=0`) pass `aries_elf_invariants_unittest.py` `6/6`. |
| **`systemReset()` / `systemResetToBootloader()` (`system.c`)** | Left `Timer 0` & `UART(0/1).UART_IE` armed across warm reset | **Implemented & Verified:** Extracted `thejas32_disarm_peripherals_for_reset()` stopping Timer 0/1, reading EOIs, zeroing `UART_IE` & `INTR_EN`; verified RED then GREEN in `Runtime10`. |
| **`uartIrqHandler()` (`serial_uart_aries.c`) & `~10 s` Auto-Reset** | `121200` `IRQ 7` 1:1 tail-drain under halted `taskMain()`; `~10 s` ROM reset (`OPEN`) | Verified bounded 1:1 ISR TX tail-drain in `TxDrain_NonFifoRxInterruptsDrainQueuedTxOneBytePerPollSafely`; **`tempfiles/betaflight_ARIESV3.bin` (`210,944 B`)** staged to test on physical silicon whether `H16_FEN_ATOM` eliminates the `2–7 min` freeze & `~10 s` reset. |
