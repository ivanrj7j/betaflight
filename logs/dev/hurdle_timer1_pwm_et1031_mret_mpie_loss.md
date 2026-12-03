# Silicon Hurdle Verification Log: Timer 1 PWM + UART0 Overlap (`mret` `MPIE=0` Trap Latch, `Erratum 15` `csrc mstatus` Pipeline Hazard & Main-Thread Freeze)

- **Log ID**: `Hurdle-2026-12-03` (`A13` Stage 1 + `A14` Stage 2 Addendum)
- **Date / Time**: `2026-12-03 10:47 IST` (Stage 1); updated `2026-12-03 12:30 IST` (Stage 2 `tm=15`, `H15`–`H18` Lab, Main-Thread vs ISR Isolation & `~10 s` Auto-Reset Forensics)
- **Active Branch**: `rebuild-after` (branched from `rebuild` @ `06a8ff354`; `HEAD` = `c8ed0d4ec` + uncommitted no-gyro disarmed motor test support + D3 diagnostic `aries_probe.c` / `startup.S` `tm=15` updates)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 (`RV32I` + `Zicsr`, `-march=rv32i_zicsr`, `100 MHz` APB, SRAM `0x00202000`–`0x0023E7FF`)
- **Related KB Nodes**: [`13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md`](../../knowledgebase/code_audit/13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md), [`14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md`](../../knowledgebase/code_audit/14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md), [`11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md`](../../knowledgebase/code_audit/11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md), [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](../../knowledgebase/code_audit/12_REBUILD_AFTER_POST_DEBUG_AUDIT.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
- **Primary Physical Captures (Stage 1 Morning)**:
  - [`com9_proxy_20261203_102129.txt`](../../tempfiles/com9_proxy_20261203_102129.txt) (`ARIES_PROBE_DEBUG=1`, `Dec  3 2026 10:19:04`, 5m09s run crashing during motor sliders)
  - [`com9_proxy_20261203_100907.txt`](../../tempfiles/com9_proxy_20261203_100907.txt), [`com9_proxy_20261203_101058.txt`](../../tempfiles/com9_proxy_20261203_101058.txt), [`com9_proxy_20261203_101350.txt`](../../tempfiles/com9_proxy_20261203_101350.txt) (`ARIES_PROBE_DEBUG=0`, `Dec  2 2026 17:22:56`, 3.9–4.9s freezes with 0 motor commands)
  - [`com9_proxy_20261128_155027.txt`](../../tempfiles/olderfiles/com9_proxy_20261128_155027.txt) (`Nov 28` 5m49s baseline pass without `writeDisarmedMotors()`)
- **Primary Physical Captures (Stage 2 Afternoon — D3/D4 Probe & Clean Verification)**:
  - [`com9_proxy_20261203_111003.txt`](../../tempfiles/com9_proxy_20261203_111003.txt) (`ARIES_PROBE_DEBUG=1`, `tm=13`, 2m13s soak, direct jump to `flasher_arduino.bin` `0x00200000`)
  - [`com9_proxy_20261203_111624.txt`](../../tempfiles/com9_proxy_20261203_111624.txt) & [`com9_proxy_20261203_114215.txt`](../../tempfiles/com9_proxy_20261203_114215.txt) (`ARIES_PROBE_DEBUG=0`, `Dec 3 2026 11:04:32`, 4m40s and 6m50s staggered slider soaks -> freeze -> `~10 s` ROM bootloader reset)
  - [`com9_proxy_20261203_115554.txt`](../../tempfiles/com9_proxy_20261203_115554.txt) (`ARIES_PROBE_DEBUG=1`, `tm=15` + `[HB]`, `11:39` build, `206 s` soak, `bad=0`, `173,945` traps -> freeze -> `+10.23 s` ROM reset)
  - [`com9_proxy_20261203_121200.txt`](../../tempfiles/com9_proxy_20261203_121200.txt) (`ARIES_PROBE_DEBUG=1`, `tm=15` + `[HB]` + `H15`–`H18` lab, `Dec 3 2026 12:10:01`, `210,324 B` `.bin`, `218 s` soak, `bad=0`, `137,049` traps -> main-thread freeze with `IRQ 7` TX 1:1 drain alive -> `+10.16 s` ROM reset)

---

## 1. High-Level Executive Overview

During bench bringup of motor slider testing without an attached SPI0 gyro (enabled via `writeDisarmedMotors()` in [`tasks.c`](../../src/main/fc/tasks.c#L155-L160) and [`mixer.c`](../../src/main/flight/mixer.c#L98-L117)), two distinct disconnect failure modes emerged across Dec 2–3 physical hardware tests with nothing physically attached to the ARIES v3.0 pins:

1. **Non-probe build (`ARIES_PROBE_DEBUG=0`, `Dec  2 2026 17:22:56`):** Configurator sessions froze in `6–62 s` on Dec 2 ([`172744`](../../tempfiles/olderfiles/com9_proxy_20261202_172744.txt)–[`180804`](../../tempfiles/olderfiles/com9_proxy_20261202_180804.txt)) and froze consistently in **`3.9–4.9 s`** on Dec 3 ([`100907`](../../tempfiles/com9_proxy_20261203_100907.txt), [`101058`](../../tempfiles/com9_proxy_20261203_101058.txt), [`101350`](../../tempfiles/com9_proxy_20261203_101350.txt)) with **zero** `cmd=214` motor slider traffic, stopping UART TX **mid-packet** (`14/33 B` in `101058`, `4/15 B` in `101350`).
2. **Instrumented probe build (`ARIES_PROBE_DEBUG=1`, `Dec  3 2026 10:19:04`, [`com9_proxy_20261203_102129.txt`](../../tempfiles/com9_proxy_20261203_102129.txt)):** Ran cleanly for **`5m09s`** (`175,960` traps), survived Master-slider `cmd=214` motion (`10:22:05`–`10:22:32`), and then permanently lost `mstatus.MIE` at **`ms = 369,457`** (`10:27:43.16`) the moment individual motor sliders staggered the 4 PWM falling edges (`1770 / 1320 / 1970 / 1340`).

The probe flight recorder proved the exact silicon root cause of the 5-minute crash (`Erratum 14`): when an asynchronous external interrupt (`mcause = 0x8000000B`) preempts right across an `mret` (or `csrs mstatus, 8`) `MIE` `0 -> 1` transition, VEGA ET1031 latches **`mstatus.MPIE = 0` (`0x00001800`)** on trap entry (`badMpie=1`), causing `mret` to permanently disable global interrupts (`MIE = 0`) because [`startup.S`](../../src/platform/ARIES/startup.S#L180-L211) skips restoring `MPIE` on async interrupts. Meanwhile, the earlier `ARIES_PROBE_DEBUG=0` mid-packet TX halt (`101058` / `101350`) remains an open discrepancy because `taskMain()` stopped draining `uartPollTx()`, whereas `taskMain()` stayed alive in `102129`.

---

## 2. Historical & Session Timeline Comparison

| Capture | Build / Config | `Timer 1` (`IRQ 8`) Load | `cmd=214` Sliders | Observed Runtime & Mode of Failure |
| :--- | :--- | :--- | :--- | :--- |
| [`com9_proxy_20261128_155027.txt`](../../tempfiles/olderfiles/com9_proxy_20261128_155027.txt) | `Nov 28` (`ARIES_PROBE_DEBUG=0`, no `writeDisarmedMotors()`) | `0 Hz` (inactive without gyro) | `0` | **PASS (`5m49s`):** `10,743` TX / `7,115` RX MSP packets, closed manually. |
| [`172744`](../../tempfiles/olderfiles/com9_proxy_20261202_172744.txt)..[`180804`](../../tempfiles/olderfiles/com9_proxy_20261202_180804.txt) | `Dec 2 17:22:56` (`ARIES_PROBE_DEBUG=0` + `writeDisarmedMotors()`) | `~333–400 Hz` continuous + motor edges | `81–512` | Disconnected after `6–62 s` across runs. |
| [`100907`](../../tempfiles/com9_proxy_20261203_100907.txt), [`101058`](../../tempfiles/com9_proxy_20261203_101058.txt), [`101350`](../../tempfiles/com9_proxy_20261203_101350.txt) | `Dec 2 17:22:56` (`ARIES_PROBE_DEBUG=0` + `writeDisarmedMotors()`, bare board) | `~333–400 Hz` continuous (`1000 µs`) | `0` | Froze in **`3.9–4.9 s`**; TX truncated mid-packet in `101058` (`cmd=150` `14/33 B`) and `101350` (`cmd=110` `$M>\t` `4/15 B`). Subsequent `cmd=1` reconnects received 0 bytes. |
| [`com9_proxy_20261203_102129.txt`](../../tempfiles/com9_proxy_20261203_102129.txt) | `Dec 3 10:19:04` (`ARIES_PROBE_DEBUG=1` + `writeDisarmedMotors()`, bare board) | `32,814` IRQs in `81 s`; `126,552` IRQs in `369 s` | `679` lines (`10:22:05` Master; `10:27:43` Individual) | **Ran `5m09s`:** False `MIE_LOST` dump at `ms=81,205`; real `BAD_T` (`badMpie=1`, `0x00001800`) at **`ms=369,457` (`10:27:43.16`)** killed all IRQs; `main()`/`serial()` kept running `6 s` (`pollDR=102`), Configurator closed at `10:27:48.302`, `[PROBE DUMP]` printed cleanly at `ms=375,420`. |

---

## 3. Forensic Hardware Evidence (`102129.txt` + Disassembly)

### 3.1 Boot Silicon Lab: `H1_DIV_ATOM` vs `H5_DIV_ATOM` (`4x nop` Verification)

In [`com9_proxy_20261203_102129.txt`](../../tempfiles/com9_proxy_20261203_102129.txt#L325-L331), the first silicon test of `4x nop` after `csrs mstatus, 8` (`platform.h`) showed:
- **`H5_DIV_ATOM` (`tm=5`, skips `csrw mepc, a0` and `csrs mstatus, 0x1800` on async IRQ):** `drops=0`, `err=0` across `1,347` iterations / `499` IRQs.
- **`H1_DIV_ATOM` (`tm=1`, executes `csrw mepc, a0`, skips `csrs mstatus, 0x1800`):** STILL failed once at iteration `it0=20`:
  ```text
  [SILICON LAB] H1_DIV_ATOM tm=1 cyc=2000101 it=1347 ent=499 tr=499 irqs=499 drops=1(noE=0,pend=0) pre0=0 err=1(k=0x00000020 ...) it0=20 f(e=7,t=7,i=7) m=0x00001800 hw(c=0x8000000B,epc=0x00223C68,tv=0x00000000,st=0x00000000,rw=0x00000000)
  ```
- Disassembly of `obj/main/betaflight_ARIESV3.elf` around `0x00223C68` (`labRunTimer1Case`):
  ```asm
  223c60: csrs mstatus, 8
  223c64: nop
  223c68: nop   <-- IRQ trapped here (2nd nop in 4x nop shadow!), exiting with m=0x00001800 and k=0x20 arithmetic error
  223c6c: nop
  223c70: nop
  ```
- **Takeaway:** `4x nop` prevents normal-mode GPR clobber under `tm=5`, **but** ET1031 still exhibits a `csrs mstatus, 8` pending-IRQ boundary hazard when `trap_entry` runs `csrw mepc, a0` (`tm=1`).

### 3.2 False-Positive `MIE_LOST` Dump at `ms = 81,205` (`10:22:54.906`)

At [`com9_proxy_20261203_102129.txt#L13307-L13365`](../../tempfiles/com9_proxy_20261203_102129.txt#L13307-L13365):
- `[PROBE DUMP] reason=MIE_LOST ms=81205 arg=0x6C0D1A0`
- `TRIG : site=l caller=0x00206F60 lastOk=H@0x00213408` -> `0x00206F60` resolves to `uartIngestRxByte+0x60` calling `millis()` -> `probeMarkRxTraffic()`.
- `TRAP : cnt=53664 ent=53664 badMpie=0 csr=T@15666 0x00001880->0x00001880`.
- Because [`thejas32_uart_poll_rx()`](../../src/platform/ARIES/serial_uart_aries.c#L317-L354) enters `thejas32_atomic_enter()` (`MIE=0`) before calling `uartIrqHandler()`, invoking `millis()` inside `uartIngestRxByte()` tripped `ariesProbeCheckMieInline('l', ...)` intentionally while `MIE=0`. Although `thejas32_atomic_exit()` restored `MIE=1` immediately and the session continued for another ~4m50s (`ok = 2690 -> 7306`), `gProbe.mieLostDumped = true` remained latched and masked any subsequent real `MIE` loss alert.

### 3.3 Fatal `BAD_T` (`idx = 175960`, `badMpie = 1`) During Staggered Motor Sliders (`10:27:43`)

1. **Master slider vs. Individual sliders:**
   - At `10:22:05` (`L3190–3499`), all 4 channels in `cmd=214` were equal (`FC 03` x4, `00 05` x4). [`thejas32_pwm_timer1_isr()`](../../src/platform/ARIES/pwm_motor_aries.c#L120-L129) grouped all 4 motors into **1 Timer 1 ISR** per frame (`DEADLINE_GROUPING_THRESHOLD_CYCLES = 100`).
   - At `10:27:43.021–43.155` (`L44254–44288`), individual sliders differed (`EA 06` = 1770, `28 05` = 1320, `B2 07`..`D0 07` = 1970..2000, `3C 05` = 1340), requiring **4 staggered Timer 1 IRQs per PWM frame** simultaneously with Configurator MSP RX/TX bursts.
2. **Exact trap trace ([`com9_proxy_20261203_102129.txt#L44675-L44689`](../../tempfiles/com9_proxy_20261203_102129.txt#L44675-L44689)):**
   ```text
   TRAP : cnt=175961 ent=175961 badMpie=1 csr=P@47736 0x00001800->0x00001800
   BAD_T: idx=175960 ms=41777 c=0x8000000B epc=0x00203F00 in=0x00001800 out=0x00001800 csr=T:0x00001808
   TR_H : ... [41776:I0B@00203F00:00001880->00001880] [41777:I0B@00203F00:00001800->00001800]
   ```
   Disassembly around `0x00203F00` in `<main>` (`scheduler()`):
   ```asm
   203ef0: jal   2058e0 <micros>
   203ef4: lbu   a5, 0(s8)
   203ef8: sw    a0, 28(sp)
   203efc: sw    a5, 12(sp)
   203f00: beqz  a5, 2043a0 <main+0x2098>
   ```
   - Zero CSR writes exist near `0x00203F00`, and `badTrapCsrSite = 'T'` with `badTrapCsrPre = 0x00001808` proves `MIE` was `1` prior to the trap.
   - Consecutive traps `#175959` (`ms16 = 41776`, `0x1880 -> 0x1880`) and `#175960` (`ms16 = 41777`, `0x1800 -> 0x1800`) both landed on the **exact same 4-byte instruction `0x00203F00`**, proving Trap `#175960` triggered **at the `mret` return of Trap `#175959`** when another IRQ (`Timer 1` or `UART0`) was already pending across the millisecond tick boundary.
3. **Post-trap starvation (`ms = 369,457 -> 375,420`):**
   - Because `startup.S` (`tm=5`) skips `csrs mstatus` on async interrupts (`mcause < 0`), `mret` copied hardware's corrupted `MPIE = 0` into `MIE = 0`.
   - For the next ~6 seconds (`ms16 = 41777 -> 47736`):
     - `CTRL : INTR_EN=0x00000183 RAW=0x00007D00 STAT=0x00000100 mstatus=0x00001800 mie=0x00000800` (IRQ 8 Timer 1 stuck pending in `STAT`, blocked by CPU `MIE=0`).
     - `SCHED: main=355009 serial=37008 irq0=49443 irq7=8 irq8=126552` (`main()` & `serial()` stayed alive; `cnt` stayed frozen at `175961`).
     - `U0RX : isr=49443 ... pollT=37008 pollDR=102`, `RX_H : P:46(61) P:1E(61) P:FD(61)...` (`100 Hz` polling dropped ~90% of `cmd=214`/`cmd=110` bytes because DW_apb_uart runs in `FCR=0x00` 1-byte mode, starving MSP replies until Configurator disconnected at `10:27:48.302`). Note `CLI_0x02_TRAP` was selected only because `mspCli02Cnt` (`cli02=1`) had already latched `>= 1` at boot/`ms=81205` (`ps=0`).

---

## 4. Expected vs. Actual Outcomes & Variance Analysis

| Metric / Observation | Expected Outcome (Post-A11 Baseline) | Actual Physical Outcome (`Dec 2–3`) | Variance Root Cause |
| :--- | :--- | :--- | :--- |
| Configurator soak stability with `writeDisarmedMotors()` | Indefinite soak without IRQ loss (`5m49s+`) | **Non-probe:** `3.9–62 s` TX freeze; **Probe:** `5m09s` then `MIE=0` during staggered motor sliders | Enabling Timer 1 (`IRQ 8`) at `~333–400 Hz` (`1..4` ISRs/frame) introduced high-frequency back-to-back IRQ preemption across `mret`, triggering ET1031 `badMpie=1` (`0x00001800`). Non-probe mid-TX halt remains under investigation. |
| `Boot Silicon Lab` `H1_DIV_ATOM` (`4x nop`) | `drops=0, err=0` (matching `H5_DIV_ATOM`) | **`H5_DIV_ATOM`:** `drops=0, err=0`<br>**`H1_DIV_ATOM`:** `drops=1, err=1(k=0x20)` at `0x00223C68` (`2nd nop`) | `csrw mepc, a0` (`tm=1`) inside `trap_entry` interacting with an IRQ arriving inside the `csrs mstatus, 8` shadow still corrupts `mstatus`/result once. |
| Probe `MIE_LOST` accuracy | Fires only on genuine unintended `MIE=0` | False-positive at `ms=81,205` inside `thejas32_uart_poll_rx()` (`caller=0x00206F60`, `badMpie=0`) | `uartIngestRxByte()` calls `millis()` (which invokes `ariesProbeCheckMieInline`) while `thejas32_uart_poll_rx()` holds `thejas32_atomic_enter()`. |

---

## 5. Planned Unit-Test & Fix Validation Inputs (Pre-TDD Reference)

*Implementation and TDD Step 1 unit tests are deferred to the next turn per user directive. Planned verification targets:*
1. **Trap-Entry `MPIE` Repair (`startup.S` / `aries_startup_unittest` or silicon probe check):** When `mcause < 0` (async external interrupt), ensure `MPIE` (`bit 7`, `0x80`) cannot remain `0` on trap return — either repairing `mstatus.MPIE = 1` unconditionally or conditionally when `(mstatusIn & 0x80) == 0` well before `mret`, and keeping `csrw mepc, a0` skipped on async IRQs (`tm=5` semantics verified by `H5_DIV_ATOM` `0` drops).
2. **Atomic `INTR_EN` RMW (`system.c`):** Guard `thejas32_interrupt_enable()` / `thejas32_interrupt_disable()` with `thejas32_atomic_enter()` / `thejas32_atomic_exit()` so concurrent `THEJAS32_INTR_CTRL.INTR_EN` mutations from thread mode (`ariesPwmMotorUpdateComplete`) and ISR context cannot lose bits.
3. **Probe Guard (`serial_uart_aries.c` / `aries_probe.c`):** Suppress `gProbeFastArmed` across `thejas32_uart_poll_rx()`'s atomic block (mirroring `ariesProbeRecordCsr`) so polled `uartIngestRxByte()` -> `millis()` never masks subsequent real `MIE` loss events.
4. **Non-Probe `ARIES_PROBE_DEBUG=0` Freeze Check:** Isolate whether repairing `MPIE=0` + atomic `INTR_EN` also eliminates the `3.9–4.9 s` mid-TX halt seen in `100907`/`101058`/`101350`, or whether a separate `ARIES_PROBE_DEBUG=0` bug exists.

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Evaluation Rationale |
| :--- | :---: | :--- |
| **`ARIES_PROBE_DEBUG=1` `TR_H` / `BAD_T` Flight Recorder** | **10.0 / 10** | Recording `(ms16, mcause, mepc, mstatusIn, mstatusOut)` per trap in a 16-entry ring pinpointed the exact failing trap (`idx=175960` at `0x00203F00` immediately after `idx=175959` at `0x00203F00`) and proved `badMpie=1` (`0x1800`) on real silicon. |
| **Boot Silicon Lab `H1_DIV_ATOM` / `H5_DIV_ATOM` Re-Test** | **9.5 / 10** | Directly tested the previously unverified `4x nop` hypothesis on ET1031: confirmed `H5_DIV_ATOM` (`tm=5`) reaches `drops=0, err=0` while exposing that `H1_DIV_ATOM` (`tm=1`) still drops at `0x00223C68`. |
| **Adding `writeDisarmedMotors()` in `taskMain()`** | **7.5 / 10** | Correctly unblocked motor testing without a gyro (`GPIO2` spun cleanly on bench), but running `~333–400 Hz` Timer 1 IRQs continuously exposed the `mret` / pending-IRQ `MPIE=0` silicon boundary bug during staggered motor edges and 4–5 s non-probe runs. |
| **Unprotected `millis()` Inside `thejas32_uart_poll_rx()` (`Probe`)** | **4.0 / 10** | Calling `ariesProbeCheckMieInline()` from `uartIngestRxByte()` inside `thejas32_uart_poll_rx()`'s `thejas32_atomic_enter()` fired a false `MIE_LOST` at `ms=81,205` and latched `mieLostDumped = true`, hiding the real `10:27:43` failure until `CLI_0x02_TRAP` printed 6 s later. |

### Deep-Dive Critique
- **What Went Wrong:** ET1031 hardware fails to latch `MPIE = 1` (`0x00001800`) when an async interrupt arrives at an `mret` (or `csrs mstatus, 8` under `tm=1`) transition; combined with `startup.S` skipping `mstatus` restoration on async interrupts, a single missed `MPIE` bit permanently locks `MIE = 0`. Meanwhile, non-probe builds halted TX mid-packet within `3.9–4.9 s` once continuous Timer 1 IRQs began running.
- **What Could Have Been Done Better:** Guarding `gProbeFastArmed` around `thejas32_uart_poll_rx()` (as done in `ariesProbeRecordCsr()`) would have let `MIE_LOST` fire at the exact millisecond `10:27:43.16` rather than relying on `CLI_0x02_TRAP` 6 seconds later. Checking `mstatus.MPIE` inside async `handle_trap` / `trap_entry` from day one avoids silent permanent IRQ lockouts.
- **What Were the Good / Brilliant Parts:** Preserving full trap/CSR ring history (`TR_H` + `BAD_T` + `SCHED` + `CTRL`) in `102129.txt` transformed an intermittent "5-minute motor crash" into exact instruction-level silicon evidence (`0x00203F00` back-to-back preemption -> `0x00001800`) and simultaneously confirmed `H5_DIV_ATOM` vs `H1_DIV_ATOM` at `0x00223C68`.

---

## 7. Stage 2 Addendum (Afternoon `D3`/`D4` Verification): Resolving Stage 1 & Isolating `Erratum 15` (`2026-12-03 12:30 IST`)

Following initial remediation of `Erratum 14` (`startup.S` `MPIE=0` repair + `fence` + `4x nop` before `mret`, runtime `tm=13` then `tm=15`), `thejas32_interrupt_enable`/`disable` atomicity (`system.c`), and `gProbeFastArmed` suppression across `thejas32_uart_poll_rx()` (`serial_uart_aries.c`), five additional hardware captures (`111003`–`121200`) and `Boot Silicon Lab` probe experiments (`H15`–`H18` in [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c)) completely resolved Stage 1's `4 s` / `MPIE=0` IRQ lockup **and exposed a second silicon pipeline erratum (`Erratum 15`) plus a repeatable main-thread-freeze -> `~10 s` ROM bootloader reset sequence**.

### 7.1 Stage 2 Physical Capture Matrix (`111003` – `121200`)

| Capture | Build & Mode | Runtime & `cmd=214` Load | Key Silicon Telemetry / `[HB]` Evidence | End-of-Session Failure Signature |
| :--- | :--- | :--- | :--- | :--- |
| [`com9_proxy_20261203_111003.txt`](../../tempfiles/com9_proxy_20261203_111003.txt) (`50,565` lines) | `ARIES_PROBE_DEBUG=1`, `tm=13` (`MPIE=0` repair active) | **`2m 13s`:** `114` staggered `cmd=214`, `103.5 s` steady `[1330, 1480, 1620, 1750]` | `0` false `MIE_LOST` alerts | At `11:12:42.733` (lines `25058–25060`), mid-`cmd=116` (`$M>YtARM;FAILSAFE;`) emitted `0A 0A 0D 54 52 41 50 0A 0D` (`flasher_arduino.bin` `0x00200000` -> `0x200110` `\n\rTRAP\n\r` loop) without ROM reboot |
| [`com9_proxy_20261203_111624.txt`](../../tempfiles/com9_proxy_20261203_111624.txt) (`50,410` lines) | `ARIES_PROBE_DEBUG=0` (`Dec 3 2026 11:04:32`) | **`4m 40s`:** `270` `cmd=214` (`219` staggered, `51` equal) | Survived `4m 40s` vs prior `3.9–4.9 s` non-probe stalls | Froze at `11:21:24.093`; WS closed `11:21:29.129` (`+5.04 s`); ROM Bootloader banner printed `11:21:34.094` (**`+10.001 s`** after freeze) |
| [`com9_proxy_20261203_114215.txt`](../../tempfiles/com9_proxy_20261203_114215.txt) (`98,244` lines) | `ARIES_PROBE_DEBUG=0` (`Dec 3 2026 11:04:32`) | **`6m 50s`:** `610` `cmd=214` | `922 ms` TX stutter `11:49:21.547 -> 11:49:22.469` (`6 B` `$M<\x00ff` RX -> `6 B` TX `\x00\x00\x00\x00\x00t`) | Froze after `11:49:21.547`; WS closed `11:49:27.511`; ROM Bootloader `11:49:31.187` (**`+9.640 s`** after freeze) -> `Copying 250KB` (`11:49:31.297`) -> `TRAP\n\r` (`11:49:32.311`) |
| [`com9_proxy_20261203_115554.txt`](../../tempfiles/com9_proxy_20261203_115554.txt) (`34,662` lines) | `ARIES_PROBE_DEBUG=1`, `tm=15` + `[HB]` (`11:39` build) | **`206 s`:** continuous motor + Configurator traffic | `[HB ms=205808 ent=173945 bad=0 pc=0x00000000 minSp=0x0023CE3C mtv=0x00202100]`; `126 ms` TX stutter `11:59:24.656 -> .782` (`$M<\x00nn` `6 B -> 5 B` `\x00\x00\x00\x00]`) | Post-reset Boot Lab showed `H5_DIV_ATOM` (`drops=1, m=0x00001800, epc=0x0022C9CC, err=1 k=0x20`) & `H15_DIV_ATOM` (`drops=0, err=1 k=0x20`); WS closed `11:59:30.033`; ROM Bootloader `11:59:34.890` (**`+10.234 s`**) |
| [`com9_proxy_20261203_121200.txt`](../../tempfiles/com9_proxy_20261203_121200.txt) (`58,247` lines) | `ARIES_PROBE_DEBUG=1`, `tm=15` + `[HB]` + `H15..H18` Lab (`Dec 3 2026 12:10:01`, `210,324 B` `.bin`) | **`218 s` (`12:12:33 -> 12:16:03.921`)** | `[HB ms=217984 ent=137049 bad=0 pc=0x00000000 minSp=0x0023D0DC mtv=0x00202100]`; `Boot Silicon Lab` proved `H16_FEN_ATOM` (`0` err) vs `H15`/`H17` (`err=2`/`err=1`) | Main thread froze mid-`cmd=116` (`DISABL`) at `12:16:03.921` while **`MIE=1` & `IRQ 7` TX 1:1 drain stayed alive for `2.24 s`**; WS closed `12:16:11.164`; ROM Bootloader `12:16:14.078` (**`+10.157 s`** from freeze, `+2.91 s` from WS close): `+--------------` -> `\n\rTRAP\n\r` |

### 7.2 Hypotheses Eliminated vs. Main-Thread Freeze Proof (`121200.txt`)

1. **Stage 1 (`Erratum 14` `MPIE=0` Lockup & `4 s` Non-Probe Stall) Eliminated:**
   - Wire-safe `[HB]` telemetry logged `bad=0` across **`173,945` traps** (`115554`) and **`137,049` traps** (`121200`), and non-probe builds jumped from `3.9–4.9 s` stalls to **`4m 40s`** (`111624`) and **`6m 50s`** (`114215`) under staggered `cmd=214` inputs with **`0` false `MIE_LOST`** alerts.
2. **Stack Overflow (`H2`) & `mtvec` Corruption Eliminated:**
   - Stack tracker `minSpSeen` stayed at **`0x0023CE3C`** (`115554`, `~868 B` used of `8 KB` (`0x2000`) stack) and **`0x0023D0DC`** (`121200`), well inside [`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), while `mtv=0x00202100` stayed intact (`_end=0x0023d640`).
3. **Proof That Main Thread Froze While `MIE=1` & `IRQ 7` Remained Live (`121200.txt` lines `40997–41070`):**
   - At `12:16:03.921`, `taskHandleSerial()` / `scheduler()` halted mid-reply on `cmd=116` (`DISABL`), leaving queued bytes stranded in `uart0TxBuffer`.
   - Between `12:16:04.804` and `12:16:06.156` (`2.24 s` after main-thread freeze), every Configurator poll arriving over `UART0` (`12 B -> 12 B`, `6 B -> 6 B`, `6 B -> 6 B`, ..., ending `6 B -> 3 B` `\x00\x00\xF5`) fired `thejas32_uart0_isr()` -> [`uartIrqHandler()`](../../src/platform/ARIES/serial_uart_aries.c#L460-L461) -> `uartEnableTxInterrupt()`, **draining strictly 1 buffered TX byte per incoming RX byte** until `uart0TxBuffer` emptied.
   - Matching partial ISR TX tail-drains also occurred in [`114215`](../../tempfiles/com9_proxy_20261203_114215.txt) (`922 ms` pause `11:49:21.547 -> 11:49:22.469`: `$M<\x00ff` `6 B` RX -> `6 B` TX `\x00\x00\x00\x00\x00t`) and [`115554`](../../tempfiles/com9_proxy_20261203_115554.txt) (`126 ms` pause `11:59:24.656 -> 11:59:24.782`: `$M<\x00nn` `6 B` RX -> `5 B` TX `\x00\x00\x00\x00]`).
   - **Critical Deduction:** Because `thejas32_uart0_isr()` kept executing on RX edges, CPU interrupts (`mstatus.MIE = 1`, `mie.MEIE = 1`, `INTR_EN` for IRQ 0/7) were **still enabled**—only **thread-mode execution (`taskMain` / `scheduler`) died or corrupted**.

### 7.3 `Erratum 15`: Unfenced `csrc mstatus, 8` (`thejas32_atomic_enter()`) & `mie.MEIE` Corruption (`121200.txt` lines `328–342`)

In [`com9_proxy_20261203_121200.txt`](../../tempfiles/com9_proxy_20261203_121200.txt#L328-L342), the 4-way `Boot Silicon Lab` `50 ms` (`5M`-cycle) stress test under Timer 1 IRQs (`~25 kHz`) compared four critical-section primitives inside `tm=15`:

```text
H15_DIV_ATOM tm=15 cyc=5000225 it=2707 ent=1249 tr=1249 irqs=1249 drops=0 pre0=0 badM=2 err=2(k=0x00000020 a=0x123456AC d=101 q=0x123516BC r=0x1234567D sq=0xFFD16589 epc=0x0022CC94)
H16_FEN_ATOM tm=15 cyc=5000618 it=2668 ent=1249 tr=1249 irqs=1249 drops=0 pre0=0 badM=0
H17_MIE_ATOM tm=15 cyc=5000360 it=3869 ent=328  tr=328  irqs=328  drops=0 pre0=3175 badM=0 err=1(k=0x00000020 a=0x12345726 d=103 q=0x123456FC r=0x123456FD sq=0xFFD24F76 epc=0x0022CC8C)
H18_NO_ATOM  tm=15 cyc=5000563 it=2679 ent=1249 tr=1249 irqs=1249 drops=0 pre0=0 badM=0
```

1. **Why `H15_DIV_ATOM` (Current Runtime [`platform.h`](../../src/platform/ARIES/include/platform/platform.h#L113-L128)) Failed:**
   - `thejas32_atomic_enter()` executes `csrc mstatus, 8` **with 0 trailing `nop`s**, allowing an in-flight/pending IRQ or pipeline hazard inside the CSR write shadow to corrupt live operands/results and leave `badM=2` bad trap frames: `-(0x123456AC / 100) = 0xFFD16589` (`sq` computed with stale **`d - 1 = 100`** instead of **`d = 101`**, failing `k=0x20` inside `__mulsi3` at `epc=0x0022CC94`).
2. **Why `H17_MIE_ATOM` (`csrc mie, 0x800; fence; 4x nop`) Also Failed:**
   - Not only did masking `mie.MEIE` permanently drop `mie.MEIE` after `328` traps (`~13 ms`) for **`pre0 = 3175`** iterations, it also triggered arithmetic/register corruption: `-(0x12345726 / 102) = 0xFFD24F76` (`d - 1 = 102` used for both `__divsi3` and `__mulsi3`, `prod = 0x123456FC = sq * (-102)` while `d = 103` and `a - r = 0x123456FD` at `epc=0x0022CC8C`).
3. **Why `H16_FEN_ATOM` & `H18_NO_ATOM` Passed with `0` Errors & `badM=0`:**
   - Wrapping `csrc mstatus, 8` with trailing `fence; 4x nop` AND `csrs mstatus, 8` with preceding `fence` + trailing `4x nop; fence` (`H16_FEN_ATOM`) produced **`drops=0, pre0=0, badM=0, err=0`** across `2,668` iterations and `1,249` traps—matching `H18_NO_ATOM` (`0` CSR writes, `0` errors).
   - **Why Runtime Still Crashed in `121200.txt`:** `H16_FEN_ATOM` was **only implemented inside [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) Boot Silicon Lab**, NOT yet promoted into runtime [`platform.h`](../../src/platform/ARIES/include/platform/platform.h) (`thejas32_atomic_enter()` / `exit()`), meaning every runtime `ATOMIC_BLOCK` (`micros()`, `scheduler()`, `uartPollTx()`, `ariesPwmMotorUpdateComplete()`) still executed unfenced `csrc mstatus, 8`.

### 7.4 Post-Crash Bootloader & `flasher_arduino.bin` Signatures (`~10 s` Auto-Reset Open Question)

Disassembly of `lib/vega-bsp/bootloaders/arduflasher/flasher_arduino.bin` (`0x00200000`) explains every post-freeze UART string across all sessions:
- Its string `"\n\rFLASHER\n\r"` starts with **`0x0A`** (`\n`), address **`0x200094`** runs `csrw mtvec, 0x200110`, and **`0x200110`** calls **`0x20095c`** (`puts("\n\rTRAP\n\r"); return 0;`) -> `csrw mepc, 0` -> `mret` (re-trapping endlessly if Timer 0/1 IRQs remain unmasked). Betaflight's ELF contains zero `"\n\rTRAP\n\r"` strings and only writes `mtvec` at `0x202094` ([`startup.S`](../../src/platform/ARIES/startup.S#L80)).
- **Two Distinct Post-Freeze Trajectories Observed With Zero User Reset Press:**
  1. **Direct SRAM Jump to `0x00200000` (`111003.txt` lines `25058–25060`):** Mid-`cmd=116` (`$M>YtARM;FAILSAFE;`) at `11:12:42.733`, execution jumped straight to `0x00200000` (`flasher_arduino.bin`) without a ROM cold reset, emitting `0x0A` then looping `\n\rTRAP\n\r`.
  2. **Consistent `~10.0 s` ROM Bootloader (`0x00001000`) Reboot (`111624`, `114215`, `115554`, `121200`):** Across all four remaining captures—even with zero user button press—the board cold-rebooted into the ROM Bootloader almost exactly **`10 s` after the main thread froze** (`111624`: **`+10.001 s`**; `114215`: **`+9.640 s`** -> `Copying 250KB` -> `TRAP\n\r`; `115554`: **`+10.234 s`**; `121200`: **`+10.157 s`** (`+2.91 s` after WebSocket close), `+--------------` -> `\n\rTRAP\n\r`).
- **Explicit Knowledge Boundary (Open Question):** Whether the `~10.0 s` ROM reboot is driven by an undocumented SoC/board watchdog, CP2102N/host teardown interaction, or secondary register/PC corruption caused by unfenced `csrc mstatus, 8` (`Erratum 15`) remains **OPEN** until `H16_FEN_ATOM` is promoted to `platform.h` + `startup.S` release path and soak-tested.

---

## 8. Stage 2 Remediation & TDD Verification Results (Implemented & Staged for Silicon Flash)

Following user authorization, real-code RED-first unit tests were added, verified failing **RED** against the unpatched repo (`test_06` `bad_csrc=24` sites, `Test_PlatformH_EnforcesH16FenAtomBarriersOnEnterAndExit`, `Test_Et1031AtomicShadowModel_RejectsH15H17AndValidatesH16Arithmetic`, `Test_StartupS_ReleaseEpilogueHasFenceAnd4NopsBeforeMret`, `Runtime10_SystemResetDisarmsTimer0AndBothUartInterruptEnables`, `Runtime11`), and then remediated to **GREEN**:

1. **Promoted `H16_FEN_ATOM` (`Erratum 15` Fix) into [`platform.h`](../../src/platform/ARIES/include/platform/platform.h#L105-L133):**
   - `thejas32_atomic_enter()` now executes `csrc mstatus, 8\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop`, and `thejas32_atomic_exit()` executes `fence\n\tcsrs mstatus, 8\n\tnop\n\tnop\n\tnop\n\tnop\n\tfence`.
2. **Synchronized `#else` Release Trap Epilogue & Alignment in [`startup.S`](../../src/platform/ARIES/startup.S#L264-L318):**
   - Added `fence; 4x nop` immediately before `mret` in `.L_rel_restore` (`#else` flight path, matching `.L_probe_restore_fence`) plus `.p2align 3` at the end of `trap_entry` (fixing linker `0x0000` padding flagged by `test_02` at `0x202344`).
3. **Unified Peripheral Teardown in [`system.c`](../../src/platform/ARIES/system.c#L444-L480):**
   - Added `thejas32_disarm_peripherals_for_reset()` in both `systemReset()` and `systemResetToBootloader()`, clearing `THEJAS32_TIMER(0).Control = 0U`, `(void)THEJAS32_TIMER(0).EOI`, `UART(0/1).UART_IE = 0U`, `ariesPwmEmergencyStop()`, `__disable_irq()`, and `INTR_CTRL.INTR_EN = 0U`.
4. **Full Regression & Dual-Build ELF Audit Results:**
   - **Host ARIES Suites:** **`31/31` C++ suites / `501` tests PASS (`501/501`)** + **`aries_elf_invariants_unittest.py` `6/6` PASS** = **`507/507` PASS**.
   - **`ARIES_PROBE_DEBUG=0` (Release ELF):** `text=195,264 B`, `data=552 B`, `bss=31,588 B`, `dec=227,404 B`, **`6/6` ELF tests PASS**.
   - **`ARIES_PROBE_DEBUG=1` (Staged Probe ELF/BIN):** `tempfiles/betaflight_ARIESV3.bin` = **`210,944 B`**, `text=210,382 B`, `data=560 B`, `bss=32,940 B`, `_stext=0x00202000`, `_end=0x0023d8b0 <= 0x0023E7FF`, `c_count=0`, **`6/6` ELF tests PASS** (`0.369 s`). Pending physical silicon flash to verify runtime `H15` -> `H16` parity and whether the `2–7 min` freeze & `~10 s` reset are eliminated.

---

## 9. Stage 2 Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Evaluation Rationale |
| :--- | :---: | :--- |
| **Deploying `tm=15` + Wire-Safe `[HB]` Telemetry (`115554`, `121200`)** | **10.0 / 10** | Proved `bad=0` over `173,945` and `137,049` traps, `minSp >= 0x0023CE3C` (`< 1 KB` of `8 KB` stack), and `mtv=0x00202100`, decisively eliminating stack overflow, `mtvec` corruption, and Stage 1 `MPIE=0` as the `2–7 min` freeze cause without corrupting MSP frames. |
| **4-Way `Boot Silicon Lab` `H15`–`H18` Isolation (`121200.txt`)** | **10.0 / 10** | Isolated `Erratum 15` (`csrc mstatus, 8` unfenced pipeline hazard & `mie.MEIE` drop) quantitatively: `H15` (`badM=2, err=2, d-1=100`), `H17` (`pre0=3175, err=1, d-1=102`), vs. **`H16_FEN_ATOM` (`drops=0, badM=0, err=0`)**. |
| **1:1 ISR TX Tail-Drain Deduction (`121200` `L40997–L41070`)** | **9.5 / 10** | Observing 1-byte-per-RX-poll TX emission for `2.24 s` (`12->12`, `6->6`, ..., `6->3` `\x00\x00\xF5`) after `12:16:03.921` proved `IRQ 7` and `MIE=1` stayed active while only thread-mode execution froze. |
| **Disassembling `flasher_arduino.bin` to Explain `\n\rTRAP\n\r` & `~10 s` Resets** | **9.0 / 10** | Identified `0x200094 -> 0x200110 -> 0x20095c` (`0x0A` prefix + `\n\rTRAP\n\r`), separating direct `0x00200000` jumps (`111003`) from `~10.0 s` ROM `0x00001000` reboots (`111624`, `114215`, `115554`, `121200`) without fabricating a WDT cause. |
| **Leaving `H16_FEN_ATOM` Outside Runtime `platform.h`** | **3.5 / 10** | Keeping the verified `fence + 4x nop` fix strictly in `aries_probe.c` Boot Lab left runtime `thejas32_atomic_enter()` / `startup.S` release path vulnerable to `Erratum 15`, necessitating another flash cycle once unit tests and fixes are applied. |

---

## 10. Stage 3 Superseded Verdict & Final Silicon Root-Cause Resolution (`2026-12-03 14:30 IST`)

> [!IMPORTANT]
> **SUPERSEDED BY STAGE 3 SILICON PROOF ([`hurdle_et1031_csr_freeze_and_h19_mmio_proof.md`](hurdle_et1031_csr_freeze_and_h19_mmio_proof.md) / [`15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](../../knowledgebase/code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md)):**  
> Physical capture [`com9_proxy_20261203_135814.txt`](../../tempfiles/com9_proxy_20261203_135814.txt) falsified `H16_FEN_ATOM` under anti-VRP barrier / `50–100 ms` stress (`badM=3, err=3` at `epc=0x00207B64`), exposed CSR-to-GPR leakage in `H20_NODIV` (`q=0x00001808`) and `H21_NOP_AT` (`badM=31`), solved the open `~10 s` ROM reboot across `3` `MAIN_FREEZE` dumps (`FRZ.ra == BC_H.T` `currentTimeUs` -> `382.6–399.4 MB/s` unmapped walk -> `+9.25–9.59 s` ROM Bootloader wrap), and proved **`H19` MMIO `THEJAS32_INTR_CTRL.INTR_EN` masking** (`0` errors, `0` drops, `0` `badM` across `6,949` iterations & `3,748` IRQs) is the required runtime fix.
