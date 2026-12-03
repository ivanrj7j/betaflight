# Code Audit Node 13: Timer 1 Staggered PWM + `mret` Boundary `MPIE=0` Trap Latch & Non-Probe Mid-TX Freeze (`Erratum 14`)

## 1. Executive Summary & File Traceability
- **Evaluated Files:**
  - [`src/platform/ARIES/startup.S`](../../src/platform/ARIES/startup.S#L180-L211) (`tm=5` / release async IRQ epilogue skipping `mstatus` repair when `MPIE=0`)
  - [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c#L128-L181) (`micros()`/`millis()` probe checks, [`thejas32_interrupt_enable`/`disable`](../../src/platform/ARIES/system.c#L318-L330) unprotected `INTR_EN` RMW)
  - [`src/platform/ARIES/pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c#L101-L148) & [`#L237-L292`](../../src/platform/ARIES/pwm_motor_aries.c#L237-L292) (`thejas32_pwm_timer1_isr()` staggered multi-deadline `IRQ 8` servicing & `ariesPwmMotorUpdateComplete()`)
  - [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c#L311-L357) (`thejas32_uart_poll_rx()` holding `thejas32_atomic_enter()` across `uartIngestRxByte()` -> `millis()` false `MIE_LOST`)
  - [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c#L416-L486) (`BAD_T`, `TR_H`, `ariesProbeOnMieLost`, `Boot Silicon Lab` `H1_DIV_ATOM`/`H5_DIV_ATOM`)
  - [`src/main/fc/tasks.c`](../../src/main/fc/tasks.c#L155-L160) & [`src/main/flight/mixer.c`](../../src/main/flight/mixer.c#L98-L117) (`writeDisarmedMotors()` no-gyro motor test loop at `1 kHz` driving `~333–400 Hz` Timer 1 frames)
- **Associated Hurdle & Audit Nodes:**
  - Hurdle Verification Log: [`logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md`](../../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md)
  - Predecessor Audit Nodes: [`11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md`](11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md) (`A11`), [`12_REBUILD_AFTER_POST_DEBUG_AUDIT.md`](12_REBUILD_AFTER_POST_DEBUG_AUDIT.md) (`A12`)
  - Errata Registry: [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
- **Source Hardware Captures:**
  - [`tempfiles/com9_proxy_20261203_102129.txt`](../../tempfiles/com9_proxy_20261203_102129.txt) (`ARIES_PROBE_DEBUG=1`, `Dec  3 2026 10:19:04`: `Boot Silicon Lab` `H1`/`H5_DIV_ATOM`, `ms=81,205` false `MIE_LOST`, `ms=369,457` `BAD_T` `badMpie=1` during staggered motor sliders -> `ms=375,420` `CLI_0x02_TRAP`)
  - [`tempfiles/com9_proxy_20261203_100907.txt`](../../tempfiles/com9_proxy_20261203_100907.txt), [`com9_proxy_20261203_101058.txt`](../../tempfiles/com9_proxy_20261203_101058.txt), [`com9_proxy_20261203_101350.txt`](../../tempfiles/com9_proxy_20261203_101350.txt) (`ARIES_PROBE_DEBUG=0`, `Dec  2 2026 17:22:56`: `3.9–4.9 s` mid-TX freezes with `cmd=214` count `= 0`)
  - [`tempfiles/olderfiles/com9_proxy_20261128_155027.txt`](../../tempfiles/olderfiles/com9_proxy_20261128_155027.txt) (`Nov 28` baseline `5m49s` PASS without `writeDisarmedMotors()`, `irq8 = 0`)
- **Domain & Status (`rebuild-after` @ `c8ed0d4ec` + uncommitted no-gyro motor support):** **ROOT CAUSE CONFIRMED FOR 5-MINUTE CRASH (`Erratum 14`), OPEN FOR NON-PROBE MID-TX HALT.** Physical silicon capture `102129.txt` isolated `badMpie=1` (`0x00001800`) on back-to-back IRQ preemption at `0x00203F00` across `mret`, verified `H5_DIV_ATOM` (`4x nop`, `drops=0`) vs `H1_DIV_ATOM` (`drops=1, err=1(k=0x20)` at `0x00223C68`), and revealed a separate mid-packet TX halt (`3.9–4.9 s`) under `ARIES_PROBE_DEBUG=0`.

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Decision / Action | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **Root-Cause Isolation of ET1031 `mret` Boundary `MPIE=0` Latch (`Erratum 14`)** | **10.0 / 10** | `BAD_T: idx=175960 ms=41777 epc=0x00203F00 in=0x00001800 out=0x00001800 csr=T:0x00001808` immediately after `[41776:I0B@00203F00:00001880->00001880]` proved that hardware preemption across `mret` latches `MPIE=0`, locking `MIE=0` permanently and stranding `STAT=0x00000100` (`THEJAS32_IRQ_TIMER1`). |
| **Empirical Split Test: `H1_DIV_ATOM` vs. `H5_DIV_ATOM` Under `4x nop`** | **9.5 / 10** | Closed the pending verification from [`A11`](11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md): `H5_DIV_ATOM` (`tm=5`) passed cleanly (`drops=0, err=0`), whereas `H1_DIV_ATOM` (`tm=1`, `csrw mepc, a0`) still failed once (`drops=1, err=1(k=0x20), m=0x00001800`) at `0x00223C68` (`2` `nop`s after `csrs mstatus, 8`). |
| **Bare-Board Isolation Reproducing Crash Without Attached ESCs/Motors** | **9.5 / 10** | Running with zero external wiring connected ruled out brownout, BEC noise, ground loops, and ESC inductive kicks—confirming the disconnect is 100% digital silicon/firmware behavior inside THEJAS32. |
| **No-Gyro Disarmed Motor Support (`writeDisarmedMotors()` in `tasks.c`)** | **7.5 / 10** | Unblocked ESC PWM generation without an attached SPI0 gyro, but running `Timer 1` (`IRQ 8`) continuously at `~333–400 Hz` without `MPIE` recovery in `startup.S` or atomic `INTR_EN` protection increased `IRQ 8` / `IRQ 0` overlap rate by `4`x when motor sliders diverged. |
| **Unguarded `millis()` in `thejas32_uart_poll_rx()` Under `ARIES_PROBE_DEBUG=1`** | **4.0 / 10** | Calling `uartIngestRxByte()` -> `millis()` inside `thejas32_atomic_enter()` fired a false-positive `MIE_LOST` (`site=l`, `caller=0x00206F60`, `badMpie=0`) at `ms=81,205` and set `mieLostDumped = true`, preventing an immediate dump when `MIE` truly died at `ms=369,457`. |

---

## 3. Deep-Dive Critique

### What Went Wrong
1. **ET1031 Hardware Erratum 14 — `mret` / `csrs` Boundary `MPIE=0` Latch (`badMpie=1`):**
   - At `10:27:43.16` (`ms = 369,457`), while moving individual motor sliders (`1770 / 1320 / 1920..1970 / 1340`) generated 4 staggered Timer 1 falling-edge ISRs per frame alongside `cmd=214` / `cmd=116` MSP packets, Trap `#175960` preempted `0x00203F00` (`scheduler()` right after `micros()`, zero CSR instructions present) **immediately across the `mret` of Trap `#175959`** (also `epc = 0x00203F00`).
   - Hardware entered `handle_trap` with **`mstatusIn = 0x00001800`** (`MPIE = 0`) despite `badTrapCsrPre = 0x00001808` (`MIE = 1` beforehand). Because `startup.S` (`tm=5` and release `.L_rel_restore`) does not restore `MPIE = 1` on async interrupts (`mcause < 0`), `mret` set `MIE = 0` permanently (`cnt = 175961` frozen, `STAT = 0x00000100`, `pollDR = 102` @ `100 Hz` dropping ~90% of RX bytes until disconnect 5 s later).
2. **`H1_DIV_ATOM` Still Fails with `4x nop` Under `tm=1` (`csrw mepc, a0`):**
   - [`com9_proxy_20261203_102129.txt#L325-L329`](../../tempfiles/com9_proxy_20261203_102129.txt#L325-L329) proved that adding `4x nop` after `csrs mstatus, 8` eliminated failures for `H5_DIV_ATOM` (`tm=5`), but `H1_DIV_ATOM` (`tm=1`) still trapped on the 2nd `nop` (`0x00223C68`) with `drops=1`, `m=0x00001800`, and signed division arithmetic discrepancy `err=1(k=0x20)`.
3. **Probe False-Positive Masking at `ms = 81,205`:**
   - [`thejas32_uart_poll_rx()`](../../src/platform/ARIES/serial_uart_aries.c#L317-L354) called `uartIrqHandler()` while holding `thejas32_atomic_enter()`, triggering `ariesProbeCheckMieInline('l', 0x00206F60)` inside `uartIngestRxByte()` -> `millis()` and disarming future `MIE_LOST` reports.
4. **Open Discrepancy — Non-Probe `ARIES_PROBE_DEBUG=0` `3.9–4.9 s` Mid-TX Freeze:**
   - In [`100907`](../../tempfiles/com9_proxy_20261203_100907.txt), [`101058`](../../tempfiles/com9_proxy_20261203_101058.txt), and [`101350`](../../tempfiles/com9_proxy_20261203_101350.txt), the `Dec 2 17:22:56` binary (`ARIES_PROBE_DEBUG=0` + `writeDisarmedMotors()`) stopped transmitting **mid-packet** (`14/33 B` of `cmd=150`; `4/15 B` of `cmd=110`) within `3.9–4.9 s` with zero `cmd=214` slider inputs—meaning polled `taskMain()` / `uartPollTx()` halted there, whereas `taskMain()` remained alive in `102129.txt`.

### What Could Have Been Done Better
1. **Defensive `MPIE = 1` Verification/Repair in `startup.S` for Async IRQs:** Checking/repairing `(mstatus & 0x80) == 0` when `mcause < 0` in `trap_entry` before restoring GPRs makes `mret` immune to ET1031 hardware's `MPIE=0` latch instead of leaving the CPU permanently deaf to interrupts.
2. **Consistent `gProbeFastArmed` Suppression in Polled UART RX:** `ariesProbeRecordCsr()` already suppressed `gProbeFastArmed` around nested `millis()` calls when `prevMstatus.MIE == 0`, whereas `thejas32_uart_poll_rx()` omitted that guard.
3. **Atomic `INTR_EN` Manipulation:** [`thejas32_interrupt_enable()` / `disable()`](../../src/platform/ARIES/system.c#L318-L330) perform unprotected read-modify-write on `THEJAS32_INTR_CTRL.INTR_EN` even when shared across `ariesPwmMotorUpdateComplete()` (thread) and ISRs.

### What Were the Good / Brilliant Parts
1. **Trap-History Flight Recorder (`TR_H` + `BAD_T`) Proven Indispensable:** Without logging `mstatusIn -> mstatusOut` per trap and keeping the last 16 trap PCs, `BAD_T` at `0x00203F00` immediately following `[41776:I0B@00203F00]` would have been indistinguishable from a spurious SW `csrc` or ESC brownout.
2. **Isolating Timer 1 PWM Load as the Multiplier (`1` vs `4` Staggered Edges):** Contrasting `10:22:05` Master-slider motion (grouped 1-ISR frames, zero faults) with `10:27:43` individual sliders (4 staggered IRQs/frame) and the Nov 28 `irq8 = 0` baseline cleanly explains the empirical timing shift from `4–60 s` / `5m09s` down to immediate failure under staggered PWM edges.
