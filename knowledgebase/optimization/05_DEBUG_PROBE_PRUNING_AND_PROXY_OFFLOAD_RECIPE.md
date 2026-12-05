# Optimization Audit 05: Debug Probe Pruning & Host-Proxy Offload Implementation Recipe

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Prerequisite Audits:** [`01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md#L5), [`04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md)
- **Debug Probe Sources:** [`src/platform/ARIES/aries_probe.c#L1-L1175`](../../src/platform/ARIES/aries_probe.c#L1-L1175), [`src/platform/ARIES/include/platform/aries_probe.h#L1-L114`](../../src/platform/ARIES/include/platform/aries_probe.h#L1-L114), [`ARIES.mk#L59-L70,L109-L111`](../../src/platform/ARIES/mk/ARIES.mk#L59-L70), [`target.h#L219-L221`](../../src/platform/ARIES/target/ARIESV3/target.h#L219-L221)
- **Instrumented Call Sites:** [`system.c#L276-L427`](../../src/platform/ARIES/system.c#L276-L427), [`serial_uart_aries.c#L39-L520`](../../src/platform/ARIES/serial_uart_aries.c#L39-L520), [`pwm_motor_aries.c#L34-L313`](../../src/platform/ARIES/pwm_motor_aries.c#L34-L313), [`tasks.c#L127-L207`](../../src/main/fc/tasks.c#L127-L207), [`scheduler.c#L53,L519-L854`](../../src/main/scheduler/scheduler.c#L53), [`msp_serial.c#L47-L663`](../../src/main/msp/msp_serial.c#L47-L663), [`cli.c#L33,L9007`](../../src/main/cli/cli.c#L33), [`serial.c#L60,L638-L650`](../../src/main/io/serial.c#L60)
- **Existing Telemetry & Proxy:** [`msp.c#L855-L859`](../../src/main/msp/msp.c#L855-L859) (`MSP_DEBUG` `cmd=254`), [`debug.h#L25-L27`](../../src/main/build/debug.h#L25-L27) (`int16_t debug[8]`), [`scripts/com9_betaflight_proxy.py#L132-L153,L444-L602`](../../scripts/com9_betaflight_proxy.py#L132-L153)
- **Verification & History:** [`temp_debug_probe_restore_log.md`](../../logs/dev/temp_debug_probe_restore_log.md), [`aries_target_config_unittest.cc#L386-L453`](../../src/test/unit/aries_target_config_unittest.cc#L386-L453), [`aries_elf_invariants_unittest.py#L260-L269`](../../src/test/unit/aries_elf_invariants_unittest.py#L260-L269), [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf)
- **Domain:** Trimming `ARIES_PROBE_DEBUG=1` overhead from **`+12,900 B` down to `~1.2–2.2 KB`** (`~10.7–11.7 KB` recovered) by deleting closed-bug tracers and moving wire diagnostics + ASCII formatting to [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py).

---

## 2. Current Overhead Dissection & 3-Way Triage (`+12,900 B`)

While clean builds (`ARIES_PROBE_DEBUG ?= 0`) already pay **`0 B`** ([`ARIES.mk#L60,L109-L111`](../../src/platform/ARIES/mk/ARIES.mk#L60)), enabling `ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=1` currently inflates SRAM from **`229,500 B -> 242,400 B` (`+12,900 B`)** in [`betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf), leaving only `5,408 B` free below `247,808 B`. `aries_probe.c` alone compiles to `12,936 B` (`-Os`) / `12,188 B` (`-msave-restore -fno-jump-tables`, `-748 B`).

| Category in `aries_probe.c` & Hooks | Verified Size / Symbols | Action | Technical Justification |
| :--- | :--- | :--- | :--- |
| **A. Closed Historical-Bug Tracers** *(Erratum 15 CSR/MIE, Timer 1 PWM deltas, UART0 ISR/Poll/Warp, SiliconLab)* | `atomRing[8]`, `badRing[8]`, `badTrap`, `probeTrapMode`, `pwm*Cnt`, `isrRing[16]`, `warp*` ([`aries_probe.c#L101-L234,L325-L458,L520-L715,L1113-L1172`](../../src/platform/ARIES/aries_probe.c#L101-L234)) | **DELETE** | `H19` MMIO atomics (`18m36s`, `0` errs), `test_06` (`0` `csrc mstatus` in [`aries_elf_invariants_unittest.py#L260`](../../src/test/unit/aries_elf_invariants_unittest.py#L260)), `19H` UART `FCR=0x00`, and Timer 1 soft-PWM are permanently solved/enforced. |
| **B. Wire Framing, Stall Detection & ASCII Formatter** | `ariesProbeDumpReport()` (`4,268 B` [`#L811-L1111`](../../src/platform/ARIES/aries_probe.c#L811-L1111)) + `.rodata` strings + `probePrintDec`/`Hex8` (`264 B`) + `rxRing[32]` + `mspRing[16]` (`#L460-L502,L791-L809`) | **OFFLOAD TO HOST PROXY (`0 B` on FC)** | [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py#L132-L153,L444-L602) sits on the `UART0` wire, timestamps every TX/RX frame, and parses `$M`/`$X` tags. CRC verification, `$M!`/`$X!` error decoding, `> 2.2 s` stall detection, wire rings, and human-readable formatting belong in Python on the PC (`0 B` FC SRAM). |
| **C. On-Silicon Internals Invisible Over USB** | Trap panic (`mcause`, `mepc`, `mtval`, `ra`, `sp`), `Timer 2` Deadman (`IRQ 9`), `UART1/2` OE/FE, `I2C0/2` ACK/timeouts, `SPI3` status, `maxLoopUs`, `minSpSeen` / `_sstack` canary | **KEEP THIN CORE (`~1.2–2.2 KB`)** | `com9_betaflight_proxy.py` cannot see `UART1` (`J2`), `UART2` (`J5`), `I2C0/2` (`Baro`/`Mag`/`ADS1015`), `SPI3` (`AT25SF161`), CPU loop WCET, or frozen/trapped CPU context when `UART0` is silent. Emit raw hex/binary (`~24–40 B` struct) and format on host. |

---

## 3. Practical Implementation Recipe (Step-by-Step)

### Step 1: Upgrade [`scripts/com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py) (`0 B` FC SRAM)
1. **MSPv1/MSPv2 CRC, Reject & Stall Tracker (`describe_msp_packets()` / `serial_reader_loop()`, `L132–L153, L524–L602`):**
   - Validate XOR checksum (`MSPv1` `$M`) and `CRC8_DVB_S2` (`MSPv2` `$X`) inside Python.
   - Maintain a `deque(maxlen=64)` of timestamped TX requests and RX replies on the host. Flag `$M!` / `$X!` error responses, stray `0x02` (`CLI` entry) frames, and alert `[PROXY STALL] No FC reply for >2.2s` by auto-printing the host-side `deque` (completely replacing FC `mspRing[16]`, `rxRing[32]`, and `MSP_STALL` / `CLI_0x02_TRAP`).
2. **Decode Compact Firmware Packets (`MSP_DEBUG` + `[HBHEX]` + `[TRAP]` / `[T2FRZ]`):**
   - Decode standard [`MSP_DEBUG`](../../src/main/msp/msp.c#L855-L859) (`cmd=254`, `int16_t debug[8]`) and/or a 1-line compact hex heartbeat (`[HBHEX ...]`) from `RX` ASCII text to render human-readable `maxLoopUs`, `minStackFree`, `u1Err`, `u2Err`, `i2cErr`, `spi3Stat` on the host console without storing English labels or `probePrintDec` on the FC.
   - *(Future MAVLink phase)*: Extend `describe_msp_packets()` to also tag `0xFD` (MAVLink v2) / `0xFE` (MAVLink v1) frames and decode `STATUSTEXT` / `NAMED_VALUE_INT` for wireless [`TARANG`](https://enercomp.in/tarang-tele-86520) logs.

### Step 2: Strip Inline Probe Hooks Out of Core Firmware Files
Remove `[HARDWARE-DEBUG-PROBE]` callouts that are closed or redundant:
- [`src/main/cli/cli.c#L33,L9007`](../../src/main/cli/cli.c#L33), [`src/main/msp/msp_serial.c#L47-L663`](../../src/main/msp/msp_serial.c#L47-L663), [`src/main/scheduler/scheduler.c#L53,L519-L854`](../../src/main/scheduler/scheduler.c#L53), [`src/main/io/serial.c#L60,L638-L650`](../../src/main/io/serial.c#L60), [`src/platform/ARIES/pwm_motor_aries.c#L34-L313`](../../src/platform/ARIES/pwm_motor_aries.c#L34-L313), and `UART0` ISR/reconfig hooks in [`serial_uart_aries.c#L278,L346,L415,L498,L512`](../../src/platform/ARIES/serial_uart_aries.c#L278).
- Keep ONLY tiny error increments where proxy has zero visibility (`UART1`/`UART2` noise/OE in `serial_uart_aries.c#L464`, `I2C` ACK/timeout, `SPI3` status, `tasks.c#L170` `maxLoopUs` + heartbeat tick).

### Step 3: Trim [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) Down to `~1.2–2.2 KB` (Keeping `ARIES_PROBE_DEBUG ?= 0` Default)
1. **Enhance Always-On `handle_trap_panic()` ([`system.c#L276-L296`](../../src/platform/ARIES/system.c#L276-L296), `< 80 B`):**
   `handle_trap_panic()` already prints `mcause`, `mepc`, and `sp` unconditionally. Add `mtval` (`csrr mtval`) and `ra` (`sp[1]`) directly inside `handle_trap_panic()` and remove `ariesProbeDumpReport("TRAP_PANIC", mcause)` at [`L287`](../../src/platform/ARIES/system.c#L287).
2. **Minimal `gThinProbe` State (`~32–48 B` `.bss`, down from `1,704 B`):**
   ```c
   typedef struct {
       volatile uint32_t lastMainMs;
       volatile uint32_t minSpSeen;
       uint16_t maxLoopUs;
       uint16_t u1ErrCnt;
       uint16_t u2ErrCnt;
       uint16_t i2c0ErrCnt;
       uint16_t i2c2ErrCnt;
       uint16_t spi3ErrCnt;
       volatile bool freezeDumped;
   } thinProbe_t;
   ```
3. **Minimal `Timer 2` (`IRQ 9`) Deadman & Hex Heartbeat (`~800–1,400 B` `.text`):**
   - Keep `250 ms` `Timer 2` Deadman checking `millis() - lastMainMs >= 1500` (without `bcRing` / `probeReadMcycle` bloat) $\rightarrow$ prints `[T2FRZ epc=... ra=... sp=...]\r\n` if the main loop stalls inside `I2C`/`SPI3`.
   - When tethered on USB (`ARIES_PROBE_DEBUG=1`), populate Betaflight's existing `debug[0..7]` ([`debug.h#L26`](../../src/main/build/debug.h#L26), readable via Configurator / [`MSP_DEBUG`](../../src/main/msp/msp.c#L855) with **`0 B` UART collision**) and/or emit one short idle-guarded hex line every `5 s` (`[HBHEX <ms>,<maxUs>,<minSp>,<u1>,<u2>,<i2c0>,<i2c2>,<spi3>,<ok>]`) when TX ring + `LSR.TEMT` (`0x40`) are empty.
   - Keep `#define PROBE_STACK_CANARY0 0xA5A5A5A5U` if [`aries_target_config_unittest.cc#L420`](../../src/test/unit/aries_target_config_unittest.cc#L420) stays unmodified (or update that unit test atomically in the same TDD PR).
4. **Control `ARIES_DEV_LOGGING` Independently of `ARIES_PROBE_DEBUG`:**
   Keep `ARIES_DEV_LOGGING=0` when bringing up Configurator/MSP (`target.h#L219` `USE_IMMEDIATE_CLI` stays off) to save an additional `~1.0–1.5 KB` of boot strings even during `PROBE=1` bench sessions!

---

## 4. Updated SRAM Budget: Heavy vs. Thin Proxy-Backed Probe (`vs. 247,808 B` Ceiling)

- **Clean Production Build (`ARIES_PROBE_DEBUG=0`):** `0 B` probe overhead (`123.8–169.5 KB` total in Lean Custom Nav `3`/`4`, `+78.3–124.1 KB` free).
- **Thin Probe (`~1.2–2.2 KB`, savings of `~10.7–11.7 KB` vs. today's `+12,900 B` probe):**

| Configuration (`01` §5 Baseline Scenarios) | Today's `aries_probe.c` (`+10.5..12.9 KB`) | Thin Probe + Proxy (`+1.2..2.2 KB`) | Free SRAM Margin Kept |
| :--- | :---: | :---: | :---: |
| **`3P` Lean Custom Stack + Lean MSP** | `139.5–182.4 KB` (`+65–108 KB`) | **`130.2–171.7 KB`** ✅ | **`+76.1–117.6 KB` free** |
| **`4P` Lean Custom Stack (MAVLink-Only)** | `134.3–177.2 KB` (`+71–114 KB`) | **`125.0–166.5 KB`** ✅ | **`+81.3–122.8 KB` free** |
| **`5P` Full Bench (`Full CLI + Full MSP + GPS + Baro/Mag/ADC`)** | `223.8–244.1 KB` (`+3.7–24 KB`) | **`213.2–233.4 KB`** ✅ | **`+14.4–34.6 KB` free** |

---

## 5. Unit Test & Invariant Guardrails Before Implementing

1. Check [`aries_target_config_unittest.cc#L416-L439`](../../src/test/unit/aries_target_config_unittest.cc#L416-L439) and [`aries_uart_rx_unittest.cc#L1156`](../../src/test/unit/aries_uart_rx_unittest.cc#L1156): preserve `ARIES_PROBE_DEBUG ?= 0`, `ARIES_DEV_LOGGING ?= 0`, `ifeq ($(ARIES_PROBE_DEBUG),1)`, `!defined(UNIT_TEST)` gating, and `0xA5A5A5A5U` canary alignment (or update `L420` explicitly).
2. Keep `startup.S` 100% free of probe hooks ([`aries_silicon_runtime_edge_unittest.cc#L219`](../../src/test/unit/aries_silicon_runtime_edge_unittest.cc#L219), [`aries_startup_unittest.cc#L355`](../../src/test/unit/aries_startup_unittest.cc#L355)) and run `test_aries_*` + `aries_elf_invariants_unittest.py` (`test_06`, `test_10`) + `build_verify.sh` on both `PROBE=0` and `PROBE=1`.
3. For airborne flight tests without USB (`RF-01`), reuse the exact same `~32–48 B` error/loop/stack counters in MAVLink telemetry (`TARANG TELE 86520`) and `SPI3` (`AT25SF161`) §8.39 logs.

---

## 6. Decision Scoring & Deep-Dive Critique (0 to 10)

| Decision / Action | Score (0–10) | Source-Backed Evaluation Rationale |
| :--- | :---: | :--- |
| **Offload MSP Wire Rings, CRC & ASCII Formatting to [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py)** | **9.5/10** | Eliminates `ariesProbeDumpReport()` (`4,268 B` + strings) and `rxRing`/`mspRing` at **0 B** SRAM cost by leveraging Python host buffering already reading `UART0`. |
| **Delete Closed `Erratum 15` / PWM / `SiliconLab` Tracers & Keep `~1.2–2.2 KB` Thin Silicon Probe** | **9.5/10** | Retains critical off-USB bus counters (`UART1/2`, `I2C0/2`, `SPI3`), stack watermark, `mtval`/`ra` trap panic, and `Timer 2` Deadman while freeing **`~10.7–11.7 KB`** (`5P-thin`: `+14.4–34.6 KB` free). |
| **Replace Wire-Collision Text With Existing [`MSP_DEBUG`](../../src/main/msp/msp.c#L855-L859) (`debug[0..7]`) / Compact `[HBHEX]`** | **9.0/10** | [`msp.c#L855`](../../src/main/msp/msp.c#L855) & [`debug.h#L26`](../../src/main/build/debug.h#L26) already exist in the binary, giving Configurator + Proxy zero-collision visibility into `100 MHz` RV32I loop & I2C health. |

### Deep-Dive Critique
- **What Went Wrong Previously:** Retaining Dec 3's full `1,175`-line emergency forensic harness (`aries_probe.c`) after closing `H19` and `19H` consumed `12.9 KB` (`242.4 KB` total), squeezing `PROBE=1` bench headroom down to `5.4 KB`.
- **What Could Have Been Done Better:** Reusing Betaflight's built-in `debug[8]` / `MSP_DEBUG` and parsing wire stalls/ASCII labels inside `com9_betaflight_proxy.py` avoids embedding a `4.3 KB` printf formatter in SRAM.
- **What Were the Good Parts:** [`ARIES.mk#L60,L109`](../../src/platform/ARIES/mk/ARIES.mk#L60) already isolates probe code to `0 B` in production (`PROBE=0`), and moving ASCII formatting + wire rings to the proxy makes `PROBE=1` `~85%` smaller without losing off-USB bus failure visibility.
