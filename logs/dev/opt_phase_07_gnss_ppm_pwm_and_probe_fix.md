# Optimization Phase 07: GNSS UBX-NAV-PVT, PPM/PWM/UART Contracts & Thin-Probe UART0 TX-Ring Fix

> **Status:** PASS (Host C++/Python Unit Suites, ELF Invariants, and `phase7.1.log` Thin-Probe Silicon Run Verified; Target Wiring Remains `[PENDING CONFIRMATION 1..3]`)  
> **Git Branch:** `optimization/nidar-v2-2-footprint-and-nav` (baseline `7df5fab5c`)  
> **Primary Scope:** Hardware-independent Phase 07 parser/driver hardening ([`gps.c`](../../src/main/io/gps.c)) + root-cause resolution and physical silicon verification of `UART0` `[HBHEX]` MSP frame splicing ([`aries_probe.c`](../../src/platform/ARIES/aries_probe.c))  
> **Related Forensics & Test Plan:** [`opt_phase_07_unit_test_plan.md`](opt_phase_07_unit_test_plan.md), [`opt_phase_07_configurator_save_forensics.md`](opt_phase_07_configurator_save_forensics.md)  
> **Hardware Capture:** [`phase7.1.log`](../../tempfiles/phase7.1.log) (rebuilt thin-probe `COM9` verification after prior [`phase7.log`](../../tempfiles/phase7.log) / `phase6.log` `[BAD CRC MSP1]` captures)

---

## 1. High-Level Executive Overview & Silicon Context

Optimization Phase 07 covers two tightly coupled deliverables on the `THEJAS32` / `VEGA ET1031` (`RV32IM`, no FPU, no hardware 64-bit divider, `248 KB` SRAM ceiling at `0x00202000`) flight stack:

1. **GNSS UBX-NAV-PVT & Hardware-Independent Channel/Bus Contracts:**
   - Hardened [`UBLOX_parse_gps()`](../../src/main/io/gps.c) and `gpsUnixSecondsToDateTime()` inside [`src/main/io/gps.c`](../../src/main/io/gps.c) against truncated/oversized UBX frames, non-NUL-terminated `MON_VER` hardware strings, and expensive 64-bit libgcc division/modulo helpers (`__divdi3` / `__moddi3`) on soft-only RV32IM silicon.
   - Verified existing Phase 07 driver boundaries across PPM capture (`rx_pwm.c`), Timer 1 motor scheduler & rate tables (`pwm_motor_aries.c`), 16550 UART FIFO/parity/DMA contracts (`serial_uart_aries.c`), and target configuration guards (`target.h` / `target.mk`) without prematurely enabling `[PENDING CONFIRMATION 1..3]` hardware pins or GNSS/ESC options.
2. **Physical Silicon Resolution of Configurator Save & `[HBHEX]` Frame Splicing:**
   - Earlier forensics ([`opt_phase_07_configurator_save_forensics.md`](opt_phase_07_configurator_save_forensics.md)) proved that `[HBHEX ...]` telemetry in [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c) only checked the 16550 hardware LSR (`0x60`), causing `[HBHEX]` bytes to inject mid-reply whenever `uartDevice[UARTDEV_0].port.port.txBuffer` still held queued MSP bytes (`29` `[BAD CRC MSP1]` errors in `phase6.log`, `30` in `phase7.log`).
   - Adding a software TX-ring emptiness check in `ariesProbeUart0Idle()` eliminated `[BAD CRC]` errors completely (`0` across `45,642` lines in [`phase7.1.log`](../../tempfiles/phase7.1.log)) and verified first-attempt Configurator `MSP_SET_FEATURE_CONFIG (37)` -> `MSP2_SET_TEXT (12295)` -> `MSP_EEPROM_WRITE (250)` -> `MSP_REBOOT` persistence (`Aircraft name: Hello`) on physical silicon.

---

## 2. Unit Test Design Rationales

Following the 4-step TDD workflow ([`DEVELOPMENT_GUIDE.md`](../../DEVELOPMENT_GUIDE.md)) and [`opt_phase_07_unit_test_plan.md`](opt_phase_07_unit_test_plan.md), unit suites were designed to guard real silicon failure modes before implementation:

* **[`aries_phase7_nav_pvt_unittest.cc`](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc) (`6/6` PASS):**
  - Enforces exact payload bounds (`STATIC_ASSERT(sizeof(ubxNavPvt_t) == 92)` and length checks on `MSG_NAV_PVT`, `MSG_NAV_DOP` `18 B`, `MSG_NAV_POSLLH`, `MSG_NAV_STATUS`, `MSG_NAV_SOL`, `MSG_NAV_VELNED`, `MSG_NAV_SAT`, `MSG_NAV_SVINFO`, `MSG_MON_VER`, `MSG_CFG_GNSS`, `MSG_ACK_*`) because malformed/truncated serial bursts from GNSS receivers at `115200`+ baud can otherwise leak uninitialized stack/union state or overwrite fields outside expected payload limits.
  - Validates `gpsUnixSecondsToDateTime()` edge dates without invoking 64-bit libgcc division, preventing SRAM code bloat and multi-hundred-cycle soft-division jitter inside the 1 kHz flight scheduler.
* **[`aries_phase7_ppm_unittest.cc`](../../src/test/unit/aries_phase7_ppm_unittest.cc) (`5/5` PASS):**
  - Verifies `rx_pwm.c` pulse-width decoding, sync-gap framing, noise glitch rejection, and channel clamping constraints independent of the still-pending Bank 1 EXTI-to-PPM capture pin selection.
* **[`aries_pwm_motor_unittest.cc`](../../src/test/unit/aries_pwm_motor_unittest.cc) (`28/28` PASS):**
  - Stress-tests Timer 1 (`PA1`–`PA4`) ascending deadline sorting, simultaneous equal-pulse co-expiry, minimum/maximum throttle clamping, and ESC rate table behavior without blocking busy-waits.
* **[`aries_uart_hw_unittest.cc`](../../src/test/unit/aries_uart_hw_unittest.cc) (`21/21` PASS):**
  - Validates 16550 UART ring buffer wrap-around, LSR/IIR state transitions, parity/stop configuration, and non-DMA bounded TX behavior.
* **[`aries_msp_cli_full_protocol_unittest.cc`](../../src/test/unit/aries_msp_cli_full_protocol_unittest.cc) (`8/8` PASS):**
  - Exercises full `MSP_SET_FEATURE_CONFIG` / `MSP2_SET_TEXT` / `MSP_EEPROM_WRITE` framing and response behavior matching the Configurator save trace captured in [`opt_phase_07_configurator_save_forensics.md`](opt_phase_07_configurator_save_forensics.md).
* **[`aries_thin_probe_unittest.cc`](../../src/test/unit/aries_thin_probe_unittest.cc) (`7/7` PASS):**
  - Explicitly reproduces the queued software TX-ring regression (`UART_LSR & 0x60 == 0x60` while `txBufferHead != txBufferTail`) and verifies `ariesProbeUart0Idle()` defers `[HBHEX]` emission without advancing `lastHbMs`, eliminating MSP/CLI stream corruption.
* **[`aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc) (`14/14` PASS):**
  - Confirms target header/build invariants and ensures unconfirmed Phase 07 hardware selections (`[PENDING CONFIRMATION 1..3]`) remain unlocked and unguessed.

---

## 3. Code Implementation Rationales

1. **UBX Payload Bounds & 32-Bit Epoch Arithmetic ([`src/main/io/gps.c`](../../src/main/io/gps.c)):**
   - **Exact & Bounded UBX Length Validation:** Added `STATIC_ASSERT(sizeof(ubxNavPvt_t) == 92)` and explicit length guards inside `UBLOX_parse_gps()` for `MSG_NAV_PVT`, `MSG_NAV_POSLLH`, `MSG_NAV_STATUS`, `MSG_NAV_DOP` (via `UBX_NAV_DOP_PAYLOAD_SIZE` `18 B`), `MSG_NAV_SOL`, `MSG_NAV_VELNED`, `MSG_NAV_SAT`, `MSG_NAV_SVINFO`, `MSG_MON_VER` (bounded NUL-terminated `hwVersion`), `MSG_CFG_GNSS` (clamped block count), and `MSG_ACK_ACK` / `MSG_ACK_NACK`. This eliminates out-of-bounds union reads on short or corrupted UBX packets.
   - **Zero 64-bit Division Helpers in `gpsUnixSecondsToDateTime()`:** Replaced 64-bit `/` and `%` operations with 32-bit epoch math and shift-subtract reduction. Disassembly/assembly check via `riscv32-esp-elf-gcc -S` verified **0 `__divdi3` and 0 `__moddi3` calls**, keeping GNSS RTC/time conversion deterministic and compact in SRAM.
   - **`gpsData.platformVersion` Guard:** Wrapped `gpsData.platformVersion` assignments under `#ifdef USE_GPS_UBLOX` so non-UBLOX or `BENCH`-pruned builds stay clean.
2. **Thin-Probe `UART0` Software TX-Ring Idle Guard ([`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c)):**
   - **Root Cause Fixed:** Previously, `ariesProbeUart0Idle()` checked only `(THEJAS32_UART(0).UART_LSR & 0x60U) == 0x60U` (TX holding register + shift register empty in silicon). Because MSP responses such as `MSP_BOXNAMES` are drained incrementally from the software TX ring into the 16550 FIFO across ticks/interrupts, hardware TX registers can briefly appear empty between bytes while `txBufferHead != txBufferTail`.
   - **Fix Rationale:** Under `#if defined(USE_UART) && defined(USE_UART0)`, `ariesProbeUart0Idle()` now requires **both** `(THEJAS32_UART(0).UART_LSR & 0x60U) == 0x60U` **and** `(uart0->txBuffer == NULL || uart0->txBufferTail == uart0->txBufferHead)` on `uartDevice[UARTDEV_0].port.port`. When software TX is non-empty, `[HBHEX ...]` defers without consuming `lastHbMs`, preventing telemetry splicing inside active MSPv1/v2 frames.
3. **Anti-Assumption Preservation ([`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) & [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk)):**
   - Per [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [`06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), and `aries_target_config_unittest.cc`, target-level `USE_GPS`, `USE_RX_PPM`, `RX_PPM_PIN`, `DEFAULT_MOTOR_PWM_RATE`, GNSS startup baud, and the Bank 1 EXTI-to-PPM adapter remain untouched pending `[PENDING CONFIRMATION 1..3]`.

---

## 4. Expected vs. Actual Outputs

### A. Host Test Suites (Sandboxed)

| Verification Command | Expected | Actual Observed Output |
| :--- | :--- | :--- |
| `make -C src/test -j4 test_aries_phase7_ppm_unittest test_aries_phase7_nav_pvt_unittest test_aries_pwm_motor_unittest test_aries_uart_hw_unittest` | All Phase 07 driver/parser unit tests pass | `5/5`, `6/6`, `28/28`, `21/21` PASS |
| `make -C src/test -j4 test_aries_thin_probe_unittest test_aries_msp_cli_full_protocol_unittest test_aries_target_config_unittest` | TX-ring regression, MSP save protocol, and target config guards pass | `7/7`, `8/8`, `14/14` PASS |
| Full host regression (`42` unique C++ targets + Python unit suites) | Zero host regressions across all ARIES + core scheduler/CLI/GPS/RX suites | `42/42` C++ test binaries PASS; `11/11` Python (`aries_com_proxy_unittest.py` 7/7 + `aries_build_verify_script_unittest.py` 4/4) PASS |

### B. RISC-V Cross-Compilation & ELF Silicon Audits (`TARGET=ARIESV3`, `BENCH` Mode)

| Variant | `.text` / `.data` / `.bss` | Total ELF SRAM | Headroom (`247,808 B` cap) | `.bin` Size | Audit Result |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Clean `BENCH`** (`ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0`) | `160,746 B` / `640 B` / `25,404 B` (`_end = 0x0022f9b0 <= 0x0023E7FF`) | `186,790 B` | `61,018 B` | `161,388 B` | `aries_elf_invariants_unittest.py` **10/10 OK**; `build_verify.sh` **10/10 PASS** (`0` RVC, `0` `__df*`, `0` M-ext, `0` HW-FP); PG registry `1,120 B` |
| **Thin Probe `BENCH`** (`ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0`) | `_start = 0x00202000`, `_end = 0x0022fe20 <= 0x0023E7FF` | `187,930 B` | `59,878 B` | `162,504 B` | `build_verify.sh` **10/10 PASS** (`0` RVC, `0` `__df*`); archived at `tempfiles/phase_7/betaflight_ARIESV3_bench_thin_probe.bin` |

### C. Physical Silicon Verification (`tempfiles/phase7.1.log`)

* **Session Parameters:** `45,642` lines (`2.9M`), firmware built `Dec  6 2026 11:42:18` (`ARIESV3` `BENCH` thin-probe, `API 1.49.0`), captured on `COM9` via Configurator `2027.6.0 (58432d3)` Manual WebSocket (`11:43:51`–`11:48:33`).

| Metric / Check | Expected (`phase7.1.log`) | Actual Observed Output | Variance / Note |
| :--- | :--- | :--- | :--- |
| **Proxy `BAD CRC` Count** | `0` (down from `30` in `phase7.log`, `29` in `phase6.log`) | **`0`** across all `45,642` lines | Full elimination of `[HBHEX]`/`MSP` TX interleaving |
| **`[T2FRZ]` / Trap Panics** | `0` stalls / `0` traps | **`0` `[T2FRZ]`**, **`0` traps/panics** | Clean execution throughout Configurator soak & reboot |
| **`[DECODED HBHEX]` Health** | Periodic samples, `ok=1`, stack intact | **`37` samples** (`ms=8061..292994`, `minSp=0x0022FD50`, `ok=1` on all `37`) | `u1Err=0`, `u2Err=0`, `spi3=0`, `i2c0Err=2` (bare-board boot autodetect NACK-safe) |
| **Configurator Save & Reboot Persistence** | `MSP_SET_FEATURE_CONFIG (37)` -> `MSP2_SET_TEXT (12295)` -> `MSP_EEPROM_WRITE (250)` -> `MSP_REBOOT` on 1st attempt | **PASS on 1st try**: `37` ACKed in `25 ms` (`11:44:03.324 -> .349`), `12295` (`"Hello"`, `"bigMan"`) in `31 ms` & `28 ms`, `250` in `53 ms` (`11:44:03.688 -> .741`); `Aircraft name: Hello` persisted across `11:44:07` and `11:47:43`->`11:47:47` reboots; `Arming Enabled` at `11:44:22` & `11:48:27` | Resolved Phase 07 Configurator save blocker |
| **Secondary Observed Items (`BENCH` CLI Probes & `I2C2` Timeouts)** | Note any non-blocking anomalies accurately | `12` `[STRAY 0x02]` CLI probes (`esc_sensor_uart`, `rangefinder_uart`, `opticalflow_uart`, `blackbox_uart`, `sensor_hardware`) latched `maxLoopUs` to `48240`/`65535`; `i2c2Err` ticked `0->1->2` (`11:44:09–14`) and `0->2->3->5->6` (`11:47:49–11:48:17`) during CLI bursts (`> 10 ms` `bus_i2c_aries.c` timeout), flat for `> 3 min` steady polling (`11:44:14–11:47:40`); expected `$M!` rejects on `MSP2_GET_TEXT` type `5` (`Build Key`) and `MSP_SET_RTC (246)` / `184` / `185` / `135` / `140` / `52` / `12304` | Confirms `BENCH` `\x02` CLI probes trigger transient `10 ms` `I2C2` timeouts; steady MSP runtime remains `0`-error |

---

## 5. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 07 Verification Evidence | Status |
| :--- | :--- | :--- | :--- |
| 1 | **0 Compressed (`c.`) Instructions (RV32IM)** | `build_verify.sh` disassembly audit = `0` RVC on both Clean & Thin-Probe `BENCH` ELFs | **PASS** |
| 2 | **0 Hardware Floating-Point (`__df*` / F-ext)** | `build_verify.sh` reports `0` `__df*` and `0` HW-FP; 64-bit `/` / `%` removed from `gps.c` | **PASS** |
| 3 | **In-SRAM Load & Bounds (`0x00202000`–`0x0023E7FF`)** | `_start = 0x00202000`; `_end = 0x0022f9b0` (clean) / `0x0022fe20` (probe) | **PASS** |
| 4 | **Safe Binary Size Ceiling ($\le 242\text{ KB}$ / $247,808\text{ B}$)** | Clean ELF SRAM `186,790 B` (`61,018 B` headroom); Probe `187,930 B` (`59,878 B` headroom) | **PASS** |
| 5 | **Stack High-Water Integrity (`8 KB` `.stack`)** | `37/37` physical `[HBHEX]` samples `ok=1` (`minSp=0x0022FD50`) | **PASS** |
| 6 | **Atomic Critical Sections (`mstatus.MIE`)** | Unchanged CSR interrupt masking; no trap/corruption across `45,642` lines | **PASS** |
| 7 | **Parameter Groups in RAM (`CONFIG_IN_RAM`)** | PG registry `1,120 B`; `MSP_SET_FEATURE_CONFIG` / `MSP2_SET_TEXT` / `MSP_EEPROM_WRITE` / reboot persistence proven on hardware | **PASS** |
| 8 | **UART0 Non-Splicing MSP Framing** | `ariesProbeUart0Idle()` checks LSR + software TX ring; `0` `BAD CRC` in `phase7.1.log` | **PASS** |
| 9 | **Zero-Assumption Hardware Boundaries** | `[PENDING CONFIRMATION 1..3]` (`USE_GPS`, `USE_RX_PPM`, `RX_PPM_PIN`, `DEFAULT_MOTOR_PWM_RATE`, GNSS baud, EXTI PPM adapter) kept unguessed | **PASS** |
| 10 | **Host + Silicon Dual-Verification Parity** | `42` C++ host suites + `11` Python checks + `10/10` ELF invariants + `phase7.1.log` silicon capture all verified after final edit | **PASS** |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

### Decision Scoring Summary

| Decision / Deliverable | Score | Summary Justification |
| :--- | :---: | :--- |
| **`gps.c` UBX Payload Length Bounds & 32-bit Epoch Conversion** | **9.5 / 10** | Closed multiple UBX buffer/field boundary hazards and eliminated 64-bit libgcc division helpers while keeping zero runtime overhead. (-0.5 until live GNSS module connects under `[PENDING CONFIRMATION 1..3]`). |
| **`aries_probe.c` `UART0` Software TX-Ring Idle Guard** | **10.0 / 10** | Directly isolated and solved the `29x`/`30x` `[BAD CRC MSP1]` splicing bug (`0` `BAD CRC` across `45,642` lines in `phase7.1.log`), unblocking first-try Configurator `Save & Reboot`. |
| **Phase 07 Contract Coverage (`PPM`/`PWM`/`UART`/`MSP`) Without Premature Pin Guessing** | **9.0 / 10** | Thorough host unit verification (`75` tests across Phase 07/PWM/UART/MSP/probe/target suites + full `42`-suite regression) while honoring hardware confirmation gates. (-1.0 only because target pinout confirmation remains open). |

### Three-Part Deep-Dive Technical Critique

1. **Why the Hardware TX Register Check Alone (`LSR & 0x60`) Failed Under Load:**
   - The `THEJAS32` 16550 UART TX path buffers outgoing MSP replies in software (`uartDevice[UARTDEV_0].port.port.txBuffer`) and feeds the hardware FIFO asynchronously. Checking only `UART_LSR & 0x60` measures hardware shift/holding register emptiness at an instant in time — an instant that legitimately occurs between draining chunks of large multi-packet replies like `MSP_BOXNAMES`. Checking `txBufferTail == txBufferHead` alongside `LSR & 0x60` guarantees frame-level atomicity for thin-probe telemetry with zero extra SRAM buffers.
2. **Interaction Between `BENCH` CLI Probes (`\x02`) and Bounded `I2C2` Transactions:**
   - During [`phase7.1.log`](../../tempfiles/phase7.1.log), `i2c2Err` remained completely flat (`0` errors) across `> 3` minutes of pure MSP polling (`11:44:14–11:47:40`), proving the `I2C2` `ADS1015` FSM itself is stable. Increments only coincided with Configurator's `12` `[STRAY 0x02]` CLI probe bursts latching `maxLoopUs` to `48240`/`65535 us`, which exceeded `bus_i2c_aries.c`'s `10 ms` bounded transaction timeout and immediately recovered. Production flight builds (`LEAN_MSP` / `MAVLINK_ONLY`) exclude CLI completely and eliminate this multi-millisecond stall vector.
3. **Remaining Handoff to Complete Target-Level Phase 07 Activation:**
   - Before wiring `USE_GPS`, `USE_RX_PPM`, `RX_PPM_PIN`, GNSS startup baud, and `DEFAULT_MOTOR_PWM_RATE` in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) / [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), confirm the remaining hardware selections marked `[PENDING CONFIRMATION 1..3]` in [`06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md).
