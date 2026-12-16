# Phase 10 Engineering Verification Log: Split-Port UART1 MAVLink (57600) & Raw Byte Probe

## 1. Header & Traceability
- **Phase / Task ID:** Phase 10 Bench Follow-up (`COM10` / `COM12` Split-Port `UART1` MAVLink Telemetry + Raw `UART1` TX/RX Byte Logging)
- **Date / Timestamp:** 2026-12-16 19:56 +05:30
- **Active Git Branch:** `optimization/m10-gps-betaflight-test` (base commit `cd65ca310`, local working changes)
- **Target Silicon:** C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32IM @ 100 MHz, 248 KB application SRAM at `0x00202000`)
- **Primary Handoff & Context:**
  - [Bench Session Handoff](../../knowledgebase/integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md)
  - [Prior Capture Note](phase_10_uart1_telem_capture.md)
  - [Simplifly SiK 433 MHz Datasheet](../../knowledgebase/datasheets/simplifly-sik-433/README.md)
  - [Optimization Probe Offload Recipe](../../knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md)
  - [Macro Development Phases](../../PLAN/20_DEVELOPMENT_PHASES.md)

---

## 2. High-Level Executive Overview & Root Causes Found
During preparation and **TDD Step 1 (RED)** execution for the `UART0` USB MSP (`115200`) + `UART1` MAVLink (`57600`) + `UART2` M10 (`230400`) split-port bench firmware with opt-in raw `UART1` TX/RX byte logging, host unit testing uncovered **three compounding causes** behind the silent `UART1` MAVLink link observed in the prior `COM10` capture:

1. **USB-Mux Hijacking Split `UART1` ([`src/main/io/serial.c`](../../src/main/io/serial.c#L386-L570)) — Critical New Finding:**
   Even when `MSP_UART == SERIAL_PORT_UART0` and `MAVLINK_TELEMETRY_UART == SERIAL_PORT_UART1`, the `#ifdef ARIES_FLIGHT_MODE_BENCH_DUAL_USB` branches in `determinePortSharing()`, `isSerialPortShared()`, and `openSerialPort()` only checked `identifier == MAVLINK_TELEMETRY_UART` without verifying `MSP_UART == MAVLINK_TELEMETRY_UART` at runtime. In `gdb` (`AriesUart1RawProbeTest`), `mavlinkPort->vTable` resolved to `muxVTable` ([`serial_usb_mux.c`](../../src/main/io/serial_usb_mux.c)) instead of `uartVTable`, silently suppressing outgoing MAVLink bytes before they reached `UART1`.
2. **Baud Mismatch vs. Simplifly SiK Radio + Retained `mavlink_extra2_rate == 0` ([`src/main/config/config.c`](../../src/main/config/config.c#L228-L275)):**
   The prior bench binary used `BAUD_115200` on `UART1` while Simplifly SiK 433 MHz radios default to `57600` (`SERIAL_SPEED=57`), and `ensureUsbBenchTelemetryConfig()` did not restore `mavlink_extra2_rate = 2U` when a valid retained `.noinit` EEPROM image carried `0`, silencing unsolicited `HEARTBEAT` frames across warm reboots.
3. **Lack of Wire-Safe Raw `UART1` Byte Visibility ([`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c), [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c)):**
   Without an idle-guarded raw TX/RX/ERR hex capture probe on `UART0`, hardware bench tests could not distinguish between zero firmware `UART1_DR` writes, bad wire framing (`LSR` FE/PE/BI), or missing air-side radio replies.

---

## 3. Unit Test Design Rationales (Living Documentation)
All tests were authored first in **TDD Step 1** in [`src/test/unit/aries_uart1_raw_probe_unittest.cc`](../../src/test/unit/aries_uart1_raw_probe_unittest.cc) against split-port config [`src/test/unit/aries_uart1_raw_probe_cfg/target.h`](../../src/test/unit/aries_uart1_raw_probe_cfg/target.h) (`UART0` MSP `115200`, `UART1` MAVLink `57600`, `SERIALRX_UART = SERIAL_PORT_NONE`) and MMIO fence observer [`src/test/unit/aries_host_mmio_observer.h`](../../src/test/unit/aries_host_mmio_observer.h):

1. **`BootAndSplitUartInit_ConfiguresUart0Msp115200AndUart1Mavlink57600`**
   - *Condition:* Fresh boot on blank EEPROM (`readEEPROM()` -> `resetEEPROM()` -> `openSerialPort(UART0, MSP)` + `initMAVLinkTelemetry()`).
   - *AAA Layout:* Arrange blank host MMIO & EEPROM -> Act boot serial & MAVLink init -> Assert `telemetryProviderPort == UART1`, `baud == BAUD_57600`, `UART1` `baudRate == 57600`, `LCR == 0x03`, `IE == 0x01`, `UART0` `baudRate == 115200`, `u1Usage->serialPort == &uartDevice[UARTDEV_1].port.port`, `rxCallback == nullptr`.
   - *Silicon Failure Consequence:* Prevents Configurator loss (`UART0` off `115200`) and prevents `57600` SiK air-unit deafening.
2. **`UnsolicitedHeartbeat_WritesRealUart1DrAndEmitsExactTxHexOnIdleUart0`**
   - *Condition:* Unsolicited 2 Hz `EXTRA2` heartbeat firing without ground traffic.
   - *AAA Layout:* Arrange `advanceTimeMs(600)` -> Act `handleMAVLinkTelemetry()` + `drainUart1TxToHw()` + `ariesProbeTickMain(micros())` -> Assert `s_uart1HwTxCapture` decodes valid `MAVLINK_MSG_ID_HEARTBEAT` (`1:1`), and idle `UART0` receives `[U1STAT tx=<N> ...]` + `[U1TX <M>:<HEX>]` matching the exact MMIO-observed bytes written to `THEJAS32_UART(1).UART_DR`.
   - *Silicon Failure Consequence:* Catches USB-mux TX blockage (failed RED before `serial.c` fix) and confirms actual hardware register writes before attributing silence to radios.
3. **`IncomingUart1Request_CapturesExactRxHexAndAnswersOverUart1`**
   - *Condition:* Ground station sends MAVLink `PARAM_REQUEST_LIST` over `UART1` ISR (`thejas32_uart1_isr()`).
   - *AAA Layout:* Arrange packed `PARAM_REQUEST_LIST` -> Act byte-by-byte `feedUart1RxByte(..., 0x01)` -> `handleMAVLinkTelemetry()` -> `drainUart1TxToHw()` -> `2 x 300 ms` probe flush -> Assert `BF_FW_YEAR`/`BF_FW_MONTH`/`BF_FW_PATCH` replies reach `UART1_DR` and `UART0` logs `[U1RX <len>:<HEX>]`.
   - *Silicon Failure Consequence:* Verifies full bidirectional MAVLink path without USB-mux interception and exposes raw incoming bytes even if MAVLink framing differs.
4. **`Uart1FramingError_LogsRxErrAndPreservesSingleLsrReadInvariant`**
   - *Condition:* Baud-mismatch wire garbage (`LSR = 0x09` FE and `LSR = 0x05` PE).
   - *AAA Layout:* Arrange error bytes injected via `thejas32_uart1_isr()` -> Act `advanceTimeMs(300)` + `ariesProbeTickMain()` -> Assert `u1ErrCnt == 2`, `rx=0 err=2`, exact `[U1ERR 2:55:09,AA:05]`, and zero clearing reads of `UART1.UART_LSR` inside `aries_probe.c`.
   - *Silicon Failure Consequence:* Directly diagnoses mismatched SiK air/FC baud rates without eating `FE/PE/BI` flags on hardware `16550` silicon.
5. **`RawCaptureRingSaturationAndUart0MspProtection_NeverBlocksMavlinkOrSplitsMsp`**
   - *Condition:* Active MSP prefix (`$M` held in `uart0` `txBuffer`) followed by `300`-byte TX+RX saturation burst exceeding the `256 B` capture rings.
   - *AAA Layout:* Arrange `UART0.LSR = 0x00` + write `$M` -> Act `handleMAVLinkTelemetry()` + `drainUart1TxToHw()` + restore `UART0.LSR = 0x60` + `ariesProbeTickMain()` -> Assert `txBufferHead == 2U, txBufferTail == 0U`, `drainQueuedUart0 == "$M"`; then burst `300` TX/RX bytes -> Assert bounded `dropTx > 0`, `dropRx > 0`, zero `UART1` stall.
   - *Silicon Failure Consequence:* Guarantees raw debug logs cannot split MSP binary frames on `Erratum 1` (`FCR=0x00`) polled `UART0` or deadlock telemetry when un-drained.
6. **`RetainedZeroExtra2Rate_RecoversDefaultHeartbeatRateAndEmitsUart1Tx`**
   - *Condition:* Warm boot from retained `.noinit` EEPROM containing `mavlink_extra2_rate = 0` and custom user tune (`throttle_correction_value = 77`).
   - *AAA Layout:* Arrange `writeConfigToEEPROM()` with `extra2=0` and tune `77` -> Act `pgResetAll()` + `initEEPROM()` + `readEEPROM()` + `handleMAVLinkTelemetry()` -> Assert tune `77` preserved, `mavlink_extra2_rate == 2U`, and `HEARTBEAT` reaches `UART1_DR`.
   - *Silicon Failure Consequence:* Prevents silent heartbeat loss on upgrade/warm reboot without wiping FC calibration or PID/filter tuning.

---

## 4. Code Implementation Rationales
Triple-reference consultation covered C-DAC VEGA SDK ([`lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c`](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c)), STM32 ([`src/platform/STM32/serial_uart_ll.c`](../../src/platform/STM32/serial_uart_ll.c)), and ESP32 ([`src/platform/ESP32/serial_uart_esp32.c`](../../src/platform/ESP32/serial_uart_esp32.c)).

1. **`src/main/io/serial.c` ([`L386-L406`](../../src/main/io/serial.c#L386-L406), [`L550-L555`](../../src/main/io/serial.c#L550-L555)):**
   Guarded `ARIES_FLIGHT_MODE_BENCH_DUAL_USB` sharing/open checks with `#if defined(ARIES_FLIGHT_MODE_BENCH_DUAL_USB) && defined(MSP_UART) && defined(MAVLINK_TELEMETRY_UART)` and runtime `MSP_UART == MAVLINK_TELEMETRY_UART` (noting `SERIAL_PORT_*` are C enums, not preprocessor literals). Preserves dual-USB mux when `UART0` is shared and restores native `uartVTable` direct ownership on split ports.
2. **`src/main/config/config.c` ([`L255-L272`](../../src/main/config/config.c#L255-L272)):**
   Restores `telemetryConfigMutable()->mavlink_extra2_rate = 2U` when `0U` inside `ensureUsbBenchTelemetryConfig()`.
3. **`src/platform/ARIES/include/platform/aries_probe.h` ([`L80-L109`](../../src/platform/ARIES/include/platform/aries_probe.h#L80-L109)), [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c#L318-L450), and [`src/platform/ARIES/aries_probe.c`](../../src/platform/ARIES/aries_probe.c#L35-L340):**
   - Added opt-in `#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)` hooks cleanly outside `thinProbe_t` so `sizeof(thinProbe_t) <= 48 B` and existing `[HBHEX]`/`[I2C2D]`/`[M10]` diagnostics remain intact, with zero-cost no-op macros in release builds (`ARIES_PROBE_DEBUG=0`).
   - Kept `thejas32_uart_read_lsr(1)` single-read in `serial_uart_aries.c` only (`uartPollTx()` reuses its single TX `UART_LSR` read; RX ISR reuses its single `lsr` capture before calling `ariesProbeRecordUart1RawRx` / `ariesProbeRecordUart1RawRxErr`); `ariesProbeQueueUart1Raw()` never touches `THEJAS32_UART(1).UART_LSR`.
   - Separate `gU1Raw` (`256 B` TX & RX power-of-2 bitmask rings, `32`-entry ERR byte+LSR ring, `& 255U` / `& 31U` indexing with zero division) protected by re-entrant `thejas32_atomic_enter()` / `thejas32_atomic_exit()` (`H19` `INTR_EN`, zero runtime `mstatus` CSR toggles).
   - `UART0` emission shares `ariesProbeUart0IdlePort()` (`UART0.LSR & 0x60 == 0x60` and `txBufferTail == txBufferHead`), requires `512 B` free MSP TX reserve, chunks max `32 B` TX / `32 B` RX / `8` ERR per flush at `250 ms` active / `2000 ms` idle cadence, and keeps every line `< 160 B` (`< 256 B` for `scripts/com_proxy.py` transparency).
4. **Temporary Profile Override ([`tempfiles/phase_10/uart1_telem_57600/target.h`](../../tempfiles/phase_10/uart1_telem_57600/target.h)):**
   Enabled `#define ARIES_UART1_RAW_PROBE 1` atop `MAVLINK_TELEMETRY_BAUD = BAUD_57600` (`MAVLINK_TELEMETRY_UART = SERIAL_PORT_UART1`, `SERIALRX_UART = SERIAL_PORT_NONE`).

---

## 5. Expected vs. Actual Outputs

| Verification Check | Expected Outcome | Actual Observed Output | Variance / Verdict |
| :--- | :--- | :--- | :--- |
| **TDD Step 1 (RED):** `make -C src/test -j4 test_aries_uart1_raw_probe_unittest` | Unfixed TX/RX/extra2/probe tests fail cleanly | **1 PASS, 5 FAIL (RED):** Tests 02 & 05 caught `s_uart1HwTxCapture.empty()`, Test 03 got `0/3` params, Test 04 missing `[U1ERR]`, Test 06 `mavlink_extra2_rate == 0` | Exposed both mux bug & `extra2` bug as designed |
| **TDD Step 3 (GREEN):** `make -C src/test -j4 test_aries_uart1_raw_probe_unittest` | All 6 tests pass (`< 10 ms`) | **6 / 6 PASS** (`4 ms`) | Exact match |
| **Full C++ Host Suite:** `make -C src/test -j4 test_scheduler_unittest <all 54 test_aries_*>` | All 55 host suites pass | **55 / 55 targets PASS** (`grep -c "^running test_" == 55`, `exit 0`) | Exact match |
| **Host Python Suite:** `python3 -m unittest ... -v` (`com_proxy`, `build_verify`, `er8_capture`, `phase8_bench`) | 60 tests pass | **60 / 60 PASS** (`6.084 s`) | Exact match |
| **Clean Release Build (`ARIES_PROBE_DEBUG=0`):** `make TARGET=ARIESV3 ...` + `build_verify.sh` + `aries_elf_invariants_unittest.py` | `<= 242 KB` / `247,808 B`, 0 RVC, 0 `aries_probe` symbols | **`text=167578, data=668, bss=32532, dec=200778`** (`47030 B` headroom), `.bin = 168248 B`, `build_verify.sh` **10/10 PASS**, ELF invariants **11/11 active OK** (`test_11` skipped) | Zero bloat in release profile |
| **Temporary `57600` Raw Probe (`ARIES_M10_GPS_BENCH=1 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_PROBE_DEBUG=1`):** | `<= 242 KB`, 0 RVC, raw probe + `gpsUpdate` + `mavlinkSendHeartbeat` linked | **`text=169534, data=924, bss=36700, dec=207158`** (`40650 B` headroom), `.bin = 170460 B`, `objdump` RVC count = **0**, `build_verify.sh` **10/10 PASS**, ELF invariants `test_01..09, 03a` **10/10 PASS** (`test_11` skipped) | Exact match; `gU1Raw`, `ariesProbeQueueUart1Raw`, `gpsUpdate`, `mavlinkSendHeartbeat` confirmed via `nm` |

**Staged Bench Artifact Hashes:**
- `tempfiles/phase_10/temporary_uart_telem_57600_raw_probe.bin` (`170,460 B`): SHA-256 `ddfea3fb6c8937439cb4873c34d45fab6f6e145ee8be21e36190df4793716d95`
- `tempfiles/phase_10/temporary_uart_telem_57600_raw_probe.elf`: SHA-256 `4661bc794eaa94ae6d5daadac1ac0dd9607cf90de8f45257dbd7f57d96e76be3`

---

## 6. 10-Point Silicon Invariant Audit Results (`temporary_uart_telem_57600_raw_probe.elf` / `.bin`)

| Audit # | Check | Observed Result | Verdict |
| :---: | :--- | :--- | :---: |
| 1 | Git Branch Check | `optimization/m10-gps-betaflight-test` | **PASS** |
| 2 | Target ELF Existence | `obj/main/betaflight_ARIESV3.elf` verified | **PASS** |
| 3 | Total Binary Footprint | `207,158 / 247,808` bytes (headroom `40,650 B`) | **PASS** |
| 4 | Execution Origin Address | `0x00202000` (SRAM base after 8 KB ROM region) | **PASS** |
| 5 | Compressed Opcode (RVC) / M-ext / FPU | Strictly `0` 16-bit RVC instructions, `0` M-ext, `0` HW-FP (`objdump` check `== 0`) | **PASS** |
| 6 | Float Math Precision Audit | Zero double-precision float helpers (`__df*`) | **PASS** |
| 7 | Trap Vector Alignment | `0x00202140` (64-byte aligned) | **PASS** |
| 8 | PG Registry Bounds | `1,176` bytes | **PASS** |
| 9 | SRAM Upper Bound Ceiling | `_end = 0x00234940 <= 0x0023E800` | **PASS** |
| 10 | Binary Output vs. ELF | `170,460` bytes matching paired ELF (`ddfea3fb...`) | **PASS** |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Rationale |
| :--- | :---: | :--- |
| **Root-Cause Detection Before Silicon Flash via Full End-to-End TDD** | **10/10** | Writing `AriesUart1RawProbeTest` with real `serial.c`, `serial_usb_mux.c`, `mavlink.c`, and MMIO fence observer caught the silent `serial.c:550` USB-mux hijack BEFORE flashing `57600` to hardware. |
| **Separate Lock-Safe `gU1Raw` State Outside `thinProbe_t`** | **9/10** | Kept `sizeof(thinProbe_t) <= 48 B` and existing `[HBHEX]`/`[I2C2D]`/`[M10]` contracts intact (`aries_thin_probe_unittest` 9/9 PASS, release ELF unchanged when `ARIES_PROBE_DEBUG=0`). |
| **Single-Read `UART1.UART_LSR` Invariant + Idle `512 B` `UART0` Reserve** | **9/10** | Reused the UART driver's single `LSR` read without touching `THEJAS32_UART(1).UART_LSR` from `aries_probe.c`, and deferred all `[U1*]` lines while MSP traffic is pending or `< 512 B` free remains. |
| **Explicit `MAVLINK_EXTRA2_RATE` Warm-Boot Guard in `config.c`** | **9/10** | Restored `mavlink_extra2_rate = 2U` when `0U` on `.noinit` warm boots without discarding user tuning (`throttle_correction_value` preserved). |

### Deep-Dive Critique
- **What Went Wrong Previously:** Relying on boot-PG-only tests (`SplitBenchBaudTest`) missed the runtime `openSerialPort()` hijack in `serial.c:550` when `MAVLINK_TELEMETRY_UART != MSP_UART`, and building without checking `.elf` symbol presence against `ARIES_M10_GPS_BENCH=1` initially omitted `io/gps.c` until caught by `nm` diffing against `temporary_uart_telem_115200.elf`.
- **What Could Have Been Done Better:** Ensure temporary target profiles under `tempfiles/phase_10/` encode `ARIES_FLIGHT_MODE=BENCH_DUAL_USB` and `ARIES_M10_GPS_BENCH=1` in a repeatable wrapper or `target.mk` rather than CLI-only flags, and add an explicit assertion in `aries_dual_usb_boot_unittest.cc` / CI for split-port `openSerialPort()` handle identity.
- **What Were the Brilliant Insights:** Inspecting `*mavlinkPort` under `gdb` during TDD RED immediately explained why `UART1` had zero `UART_DR` writes despite `test_01` seeing `UARTDEV_1` open at `57600`, avoiding another blind physical flash cycle.

## 8. Physical capture at 19:32–19:37

The proxy monitored COM10 at 115200. Web Configurator connected at 19:36:31.897 and received build stamp `Dec 16 2026 19:28:37`, matching the staged 57600 probe image. This identifies COM10 as the board's USB/MSP endpoint in this run. The Mission Planner `.tlog` records contain no selected COM port or local serial rate. [USB session](../../tempfiles/com10_20261216_193210_proxy.log#L8325) · [Build reply](../../tempfiles/com10_20261216_193210_proxy.log#L8364)

Replaying the proxy's hexadecimal and length-delimited text records recovered 1,294 complete `[U1STAT]` lines and 41,440 bytes of UART1 TX samples. All status lines report 57600, `LCR=03`, RX interrupt enabled, and `rx=0 err=0 dropRx=0`. The TX register-write count rose from 500 to 95,117. The samples contain 813 checksum-valid vehicle frames from `1:1`, including 43 heartbeats. The 53,290 `dropTx` count measures bytes discarded by the debug capture ring after the UART data register had been written. The decoded sample is therefore incomplete. [First status](../../tempfiles/com10_20261216_193210_proxy.log#L11) · [Last status](../../tempfiles/com10_20261216_193210_proxy.log#L13214) · [Driver write and probe hook](../../src/platform/ARIES/serial_uart_aries.c#L319)

| Mission Planner log | Valid frames on the host | UART1 observations spanning the attempt |
| --- | --- | --- |
| [19:32:29 file](../../tempfiles/2026-12-16%2019-32-29.tlog) | 19:32:32.235–19:32:44.353. Six heartbeats and 14 stream requests from GCS `255:190`. Zero vehicle frames. | 3,459 additional TX writes between the surrounding status samples. Three valid vehicle heartbeats survived the diagnostic sampling inside the interval. Zero RX bytes and zero recorded RX errors. [Proxy window](../../tempfiles/com10_20261216_193210_proxy.log#L684) |
| [19:36:42 file](../../tempfiles/2026-12-16%2019-36-42.tlog) | 19:36:44.758–19:37:13.790. Thirteen heartbeats and 14 stream requests from GCS `255:190`. Zero vehicle frames. | 8,197 additional TX writes between the surrounding status samples. Four valid vehicle heartbeats survived the diagnostic sampling inside the interval. Zero RX bytes and zero recorded RX errors. [Proxy window](../../tempfiles/com10_20261216_193210_proxy.log#L9447) |

The probe verifies MAVLink bytes reaching the UART1 transmit register. The board pin waveform, the air unit's UART settings, the RF link, and the ground radio's COM selection remain open. For the next disarmed bench run, identify the radio's USB COM port, read both SiK units' settings, and capture `J2_13` TX at 57600 if the ground log still has no vehicle frames. If both radios respond to settings readback, check the wired UART path between the board and the air unit. [Simplifly and SiK reference](../../knowledgebase/datasheets/simplifly-sik-433/README.md)

| Verification decision | Score | Rationale |
| --- | ---: | --- |
| Use the build stamp and checksums to identify the running firmware and frames | 10/10 | The timestamp matches the ELF, and reconstructed samples validate the payload as vehicle MAVLink from `1:1`. |
| Match the host attempts to UART1 register counters | 10/10 | Independent logs show both ground-station attempts while the board transmitted and its RX counters stayed at zero. |
| Use UART register instrumentation to diagnose the complete radio link | 7/10 | It isolates the firmware transmit path and leaves the pin, wiring, and radio transport outside the measurement. |

---

## 9. Loopback Proof (`19:44`), Post-Swap Air SiK Capture (`19:52`), and Final Resolution

### 9.1 On-Board `J2_13 <-> J2_15` Hardware Loopback ([`com10_20261216_194459_proxy.log`](../../tempfiles/com10_20261216_194459_proxy.log))
- **Physical Test:** `UART1_TX` (`J2_13`) jumpered directly to `UART1_RX` (`J2_15`), followed by board reset through the VEGA Bootloader into clean runtime (`19:45:00` onward).
- **Result (`CONFIRMED SILICON HARDWARE PASS`):**
  - Pre-reset: `tx=218,932`, `rx=6,899+`, `err=0`.
  - Post-reset (`102` samples): `tx=16 -> 7,493`, **`rx=14 -> 7,493` (`tx == rx`, `err=0`, `0` framing/parity/overrun errors)**, `baud=57600`, `lcr=03`, `ie=01`, `rxLsr=21/01`.
  - `[U1TX 32:...]` and `[U1RX 32:...]` matched byte-for-byte across the MAVLink v2 stream (`FD1F...`, `FD03...`, `FD09...`, `FD0A...`).
- **Isolation Conclusion:** ARIES v3.0 `UART1` silicon (`J2_13` TX & `J2_15` RX @ `57600` 8N1) and Betaflight MAVLink framing/TX/RX ISRs are **100% proven working**.

### 9.2 Post-Wire-Swap Air SiK Capture ([`com10_20261216_195216_proxy.log`](../../tempfiles/com10_20261216_195216_proxy.log) + MP [`.tlog 19-53-19`](../../tempfiles/2026-12-16%2019-53-19.tlog))
- **Physical Change:** User swapped the UART signal wires on `J2_13` / `J2_15`; both SiK radios showed **solid green** RF link LEDs and telemetry **yellow** activity LED began blinking rapidly.
- **Result (`PROVEN AIR SIK TX -> ARIES UART1_RX AT 57600`):**
  - `536` parsed `[U1STAT]` lines over `136 s` (`19:52:16..19:54:32`): `tx = 41,635 -> 80,360` (`+38,725 B`), **`rx = 6,082 -> 11,912` (`+5,830 B`, `err = 0`, `dropRx = 0`)**, `baud=57600 lcr=03 ie=01 rxLsr=61/21/01`.
  - Decoded **`265` complete `[U1RX]` frames**: **100% (`265/265`)** were Air SiK **`RADIO_STATUS`** (`MAVLink v2`, `sysid=51 ('3')`, `compid=68 ('D')`, `msgid=109`), confirming live RF link (`rssi=154..172`, `remrssi=164..172`, `rxerr=0`, `fixed=0`, `txbuf=93..100`) and error-free `57600` reception on ARIES `UART1_RX` (`J2_15`).
  - Meanwhile, MP `.tlog 19-53-19` (`19:53:21..19:53:49`, `26` outbound `v1` packets `seq=0..25`) still received `0` bytes from `1:1` while `remnoise` rose from `21..27` to `34..49` strictly during `19:53:21..19:53:52`.

### 9.3 Final Resolution (`2026-12-16 20:00 +05:30`)
- **Ground-Side Confirmation:** User confirmed the remaining Mission Planner timeout was caused by setting the wrong baud rate on the Mission Planner / Ground SiK side (`"nvm because i set the wrong baud rate"`).
- **Verdict:** Both firmware defects (`serial.c` USB-mux hijack & `.noinit` `mavlink_extra2_rate == 0`) and `UART1` `57600` silicon hardware TX/RX (`J2_13`/`J2_15`) + Air SiK `57600` interface are **verified & closed** on branch `optimization/uart1-mavlink-raw-probe`.
