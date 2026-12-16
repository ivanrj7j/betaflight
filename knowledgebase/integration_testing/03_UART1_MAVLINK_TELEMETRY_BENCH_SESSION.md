# Integration Bench Handoff Summary: Split UART1 MAVLink Telemetry (57600) & Raw Byte Probe

> **Separate Branch Notice:** All temporary split-port `UART1` telemetry configuration fixes, opt-in raw byte probe instrumentation, unit tests, and full bench verification logs were committed cleanly to branch **`optimization/uart1-mavlink-raw-probe`** (commit `6f2f8caa7`, branched from `cd65ca310`), leaving `optimization/m10-gps-betaflight-test` free of experimental telemetry changes.

---

## 1. Summary of Work Performed on `optimization/uart1-mavlink-raw-probe` (`6f2f8caa7`)

1. **Firmware Root-Cause Fixes (`src/main/io/serial.c`, `src/main/config/config.c`):**
   - Guarded `ARIES_FLIGHT_MODE_BENCH_DUAL_USB` sharing and `openSerialPort()` hooks in [`src/main/io/serial.c`](../../src/main/io/serial.c) with runtime `MSP_UART == MAVLINK_TELEMETRY_UART`, fixing a silent hijack that bound `mavlinkPort->vTable` to `muxVTable` when `UART1` (`MAVLINK_TELEMETRY_UART`) was split from `UART0` (`MSP_UART`).
   - Preserved `UART0` MSP `115200` baud independently of `MAVLINK_TELEMETRY_BAUD` (`57600` for Simplifly SiK 433 MHz) and added `mavlink_extra2_rate == 0 -> 2U` warm-boot `.noinit` recovery in [`src/main/config/config.c`](../../src/main/config/config.c) without resetting user tuning.
2. **Opt-In Raw `UART1` TX/RX/ERR Byte Probe (`src/platform/ARIES/`):**
   - Added `#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)` hooks in `aries_probe.h`, `aries_probe.c`, and [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) (`0 B` overhead when `ARIES_PROBE_DEBUG=0`, `thinProbe_t <= 48 B` unchanged, single-read `UART1.UART_LSR` preserved).
   - Emits idle-guarded `[U1STAT ...]`, `[U1TX ...]`, `[U1RX ...]`, and `[U1ERR ...]` diagnostic lines on `UART0` with `512 B` MSP headroom reserve via [`scripts/com_proxy.py`](../../scripts/com_proxy.py).
3. **Host TDD & Build/ELF Audits:**
   - Authored end-to-end suite `src/test/unit/aries_uart1_raw_probe_unittest.cc` + `src/test/unit/aries_uart1_raw_probe_cfg/target.h` (5/6 failed RED exposing mux & `extra2` defects before fixes; **6/6 PASS** after).
   - Full C++ suite (**55/55 targets PASS**), Python host suites (**60/60 PASS**), clean release `ARIESV3` (`168,248 B` `.bin`, **10/10** `build_verify.sh`, **11/11** active ELF invariants), and staged `57600` M10+MAVLink raw-probe binary ([`tempfiles/phase_10/temporary_uart_telem_57600_raw_probe.bin`](../../tempfiles/phase_10/temporary_uart_telem_57600_raw_probe.bin), `170,460 B`, `0` RVC, `40,650 B` SRAM headroom).
4. **Physical Silicon Bench Verification (`2026-12-16`):**
   - [`com10_20261216_193210_proxy.log`](../../tempfiles/com10_20261216_193210_proxy.log): Verified `95,117 B` valid `1:1` MAVLink v2 TX (`HEARTBEAT` CRC `0xF646`) at `57600` (`lcr=03`, `ie=01`) alongside `848` Betaflight Configurator MSP hits.
   - [`com10_20261216_194459_proxy.log`](../../tempfiles/com10_20261216_194459_proxy.log): `J2_13 <-> J2_15` hardware loopback verified **`tx == rx == 7,493 B`, `err=0`** byte-for-byte `[U1TX]` == `[U1RX]` parity on silicon.
   - [`com10_20261216_195216_proxy.log`](../../tempfiles/com10_20261216_195216_proxy.log): Swapping Air SiK wires on `J2_13`/`J2_15` activated solid green RF link (`rssi=154..172`, `remrssi=164..172`), blinking yellow telemetry activity LED, and **`265/265`** Air SiK `51:68 RADIO_STATUS` frames on `UART1_RX` @ `57600` (`err=0`); user confirmed the remaining Mission Planner timeout came from setting the wrong baud rate on the Ground SiK / Mission Planner side.

---

## 2. Accessing Full Branch Artifacts & Logs

- Inspect the complete commit on branch `optimization/uart1-mavlink-raw-probe`:
  - `git show 6f2f8caa7`
  - Branch dev logs: `logs/dev/phase_10_uart1_raw_probe_57600.md`, `logs/dev/phase_10_uart1_telem_capture.md`
  - Branch SiK datasheet & session notes: `knowledgebase/datasheets/simplifly-sik-433/`
