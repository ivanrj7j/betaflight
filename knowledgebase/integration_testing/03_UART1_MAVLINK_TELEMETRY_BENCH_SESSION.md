# Temporary UART1 MAVLink bench session

## Build and scope

December 16, 2026 on `optimization/m10-gps-betaflight-test` at `cd65ca310`. The temporary image uses the previous `BENCH_DUAL_USB` feature set with MSP on USB UART0 at 115200, dedicated MAVLink on UART1 at 115200, and M10 UBX on UART2 at 230400. UART1 was released from the ER8 receiver assignment. The radio model and configured serial rate were outside the COM10 capture. [Temporary BIN](../../tempfiles/temporary_uart_telem.bin) · [Build and audit record](../../logs/dev/phase_10_uart1_telem_capture.md)

## COM10 capture replay

Reassembled each direction from the hexadecimal records and the length-delimited text chunks. Verified MSP v1 and v2 checksums and searched the reconstructed streams for checksum-valid common-dialect MAVLink frames. All times use the host clock.

| Proxy session | Observation | Verdict |
| --- | --- | --- |
| [18:21:47](../../tempfiles/com10_20261216_182147_proxy.log#L27) | `MSP_BUILD_INFO` at 18:22:01.958 returned `Dec 16 2026 18:18:15`, revision `cd65ca3`. `MSP_FEATURE_CONFIG` returned `0x10400488`, with `FEATURE_TELEMETRY` enabled. The complete log contained 6,270 valid MSP requests, 6,268 successful replies, and two rejections. | Temporary image running and USB MSP verified. The feature bit establishes configuration state. |
| [18:29:49](../../tempfiles/com10_20261216_182949_proxy.log#L5) | Windows returned `Access is denied` opening COM10. The first proxy still exchanged MSP through 18:29:59.098. Windows also listed COM12 as a separate `USB Serial Port`. | Duplicate COM10 access was blocked. The identity of the COM12 device remains unconfirmed. |
| [18:30:03](../../tempfiles/com10_20261216_183003_proxy.log#L39) | ROM read flash ID `1f:86:01`, copied flash to IRAM, reported `Starting program` and emitted the startup stream through `FLASHER` at 18:30:12.146. The log contains zero MSP requests. | The capture ends before any application handshake. |
| [18:30:44](../../tempfiles/com10_20261216_183044_proxy.log#L37) | The same startup stream ends at `FLASHER` at 18:30:54.349. The log contains zero MSP requests. | The capture ends before any application handshake. |
| [18:32:20](../../tempfiles/com10_20261216_183220_proxy.log#L5) | COM10 opened. The file contains zero sent or received serial bytes. | Boot and runtime state are unknown. |

The long capture also recorded a restart at 18:29:41.442. Its 51,319-byte sequence from the ROM banner through `FLASHER` was byte-for-byte identical to the two later startup sequences, including the repeated `<` characters. The same Configurator session requested attitude and analog at 18:29:58.822 and received both at 18:29:58.864. The next reply was valid status at 18:29:59.098. The preceding proxy stall notices followed gaps in client polling and were followed by valid replies to the next requests. The reset trigger and the results of any host flash attempts remain unknown. [Restart](../../tempfiles/com10_20261216_182147_proxy.log#L33491) · [Replies after restart](../../tempfiles/com10_20261216_182147_proxy.log#L34160)

## Follow-up at 18:42

COM10 opened at 18:42:06.925. Web Configurator connected at 18:42:10.096 and received the temporary image's `18:18:15` build stamp and feature mask `0x10400488`, with telemetry enabled. Replaying the raw hexadecimal records and all 31 printable chunks yielded 287 valid MSP requests, 285 successful replies, two explicit rejections, and zero checksum-valid MAVLink frames in either direction on COM10. The printable text included AUX switch names from `MSP_BOXNAMES` responses. [Handshake](../../tempfiles/com10_20261216_184206_proxy.log#L5) · [Feature reply](../../tempfiles/com10_20261216_184206_proxy.log#L99) · [Printable MSP payload](../../tempfiles/com10_20261216_184206_proxy.log#L1536)

At 18:42:26.829, Configurator sent `MSP_SET_ARMING_DISABLED` with `00 00` and the firmware acknowledged it. The WebSocket closed at 18:42:26.852. One outstanding `MSP_ANALOG` reply arrived at 18:42:26.865. That is the last captured serial event. USB MSP is request/response, so traffic quieting when the client stops polling is expected. The dedicated MAVLink provider is initialized independently of the Configurator connection. [Disconnect sequence](../../tempfiles/com10_20261216_184206_proxy.log#L1550) · [Telemetry initialization](../../src/main/fc/init.c#L1042)

The operator appended a 15-second Mission Planner timeout and `Sequence contains no elements` from its connection routine. The file has no capture from the ground radio or directly from UART1. The successful USB exchange confirms the firmware was responsive through the disconnect. The build routes MAVLink to UART1 at 115200, and the successful port open and physical TX still require evidence. [Operator notes](../../tempfiles/com10_20261216_184206_proxy.log#L1570) · [UART1 build settings](../../tempfiles/phase_10/uart1_telem/target.h#L11) · [MAVLink port open](../../src/main/telemetry/mavlink.c#L1098)

## UART1 evidence and next capture

The operator later identified the bench radio as the Simplifly SiK 433 MHz, 100 mW kit. The model reference includes an upstream SiK setup guide and lists the radio settings that still need readback. [Simplifly radio reference](../datasheets/simplifly-sik-433/README.md)

COM10 is the onboard CP210x bridge to UART0. The captured streams establish that the firmware ran and enabled telemetry. They leave UART1 TX, the radio's UART input, and radio-to-radio forwarding unobserved. The firmware was configured for 115200 on UART1. The optimization plan lists 57600 for the proposed TARANG radio, so verify the actual radio's configured UART rate before treating a rate mismatch as the cause. [Radio plan](../optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#phase-8--lean-mavlink-v2-telemetry-mission_item_int-5-wp-upload--gcs-integration)

1. Close the COM10 proxy before flashing and save the host flasher output. Reopen one COM10 proxy after the flasher releases the port. Keep Configurator active and capture the `MSP_BUILD_INFO` reply after the boot banner. This gives a positive application-level boot check.
2. In the same boot, capture the telemetry ground unit on its confirmed Windows port. A checksum-valid MAVLink `HEARTBEAT` from `1:1` confirms the end-to-end outbound path. If it is absent, capture the board's UART1 TX at `J2_13` at 115200. A valid heartbeat there places the remaining failure downstream of the board transmitter. [UART1 mapping](../../src/platform/ARIES/serial_uart_aries.c#L58)

## Transmitter source review

The temporary ELF contains the telemetry task, heartbeat encoder, UART1 TX buffer, polled UART TX drain, and bench parameter replies. The serial task calls the TX poll regardless of the USB client, and the poll walks every UART. MAVLink opens its dedicated provider in `MODE_RXTX`; the telemetry code enables an exclusive port while disarmed. A transparent MAVLink radio pair can carry these bytes directly. The radio's configured serial mode, rates, and pairing still require bench confirmation. [Serial task](../../src/main/fc/tasks.c#L180) · [TX drain](../../src/platform/ARIES/serial_uart_aries.c#L304) · [MAVLink port open](../../src/main/telemetry/mavlink.c#L1098)

Two settings deserve attention before changing the driver:

- **The temporary build inherited the USB rate.** It sets UART1 MAVLink to 115200, and the project plan specifies 57600 for the proposed TARANG unit. If the actual radio requires 57600, the two rates must be configured independently. The current bench recovery takes the USB MSP baud from `MAVLINK_TELEMETRY_BAUD`, so changing only that constant would also move UART0 to 57600 after startup validation. [Bench startup assignments](../../src/main/config/config.c#L219) · [Planned TARANG profile](../optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#phase-8--lean-mavlink-v2-telemetry-mission_item_int-5-wp-upload--gcs-integration)
- **The heartbeat depends on a retained stream setting.** `HEARTBEAT` belongs to stream `EXTRA2`, which uses `mavlink_extra2_rate`. Fresh defaults set it to 2 Hz. A retained value of zero disables periodic discovery even when `FEATURE_TELEMETRY` is enabled. The startup recovery restores protocol, port, and baud and leaves that rate intact. The capture has no readback of the rate used in this run. [Fresh defaults](../../src/main/telemetry/telemetry.c#L83) · [Heartbeat scheduling](../../src/main/telemetry/mavlink.c#L1563)

The UART TX drain, MAVLink, and bench MAVLink suites passed 29, 17, and 20 cases respectively. The existing tests exercise the drain and heartbeat in separate fixtures. An end-to-end regression for the temporary profile should load both fresh and retained configuration, assert independent UART0 and UART1 baud and ownership, and verify an unsolicited `1:1` heartbeat and an incoming request/reply over UART1. On the board, capture the TX line before proposing a driver change. The existing `DEBUG_MAVLINK_TELEMETRY` heartbeat counter increments after calling the send routine, so it measures scheduling attempts and cannot certify bytes written to the UART register. [Heartbeat counter](../../src/main/telemetry/mavlink.c#L1398)

## Decision scoring

| Decision | Score | Rationale |
| --- | --- | --- |
| Identify the image by build stamp and verify the MSP frames | 10/10 | The build date, time, and revision match the staged test image and establish application execution. |
| Compare whole startup streams and check for a later response | 10/10 | The matching startup sequences and the successful follow-up requests distinguish startup output from evidence of a terminal failure. |
| Use COM10 alone for a telemetry-device investigation | 5/10 | The capture gives a reliable firmware and USB control, with no observation of UART1 or the radio link. |
| Retain 115200 for the temporary port-only experiment | 7/10 | Keeps the USB baseline comparable. The radio's serial rate is an independent compatibility requirement. |

---

### Follow-Up Engineering Fix & Raw Byte Probe (`2026-12-16 19:56 +05:30`)
- **Log:** [`logs/dev/phase_10_uart1_raw_probe_57600.md`](../../logs/dev/phase_10_uart1_raw_probe_57600.md)
- **Additional Firmware Root Causes Fixed Before `57600` Re-Flash:**
  1. `src/main/io/serial.c`: Guarded `ARIES_FLIGHT_MODE_BENCH_DUAL_USB` USB-mux checks with runtime `MSP_UART == MAVLINK_TELEMETRY_UART`, fixing the silent mux hijack that bound `mavlinkPort->vTable` to `muxVTable` on split `UART0`/`UART1` builds.
  2. `src/main/config/config.c`: Restored `mavlink_extra2_rate = 2U` when retained `.noinit` EEPROM carries `0`.
  3. `src/platform/ARIES/{aries_probe.{c,h},serial_uart_aries.c}`: Implemented opt-in `ARIES_UART1_RAW_PROBE` capture rings outputting `[U1STAT ...]`, `[U1TX ...]`, `[U1RX ...]`, `[U1ERR ...]` on idle `UART0` without breaking release builds (`ARIES_PROBE_DEBUG=0`) or single-read `LSR`.
- **Physical follow-up (`optimization/uart1-mavlink-raw-probe`, Resolved `2026-12-16 20:00 +05:30`):**
  1. `19:32–19:37` ([`com10_20261216_193210_proxy.log`](../../tempfiles/com10_20261216_193210_proxy.log)): Staged `170,460 B` probe booted on `COM10`, sustained concurrent Configurator MSP (`848` hits), and wrote `95,117 B` (`813+` checksum-valid `1:1` MAVLink frames including heartbeats) to `UART1_DR` at `57600`.
  2. `19:44–19:45` ([`com10_20261216_194459_proxy.log`](../../tempfiles/com10_20261216_194459_proxy.log)): Direct `J2_13 <-> J2_15` loopback proved `tx == rx == 7,493 B`, `err=0`, byte-for-byte `[U1TX]`/`[U1RX]` parity @ `57600`.
  3. `19:52–19:54` ([`com10_20261216_195216_proxy.log`](../../tempfiles/com10_20261216_195216_proxy.log) + [`.tlog 19-53-19`](../../tempfiles/2026-12-16%2019-53-19.tlog)): Swapping Air SiK wires on `J2_13`/`J2_15` enabled solid green RF link (`rssi=154..172`, `remrssi=164..172`), blinking yellow telemetry activity LED, and `265/265` Air SiK `51:68 RADIO_STATUS` frames received on `UART1_RX` @ `57600` (`err=0`); user then confirmed the remaining Mission Planner timeout came from setting the wrong baud rate on the Ground SiK / PC port. [Full log & scoring](../../logs/dev/phase_10_uart1_raw_probe_57600.md#8-physical-capture-at-19321937)
