# Phase 10 all-device USB Configurator and MAVLink bench

## 1. Traceability

2026-12-16, ARIES v3.0 THEJAS32 at 100 MHz, branch `optimization/m10-gps-betaflight-test`, base `567c40055`. [Approved tests](phase_10_dual_usb_bench_test_plan.md) · [Serial micro-plan](../../PLAN/03_SERIAL_COMMUNICATION_MSP_AND_CLI.md) · [Prior physical trace](phase_10_configurator_cli_profiles.md#6-configurator-only-physical-capture-on-december-16)

## 2. Bench scope

One `BENCH_DUAL_USB` firmware image contains full MSP, bidirectional USB MAVLink and the current ARIES drivers. The USB lead uses UART0 at 115200 and requires the updated COM proxy for two active applications. UART1 retains non-inverted ER8 CRSF and UART2 retains receive-only M10 UBX. The same ELF links Timer 1 PWM, the ICM-42688P IMU, IST8310 compass, BMP388 barometer, ADS1015 battery sense, and the SPI3 logger. The board's battery source is ADS1015. The INA219 has a separate bench probe. [Battery-source bench record](phase_10_m10_battery_sense_capture.md#8-ina219-follow-up)

## 3. Unit and integration test rationale

- [Build profile tests](../../src/test/unit/aries_phase8_bench_unittest.py) run ARIESV3 Make and preprocess the target. The previous firmware modes behaved as built and failed the combined-profile assertions. The device flags and pin assignments preserve the previous wiring.
- [Boot tests](../../src/test/unit/aries_dual_usb_boot_unittest.cc) initialize real parameter groups and the production serial pin configuration. Fresh and retained images must offer USB MSP and disarmed MAVLink without losing an unrelated tune. A mock UART allows the test to verify exactly one UART open, two logical handles, and that closing one handle leaves the other open.
- [Wire and parameter tests](../../src/test/unit/aries_dual_usb_mavlink_unittest.cc) feed actual serial transport and MAVLink handlers from a fake UART. A mixed-stream test splits the MSP header and interleaves a GCS parameter request. Malformed framing, partial-frame recovery, count, wire type, target filtering and requested-index readback cover the cases that could otherwise strand both clients or prevent startup.
- [Proxy tests](../../src/test/unit/aries_com_proxy_unittest.py) use captured GCS frames, fragmented input and a mock blocked client. They verify routing isolation, reconnect and bounded buffering. An independent live localhost check used a real binary WebSocket and raw TCP socket. The TCP socket received a vehicle heartbeat before sending anything, and both directions preserved the bytes of each complete frame.

## 4. Code rationale

The ARIES USART owner opens UART0 once in the normal serial layer and exposes two logical receive queues. A cooperative serial poll snapshots up to 160 bytes per tick, recognizes MSP v1/v2 and MAVLink v1/v2 frame lengths, and enqueues whole frames. The existing parsers still handle commands and CRC checks. Each producer places complete replies on the common TX ring in its task context. MAVLink reserves ring capacity for an MSP response. Neither logical handle is released as part of the old armed/disarmed telemetry handoff. The VEGA SDK UART setup and the STM32 and ESP32 IRQ receive paths were checked before implementation. The transport reuses the existing UART rings and baud setup. [Serial transport](../../src/main/io/serial_usb_mux.c) · [VEGA SDK](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c) · [STM32](../../src/platform/STM32/serial_uart_ll.c) · [ESP32](../../src/platform/ESP32/serial_uart_esp32.c)

The host proxy takes the physical COM port once. The Configurator endpoint supports WebSocket and TCP, and the MAVLink endpoint uses TCP. Each connection holds its own partial input and has a bounded output queue. A blocked client cannot delay the serial reader. The original one-client mode remains available when the MAVLink endpoint argument is absent. [Host proxy](../../scripts/com_proxy.py)

The GCS parameter list contains the true firmware year, month and patch as three read-only `REAL32` values. A read-by-name or index supports retries. Writes return the actual stored value. Configuration stays in MSP. The dual USB bench defaults to CLI off and leaves the existing bench profiles selectable. [MAVLink dispatch](../../src/main/telemetry/mavlink.c) · [Build option](../../src/platform/ARIES/mk/ARIES.mk)

## 5. Build and bench procedure

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j6
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/betaflight_ARIESV3_all_devices_configurator_mavlink_usb_bench.elf
ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v
python3 scripts/com_proxy.py COM9 --mavlink-port 5760
```

Flash the named BIN manually from the host. After the flasher releases the port, start the updated proxy. Connect Configurator in Manual mode to `ws://127.0.0.1:5761` or desktop TCP to `127.0.0.1:5761`. Connect Mission Planner using TCP to `127.0.0.1:5760` in the same boot. Check that Configurator reports `ARV3` and build stamp `Dec 16 2026 07:51:40`. Check that Mission Planner sees the vehicle heartbeat from system/component `1:1` and the three build parameters. Both clients should remain active while telemetry updates. Save the proxy capture and Mission Planner tlog. [Verification output](phase_10_dual_usb_bench.log) · [Physical COM9 result](#8-physical-com9-result)

## 6. Ten-point build audit

| Check | Result |
| --- | --- |
| Active branch | `optimization/m10-gps-betaflight-test` |
| ELF | [300,552 B](../../tempfiles/phase_10/betaflight_ARIESV3_all_devices_configurator_mavlink_usb_bench.elf) |
| Linked SRAM | 204,218 B of 247,808 B, leaving 43,590 B |
| Entry address | `0x00202000` |
| Opcode audit | 0 compressed, 0 M-extension, 0 hardware floating-point instructions |
| Software floating point | 0 double-precision helpers |
| Trap address | `0x00202140`, 64-byte aligned |
| PG registry | 1,176 B |
| SRAM end | `0x00233dc0` |
| Flashable BIN parity | [166,884 B](../../tempfiles/phase_10/betaflight_ARIESV3_all_devices_configurator_mavlink_usb_bench.bin), matches ELF payload |

BIN SHA-256 `f63e870d86bf4bc2a1aa8514b18c741585d71163b3b21f0c274b5760eb11a0d6`. All ten build audits and twelve ELF tests passed. The linker emitted its existing RWX SRAM load-segment warning.

## 7. Decision scores

| Decision | Score | Basis |
| --- | --- | --- |
| Require both protocols from one build and one boot | 10/10 | The previous named builds each omitted a required USB protocol. Build, transport and bench acceptance now cover both simultaneously. |
| Reuse the USB UART and physical port driver | 9/10 | The verified board wiring leaves the other two UARTs occupied. Host and firmware tests exercise the shared port. Physical timing and connected application behavior still await the bench. |
| Keep complete frames and independent client queues | 9/10 | This preserves parser boundaries and gives a stalled host connection no ownership of the other stream. It limits each receiver to bounded buffering under saturation. |
| Reply with three read-only firmware parameters | 10/10 | The physical run returned all three values and continued Mission Planner command replies and telemetry. The operator confirmed success. |

## 8. Physical COM9 result

The operator confirmed the run succeeded. The [December 16 COM9 capture](../../tempfiles/com9_20261216_075732_proxy.log) identifies the target as `ARV3` and the build as `07:51:40`, matching the combined image. COM9 was open at 115200 for the whole capture.

| Proxy time | Wire evidence |
| --- | --- |
| 07:57:33.348 | First captured MAVLink heartbeat from vehicle `1:1`. |
| 07:57:41.782–07:57:57.090 | Web Configurator connected and exchanged MSP. The board acknowledged save and reboot at 07:57:55.583 and 07:57:55.740. The serial stream carried 171 checksum-valid MAVLink frames, including 28 heartbeats, during the Configurator connection. |
| 07:58:04.424 | Mission Planner connected as a second WebSocket session after Configurator closed. The capture does not exercise concurrent client sockets or the dedicated TCP endpoint on hardware. |
| 07:58:06.151–07:58:06.272 | One `PARAM_REQUEST_LIST` from `255:190` received `BF_FW_YEAR=2026`, `BF_FW_MONTH=12`, and `BF_FW_PATCH=0`, with count 3 and indices 0–2. |
| Through 07:59:29.029 | Mission Planner's connection window contained 1,026 valid board MAVLink frames, including 167 heartbeats and 19 command ACKs. |

The full capture contains 266 checksum-valid MSP requests, 258 successful board replies, six explicit MSP rejections, and 1,384 valid board MAVLink frames. This verifies on-board USB MSP and MAVLink coexistence and Mission Planner parameter startup. Simultaneous application sockets passed the host loopback test and remain unverified on hardware. The Configurator sensor masks were zero and the MAVLink stream contained no GPS reports. Attached-device operation and battery accuracy remain open for this build.

| Verification decision | Score | Basis |
| --- | --- | --- |
| Identify the common image and check UART traffic | 10/10 | The reported build stamp matches the staged image. The checksum replay confirms MSP replies and vehicle heartbeats during the same Configurator session. |
| Credit the exact client sequence | 10/10 | Client timestamps show sequential applications. The host test covers the concurrent endpoint behavior independently. |
