# Phase 10 temporary UART1 telemetry build and capture

## Traceability and build configuration

December 16, 2026 on `optimization/m10-gps-betaflight-test` at `cd65ca310`. The ARIESV3 test image retains the previous `BENCH_DUAL_USB` feature set, including M10 support and Mission Planner parameter replies, with CLI and debug logging disabled. Its temporary target configuration moves MAVLink to UART1, releases the ER8 assignment, and selects the standard serial path for USB MSP and UART1 MAVLink. [Prior USB bench](phase_10_dual_usb_bench.md) · [Temporary target settings](../../tempfiles/phase_10/uart1_telem/target.h) · [Temporary Make settings](../../tempfiles/phase_10/uart1_telem/target.mk)

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 TARGET_DIR=tempfiles/phase_10/uart1_telem OBJECT_DIR=tempfiles/phase_10/uart1_telem/obj/main BIN_DIR=tempfiles/phase_10/uart1_telem/obj -j6
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/temporary_uart_telem.elf
```

## Verification

Target preprocessing compared the temporary image with the prior bench and isolated the UART changes and USB mux flag. The 47 existing host cases covered boot, dual USB MAVLink, M10 startup, and MSP GPS regression behavior. Twelve ELF checks passed against the temporary binary. No production code or unit tests changed during the capture review. [Build output](../../tempfiles/phase_10/uart1_telem/build.log)

| Audit | Result |
| --- | --- |
| Branch | `optimization/m10-gps-betaflight-test` |
| ELF | [298,368 B](../../tempfiles/phase_10/temporary_uart_telem.elf) |
| Linked SRAM | 201,434 of 247,808 B, leaving 46,374 B |
| Entry | `0x00202000` |
| Opcode audit | Zero compressed, M-extension, and hardware floating-point instructions |
| Floating-point helpers | Zero double-precision helpers |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter registry | 1,176 B |
| SRAM end | `0x002332e0` |
| BIN parity | [165,412 B](../../tempfiles/temporary_uart_telem.bin), matches ELF payload |

BIN SHA-256 `10b27fdcaf1fab04cf99fb8331e629317e2c5bc881b549198cf038b12c389928`.

## Physical result and review

The capture identifies the temporary firmware and verifies USB MSP before and after an observed restart. One subsequent proxy could not open COM10 while the first proxy still exchanged MSP. The other three short captures lack a post-boot application handshake. UART1 output, the radio connection, and the host flasher result remain unverified. The dedicated knowledge-base session keeps the capture timeline, evidence criteria, and decision scoring for the next run. [UART1 telemetry bench session](../../knowledgebase/integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md)

The 18:42 follow-up verified the same build and USB MSP through a normal Configurator disconnect. The final USB reply followed the WebSocket close by 13 ms and answered a request sent before disconnect. The operator reported a separate Mission Planner timeout. UART1 was outside this capture. [Follow-up replay](../../knowledgebase/integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md#follow-up-at-1842)

---

## Follow-Up Update (`2026-12-16 19:56 +05:30`)
- Full TDD, implementation, and ELF audit recorded in [`logs/dev/phase_10_uart1_raw_probe_57600.md`](phase_10_uart1_raw_probe_57600.md).
- Resolved split-port `serial.c` USB-mux hijack, retained `.noinit` `mavlink_extra2_rate == 0` guard in `config.c`, and added opt-in `ARIES_UART1_RAW_PROBE` raw `UART1` byte hex logging (`57600` + `M10` GPS + `MAVLink` + `USB MSP`, `170,460 B`, SHA-256 `ddfea3fb6c8937439cb4873c34d45fab6f6e145ee8be21e36190df4793716d95`).
- The 19:32–19:37 capture verified UART1 register writes at 57600 (`95,117 B` TX) and USB Configurator on `COM10`; subsequent `19:44` `J2_13 <-> J2_15` loopback proved `tx == rx == 7,493 B` (`err=0`), and post-swap `19:52` SiK capture proved `265/265` Air SiK `RADIO_STATUS` frames on `UART1_RX` (`57600`, `err=0`) before the user confirmed the wrong PC Ground SiK baud rate had been selected in Mission Planner. Committed on branch `optimization/uart1-mavlink-raw-probe`. [Capture replay & resolution](phase_10_uart1_raw_probe_57600.md#8-physical-capture-at-19321937)
