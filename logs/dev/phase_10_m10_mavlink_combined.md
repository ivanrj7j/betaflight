# Phase 10 M10 and ER8 bench with USB MAVLink

## 1. Traceability

Branch `optimization/m10-gps-betaflight-test`, base commit `567c40055`, ARIES v3.0 THEJAS32 at 100 MHz. This follow-up joins the previously tested bench profiles. The board uses USB MAVLink for Mission Planner, the ER8 on UART1, and the Holybro M10 SKU12040 on UART2 with its IST8310 compass on external I²C0. [Phase 8 integration plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#phase-8--lean-mavlink-v2-telemetry-mission_item_int-5-wp-upload--gcs-integration) · [ARIES UART allocation](../../knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md#3-the-3-uart-hardware-pinch--airborne-bus-allocation-rf-01-rf-02)

## 2. Bench scope

The combined image enables M10 UBX and IST8310 alongside the current ER8 receiver, ICM-42688P IMU, BMP388 barometer, ADS1015 battery path, and SPI3 logger. UART0 uses MAVLink at 115200. UART1 uses the existing non-inverted CRSF path. UART2 uses the verified M10 receive-only configuration at the 230400 baud setting. The USB Configurator still uses the separately staged [ER8/M10 MSP image](../../tempfiles/phase_10/betaflight_ARIESV3_er8_m10_bench.bin). The [previous USB MAVLink capture](phase_10_mavlink_usb_bench.md#8-mission-planner-and-proxy-capture-analysis) established transport and identified Mission Planner’s foreground parameter wait. The combined image continues to use background parameter download for that GUI. Battery readings still require a confirmed sense signal and calibration. [Battery evidence](phase_10_m10_battery_sense_capture.md)

## 3. Approved tests

| Case | Arrange, act, and assert | Failure it detects |
| --- | --- | --- |
| Make accepts both options | Request a dry run for `ARIESV3` with `MAVLINK_ONLY` and M10 enabled. Require success. | An option guard blocks the requested artifact before compilation. |
| Target enables both features | Preprocess the real target header with both options. Require GPS and telemetry default bits, three distinct UART assignments, and the M10 compass and existing sensors. | A driver can compile while its feature remains disabled at boot. |
| Clean boot | Start with blank EEPROM and the disarmed flag. Run the production PG loading path with peripheral I/O stubbed. Require all three port assignments, enabled features, and a valid serial configuration. | The old unconditional MSP requirement clears the GPS and receiver assignments. |
| Retained configuration | Write a valid EEPROM image with the GPS disabled, stale baud and autoconfiguration, MSP receiver selection, and modified PID and receiver settings. Reload it. Require receive-only M10 settings, CRSF, and preserved unrelated settings. | A warm upload can leave the M10 idle, send unverified GPS commands, or erase user settings. |
| Retained port conflict | Put MAVLink on UART2, GPS on UART0, and stale MSP claims on UART0 and UART1. Reload. Require exclusive UART0 MAVLink, UART1 CRSF, and UART2 UBX. | A stale owner displaces a bench device even though the correct driver links. |

All five cases failed before the change and pass now. The existing M10 startup replay still consumes captured outdoor NAV-PVT without a command reply. The existing MAVLink suite verifies fix transitions, coordinates, attitude, and battery field encoding. The no-gyro scheduler and CRSF suites exercise receiver service and failsafe behavior. [Build tests](../../src/test/unit/aries_phase8_bench_unittest.py#L75) · [Boot tests](../../src/test/unit/aries_m10_mavlink_boot_unittest.cc#L41)

## 4. Implementation rationale

- [ARIES build options](../../src/platform/ARIES/mk/ARIES.mk#L61) accept `ARIES_M10_GPS_BENCH=1` for `BENCH` and `MAVLINK_ONLY`. The combined [target defaults](../../src/platform/ARIES/target/ARIESV3/target.h#L346) enable GPS and telemetry together.
- [Serial validation](../../src/main/io/serial.c#L470) requires an MSP port when MSP is compiled. Port conflict checks apply to all profiles. The [bench boot recovery](../../src/main/config/config.c#L220) drops stale MSP assignments in a MAVLink-only image and reclaims both peripheral UARTs for the combined image. GPS recovery copies only the interface and startup fields from the existing [reset template](../../src/main/pg/gps.c#L35), preserving the remainder of the GPS settings.
- The VEGA SDK divisor sequence and the STM32 and ESP32 UART receive paths were reviewed. The integration reuses the driver, receive callbacks, and ring buffers. No register address, on-wire baud, clock, or interrupt configuration changed. Firmware debug prints are disabled on the binary MAVLink stream. [VEGA SDK UART](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c#L43) · [STM32 UART RX](../../src/platform/STM32/serial_uart_ll.c#L439) · [ESP32 UART RX](../../src/platform/ESP32/serial_uart_esp32.c#L270)

## 5. Verification and physical acceptance

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=MAVLINK_ONLY ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4
make -C src/test -j4 test_aries_m10_mavlink_boot_unittest test_aries_phase8_mavlink_boot_unittest test_io_serial_unittest test_aries_m10_gps_msp_unittest test_aries_m10_gps_startup_unittest test_aries_m10_gps_bench_unittest test_aries_phase8_mavlink_unittest test_aries_rx_no_gyro_scheduler_unittest test_aries_phase6_i2c_sensors_unittest test_aries_rx_crsf_unittest test_compass_ist8310_unittest test_scheduler_unittest test_serial_feature_map_unittest
python3 -m unittest src/test/unit/aries_phase8_bench_unittest.py src/test/unit/aries_build_verify_script_unittest.py src/test/unit/aries_com_proxy_unittest.py -q
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/betaflight_ARIESV3_combined_mavlink_usb_bench.elf
ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v
```

The build and C++ tests used isolated build directories. **179 C++ tests across 13 targets, 40 Python tests, 12 ELF tests, and 10 build checks passed.** The ELF contains the GPS task, MAVLink GPS serializers, IST8310 reader, CRSF ingress, ICM-42688P and BMP388 code, and the ADS1015 channel scheduler. The linker reported an RWX load segment for the SRAM image.

1. Flash the [combined BIN](../../tempfiles/phase_10/betaflight_ARIESV3_combined_mavlink_usb_bench.bin) using the host VEGA flasher. Connect Mission Planner to the ARIES COM port at **115200**, with **Params Download in BackGround** enabled. UART0 carries binary MAVLink. Observe recurring `HEARTBEAT` from vehicle `1:1`.
2. With the system disarmed, open the MAVLink Inspector. Check changing `RC_CHANNELS_RAW` for the first eight channels and changing `ATTITUDE` when tilting the board with the IMU attached. Check the magnetometer-present bit in `SYS_STATUS`. Outdoors, confirm `GPS_RAW_INT.fix_type=3` and credible coordinates in `GLOBAL_POSITION_INT`.
3. Capture at least 60 seconds with ER8 and M10 active together. Save the Mission Planner `.tlog` and the proxy capture if used. Observe `SYS_STATUS` and `BATTERY_STATUS` with the confirmed battery-sense setup. [MAVLink Inspector](https://ardupilot.org/planner/docs/common-mp-tools.html#MAVLink-Inspector)

**Physical results await the operator’s manual flash and capture.**

## 6. Build audit

| Check | Result |
| --- | --- |
| Branch | `optimization/m10-gps-betaflight-test` |
| ELF | [258,780 B](../../tempfiles/phase_10/betaflight_ARIESV3_combined_mavlink_usb_bench.elf) |
| Linked SRAM | 165,734 B of 247,808 B, with 82,074 B free |
| Entry | `0x00202000` |
| Opcodes | Zero RVC, M-extension, and hardware floating-point instructions |
| Double precision | Zero software double helpers |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter registry | 1,176 B |
| SRAM end | `0x0022a770` |
| BIN parity | 131,140 B, matches the ELF payload |

BIN SHA-256 `559dff0cf566178eb0dd710d8f9831f18710be6d3c4333d347689054681d8902`.

## 7. Retrospective

| Decision | Score | Rationale |
| --- | ---: | --- |
| Combine the two existing opt-ins | 10/10 | Reuses physically observed wiring and avoids allocating an unverified telemetry-radio UART. |
| Apply the MSP minimum based on the compiled protocol | 10/10 | Removes the source of the destructive fallback and keeps real port conflicts checked. |
| Recover only the bench transport settings on retained configurations | 9/10 | Reuses the known M10 startup defaults and preserves tune settings. Independent host tests passed, and board coexistence remains to be measured. |

The key boot failure was exposed after preprocessing because the desired drivers were already selectable in the header. The configuration-path tests caught the invalid MSP assumption and the retained port state before the first combined flash.

## 8. Subsequent COM9 capture and booted profile

On Dec 16 the proxy opened COM9 at 115200. Configurator handshakes at 07:13:58 and 07:14:34 both returned an `MSP_BUILD_INFO` stamp of **Dec 15 2026 19:09:11**. The stamp and live `[HBHEX]`, `[M10]`, and `[RX1]` diagnostics match the earlier [ER8/M10 Configurator probe ELF](../../tempfiles/phase_10/betaflight_ARIESV3_er8_m10_bench_probe.elf). The combined USB MAVLink ELF excludes MSP and the thin-probe diagnostics. This identifies the running profile. The capture does not show which file the flasher opened or why the earlier profile booted. [First build reply](../../tempfiles/com9_20261216_071305_proxy.log#L257) · [Second build reply](../../tempfiles/com9_20261216_071305_proxy.log#L4040)

The checksum-validated replay found 1,042 MSP frames from the board and zero MAVLink frames. From 07:15:41 onward, Mission Planner sent 13 MAVLink heartbeats and 28 stream requests through the proxy, all from `255:190`. No heartbeat came back from the vehicle. `[HBHEX]` was the running probe's text diagnostic. This rules out a Mission Planner parameter wait in this run because vehicle discovery never occurred. [Mission Planner connect and first TX heartbeat](../../tempfiles/com9_20261216_071305_proxy.log#L7373)

The combined-image bench verdict remains pending. For the next run, select [`betaflight_ARIESV3_combined_mavlink_usb_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_combined_mavlink_usb_bench.bin) explicitly in the host flasher and check its SHA-256 against section 6. Keep the first few seconds of proxy RX after the flasher releases COM9. The expected discriminator is a checksum-valid MAVLink `HEARTBEAT` from system/component `1:1` at 115200.
