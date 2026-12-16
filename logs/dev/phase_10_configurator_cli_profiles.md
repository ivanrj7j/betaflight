# Phase 10 combined-device USB Configurator builds

## 1. Traceability

ARIES v3.0, `optimization/m10-gps-betaflight-test`, base `567c40055` with the combined bench work in the working tree. Both requested images use the existing M10 device set and assign USB UART0 to Betaflight Configurator at 115200. [Original profile split](opt_phase_05_flight_mode_cli_msp_split.md) · [Combined USB MAVLink bench](phase_10_m10_mavlink_combined.md)

## 2. Configurator and CLI image

The existing `BENCH` profile retains full MSP and CLI. The linked image has Timer 1 PWM motor output, SPI0 ICM-42688P, ER8 CRSF, the M10 GPS task, IST8310, BMP388, and ADS1015. Mission Planner uses the separate [combined USB MAVLink image](../../tempfiles/phase_10/betaflight_ARIESV3_combined_mavlink_usb_bench.bin).

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_cli_bench.elf
ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -q
```

The [BIN](../../tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_cli_bench.bin) is **185,296 B** and the [ELF](../../tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_cli_bench.elf) is **320,980 B**. Linked SRAM is **218,830 B**, with **28,978 B** free within the **247,808 B** verifier ceiling. Entry is `0x00202000`. All **10 build checks** and **12 ELF tests** passed, with zero RVC, M-extension, or FPU instructions. The trap vector is `0x00202140`, the PG registry is 1,148 B, and `_end` is `0x002376d0`. The binary hash is `4a3c31a215c8dc7059fb94d9c4ca234d1b1018c3de4b5d664afb9b797c6a78a5`.

## 3. Configurator-only test-first scope

Use full MSP on `BENCH` with an explicit `ARIES_BENCH_CLI=0` option, keeping the same device set and existing port assignments. The current `LEAN_MSP` mode trims additional MSP handlers, while the requested pair varies CLI support. Tests exercise Make, the target preprocessor, and the real MSP parser using fake UART0 registers and known GPS state.

| Test | Arrange, act, and assert | Baseline |
| --- | --- | --- |
| Build option propagation | Select `ARIES_BENCH_CLI=0` on the M10 BENCH target. Inspect the compiler flags for the opt-out. | Fails because Make does not pass the option. |
| Profile contents | Preprocess BENCH with both CLI settings. Require CLI absence only on the opt-out, full MSP on USB, and the same GPS, compass, gyro, barometer, battery, receiver, and motor feature flags. | Fails because the opt-out still defines CLI. |
| USB GPS readback after CLI trigger bytes | Feed interactive and binary CLI delimiters through the UART0 fixture. Require no CLI entry and a valid MSP GPS fix reply afterward. | Fails because the existing parser enters CLI. |

All three new tests passed after implementation. The broader regression run passed 60 C++ cases and 34 Python cases. [Profile tests](../../src/test/unit/aries_phase8_bench_unittest.py) · [Configurator-only wire test](../../src/test/unit/aries_m10_configurator_only_unittest.cc)

## 4. Configurator-only image

The build option `ARIES_BENCH_CLI=0` disables CLI and CLI-only passthrough in the target header, and excludes the CLI source. Full MSP remains available. Functions that explicitly use the CLI, including the CLI tab and CLI-backed commands, require the CLI-enabled image. The firmware still uses the same UART configuration and device drivers. The review compared the [VEGA SDK UART setup](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c#L43), [STM32 interrupt receive](../../src/platform/STM32/serial_uart_ll.c#L439), and [ESP32 interrupt receive](../../src/platform/ESP32/serial_uart_esp32.c#L270).

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4
make -C src/test -j4 test_aries_m10_configurator_only_unittest test_aries_m10_gps_msp_unittest test_aries_msp_cli_full_protocol_unittest test_aries_phase5_opt_unittest test_aries_m10_gps_bench_unittest test_aries_rx_no_gyro_scheduler_unittest test_aries_m10_mavlink_boot_unittest
python3 -m unittest src/test/unit/aries_phase8_bench_unittest.py src/test/unit/aries_build_verify_script_unittest.py -q
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_only_bench.elf
```

The [BIN](../../tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_only_bench.bin) is **142,184 B** and the [ELF](../../tempfiles/phase_10/betaflight_ARIESV3_combined_configurator_only_bench.elf) is **267,168 B**. Linked SRAM is **175,342 B**, with **72,466 B** headroom. The entry point, trap vector, and PG registry match the CLI image, and `_end` is `0x0022ccf0`. All **10 build checks** and **12 ELF tests** passed, with zero RVC, M-extension, or FPU instructions. The BIN matches the ELF loadable bytes. The binary hash is `58310693e85b8ee25d1b8119907f41bda4499986592b56228d241940c4b39691`. Both build logs contain the linker warning about read, write, and execute permissions on the SRAM load segment.

## 5. Physical bench

After flashing the named BIN from the host, connect at 115200 with the board disarmed. Expect the Configurator MSP handshake to show `ARV3` in both builds. Check Receiver, Sensors, and GPS. The CLI-enabled image also responds to `version` in the CLI tab. Capture the proxy session for each image. These builds use MSP on USB, with debug prints disabled.

| Decision | Score | Rationale |
| --- | ---: | --- |
| Rebuild the existing full BENCH profile first | 10/10 | Provides an audited image from the current working tree with every requested Configurator and CLI path. |
| Keep full MSP in the CLI-free test contract | 9/10 | Keeps the device-related MSP command set consistent between the two requested images. CLI-dependent requests are outside the CLI-free contract. |

## 6. Configurator-only physical capture on December 16

The [COM9 capture](../../tempfiles/com9_20261216_073152_proxy.log) confirms the Configurator-only image booted. The board reported `ARV3` and build stamp `Dec 16 2026 07:28:02`, which matches the staged 142,184 B binary. The CLI-enabled image reports `07:28:12`. The capture begins at serial open and includes the bootloader copying from flash. The host flasher selection and write operation are outside the capture.

| Proxy time | Wire evidence |
| --- | --- |
| 07:31:52.392–07:31:57.209 | COM9 opened at 115200. The VEGA bootloader copied from flash, started the program, and the board printed `Flash Initialized`. |
| 07:32:05.976–07:32:09.708 | Web Configurator connected over WebSocket. The board answered the MSP handshake, then returned attitude, status, and battery data. |
| 07:32:09.720–07:32:10.193 | The client read feature, beeper, arming, sensor, receiver, and advanced settings. That request sequence is consistent with opening the Configuration page. |
| 07:32:13.703–07:32:14.254 | The client sent configuration writes, then requested `MSP_EEPROM_WRITE` and `MSP_REBOOT`. The board acknowledged the save and firmware reboot. The feature, receiver, and arming payloads matched the prior readback. The advanced payload requested `pid_process_denom` 1 after a readback of 8. The saved effective value after reboot was not read back. |
| 07:32:15.490–07:32:15.709 | The board returned analog and status data again on the same serial session. The Web Configurator closed its socket at 07:32:15.703. |
| 07:32:21.107–07:32:52.539 | A second WebSocket client sent `2probe`, 13 checksum-valid MAVLink v1 `HEARTBEAT` frames and 14 `REQUEST_DATA_STREAM` frames. The sender was system 255, component 190. COM9 had no receive traffic during this connection. The client closed with EOF. |

CRC verification on both byte streams, including printable chunks that carried portions of MSP frames, found 199 MSP requests, 193 successful board replies, and four explicit MSP rejections. The rejected requests were the build-key text query, the RTC write, and the beeper configuration read and write. The post-reboot MSP replies confirm UART0 was still working. USB MAVLink is compiled only in `MAVLINK_ONLY`, so Mission Planner's zero board heartbeats on this `BENCH` image match the [linked profile selection](../../src/platform/ARIES/target/ARIESV3/target.mk#L152). The sent feature mask also matched the original mask and left the telemetry bit clear.

| Verification decision | Score | Rationale |
| --- | --- | --- |
| Identify the running build through `MSP_BUILD_INFO` | 10/10 | The reported timestamp exactly matches the staged Configurator-only binary and distinguishes its paired CLI build. |
| Validate both directions at the proxy | 10/10 | The CRC-checked frames and shared COM9 session establish working USB MSP and an outbound-only GCS exchange. |
| Credit only the observed bench checks | 10/10 | The Configurator connection, settings save, and recovery are on wire. Peripheral operation, the CLI-enabled variant and the combined MAVLink image require their own captures. |

This analysis adds no firmware changes or tests. The existing size, origin, and instruction checks in Section 4 apply to the identified artifact. The user performed the flash on the host.
