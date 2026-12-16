# Phase 10 USB MAVLink bench with Mission Planner

## 1. Traceability

2026-12-16, `optimization/m10-gps-betaflight-test` at `567c40055`. ARIES v3.0 with THEJAS32 at 100 MHz. The operator has the board and USB cable for this run. The external receiver, GNSS, IMU, battery instrumentation, and telemetry radio are unavailable until the lab session. [Optimization plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)

## 2. Scope

Connect Mission Planner to the ARIES board over the onboard USB-UART and verify the existing Betaflight MAVLink transport. The earlier Phase 9.1 capture established the protocol on UART0 with a host harness. This run checks the current branch build and the Mission Planner user interface. [Earlier transport result](opt_phase_09_nav_estimator_holds_and_failsafe.md#phase-91-retest-result)

## 3. Host test coverage

| Existing suite | Result | What it checks for this bench |
| --- | ---: | --- |
| `aries_phase8_mavlink_unittest` | 17/17 | MAVLink framing, routing, checksums, and command replies. A valid heartbeat alone leaves the command return path unproven. |
| `aries_phase8_mavlink_boot_unittest` | 6/6 | UART0 ownership and default recovery with the existing boot configuration. Retained serial claims can otherwise prevent MAVLink from opening the port. |
| `telemetry_mavlink_mission_unittest` | 32/32 | Host coverage for staged mission transfer and error handling. Mission transfer is outside the bare-board USB acceptance. |
| `aries_msp_cli_full_protocol_unittest` and `aries_m10_gps_msp_unittest` | 10/10 and 13/13 | Baseline MSP and GNSS readback checks for returning to the ER8/M10 profile. |

## 4. Build selection

The existing `MAVLINK_ONLY` profile assigns MAVLink v2 to UART0 at 115200 and removes MSP and CLI from this image. The earlier ER8/M10 image remains available at its named path. No firmware source changed. Mission Planner normally requests the parameter list after finding the vehicle, and the Betaflight MAVLink dispatch in this build lacks a parameter-list handler. Mission Planner's **Params Download in BackGround** setting allows the UI to proceed while the download runs. [Target profile](../../src/platform/ARIES/target/ARIESV3/target.h#L309) · [MAVLink dispatch](../../src/main/telemetry/mavlink.c#L903) · [Mission Planner connect code](https://github.com/ArduPilot/MissionPlanner/blob/master/MainV2.cs#L1639) · [Planner setting label](https://github.com/ArduPilot/MissionPlanner/blob/master/GCSViews/ConfigurationView/ConfigPlanner.resx#L2408)

## 5. Results and board acceptance

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=MAVLINK_ONLY ARIES_M10_GPS_BENCH=0 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4
make -C src/test -j4 test_aries_phase8_mavlink_unittest test_aries_phase8_mavlink_boot_unittest test_telemetry_mavlink_mission_unittest test_aries_msp_cli_full_protocol_unittest test_aries_m10_gps_msp_unittest
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/betaflight_ARIESV3_mavlink_usb_bench.elf
python3 src/test/unit/aries_elf_invariants_unittest.py -v
```

The actual build and host tests used isolated output directories, and the staged ELF, BIN, and canonical build outputs match. The host run passed 78 cases. The ELF suite passed 11 checks and skipped the M10-specific check. The linker reported an RWX load segment for the SRAM image.

1. Close Configurator and the COM proxy. Flash the [117,996 B USB bench BIN](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_usb_bench.bin) with the host VEGA flasher, allow the flasher to release the port, and open the ARIES COM port at 115200 in Mission Planner. Use the background parameter setting if available. [Flashing guide](../../Flash_GUIDE.md)
2. Accept when Mission Planner discovers system 1, component 1, and incoming packets continue for 60 seconds with the vehicle disarmed. UART0 carries binary MAVLink frames. A plain text monitor will show binary data. Live GPS, battery readings, and attitude movement require the corresponding external hardware.
3. Save Mission Planner's connection result and its `.tlog`. If the UI fails to connect, close it and run `python scripts/phase8_mavlink_test.py COM9 --baud 115200 --transport-only` using the actual ARIES port. In this profile the harness can report absent GPS and mission messages. Use target discovery and command acknowledgement to assess the USB transport.

**Physical USB transport passed.** Mission Planner 1.3.83 logged sustained telemetry and command replies from system 1, component 1. The parameter download and Configurator handshake did not complete. See the capture analysis in section 8.

## 6. Build audit results

| Check | Result |
| --- | --- |
| Permitted branch | `optimization/m10-gps-betaflight-test` |
| ELF | [240,248 B](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_usb_bench.elf) |
| Linked SRAM | 151,706 of 247,808 B, 96,102 B headroom |
| Execution origin | `0x00202000` |
| Opcodes | Zero RVC, hardware M-extension, and FPU instructions |
| Double precision | Zero soft double helpers |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter registry | 1,148 B |
| SRAM end | `0x002270a0` |
| BIN parity | 117,996 B, matches ELF loadable bytes |

BIN SHA-256 `f89fa02448cdf6bab780c6835b6e4d72e7fd57aaed7e553a90b1b35c9aa8bfc0`.

## 7. Decision scoring

| Decision | Score | Rationale |
| --- | ---: | --- |
| Build the existing USB profile from current HEAD | 10/10 | Gives the operator a paired and audited artifact without changing the firmware or relying on an older build hash. |
| Capture Mission Planner discovery and sustained packets on a bare board | 10/10 | Proves the USB transport and GCS reception even when the external data sources are unavailable. |
| Run the parameter fetch in the background | 8/10 | Version 1.3.83 supports this path. The captures do not show whether it was enabled, and successful parameter download requires a firmware handler. |

## 8. Mission Planner and proxy capture analysis

Each Mission Planner record contains a timestamp and one MAVLink frame. I checked every frame against the dialect CRC and matched the raw bytes from the two proxied sessions to the corresponding UART captures. The middle and last files matched 897 and 1,470 frames respectively. The first file predates the proxy clients, and its connection endpoint is unverified. Times below use the host log clock. [Run 1 proxy](../../tempfiles/com9_20261216_063840_proxy.log) · [Run 2 proxy](../../tempfiles/com9_20261216_064216_proxy.log)

| Mission Planner capture | Logged packet interval | Frames from ARIES `1:1` | List requests to `1:1` / parameter replies | Reported battery voltage |
| --- | --- | ---: | ---: | ---: |
| [06:37:23 file](../../tempfiles/2026-12-16%2006-37-23.tlog) | 06:37:25.228–06:38:49.584 | 1,024, including 167 heartbeats | 16 / 0 | 6.32–6.57 V |
| [06:39:16 file](../../tempfiles/2026-12-16%2006-39-16.tlog) | 06:39:44.290–06:40:48.036 | 771, including 126 heartbeats | 16 / 0 | 6.31–6.42 V |
| [06:42:20 file](../../tempfiles/2026-12-16%2006-42-20.tlog) | 06:42:22.437–06:44:08.412 | 1,275, including 209 heartbeats | 25 / 0 | 6.28–6.39 V |

- **Mission Planner parameter download stalled.** Across all sessions, 57 valid `PARAM_REQUEST_LIST` packets targeted `1:1`. No `PARAM_VALUE` returned. The two proxied sessions delivered all 41 of their list requests to COM9 as recorded at the proxy. In each session the board also answered `MAV_CMD_REQUEST_MESSAGE` with an accepted acknowledgement and `AUTOPILOT_VERSION`. The existing Betaflight dispatcher lacks a parameter-list handler. Mission Planner 1.3.83 starts by expecting at least one parameter and repeats the whole-list request after roughly four seconds. With no reply, its retry count stays unchanged. The observed median retries were 4.048, 4.050, and 4.055 seconds. Normal foreground parameter loading explains the reported **Getting Params** wait. [Betaflight dispatch](../../src/main/telemetry/mavlink.c#L903) · [Mission Planner 1.3.83 retry loop](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs#L2051) · [Foreground and background branches](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/MainV2.cs#L1629)
- **Configurator reached the proxy and sent valid MSP.** At 06:40:48.344 the browser WebSocket connected. The proxy forwarded three checksum-valid `MSP_API_VERSION` requests at 06:40:48.360, 06:40:49.359, and 06:40:50.361. The board sent MAVLink throughout that window and returned zero MSP replies. The `MAVLINK_ONLY` profile assigns UART0 to MAVLink and excludes the MSP parser and transport. The Configurator client closed at 06:40:56.368. [Configurator capture](../../tempfiles/com9_20261216_063840_proxy.log#L2465) · [UART0 profile](../../src/platform/ARIES/target/ARIESV3/target.h#L309) · [MSP source exclusions](../../src/platform/ARIES/target/ARIESV3/target.mk#L160)
- **The voltage was sent by the board.** `SYS_STATUS.voltage_battery` contains the voltages shown in the table. The firmware populates this field from `getBatteryVoltage()`, and the target defaults to the ADS1015 ADC for VBAT. The captures confirm the reading on the wire and leave its accuracy unresolved. [MAVLink battery output](../../src/main/telemetry/mavlink.c#L1069) · [ADC default](../../src/platform/ARIES/target/ARIESV3/target.h#L200) · [Existing battery-sense evidence](phase_10_m10_battery_sense_capture.md)

The initial COM9 access denial cleared at 06:38:50.157. The earlier `.tlog` overlaps that interval and establishes that Mission Planner was receiving, but it does not record which process owned COM9. The Run 1 board reboot occurred at 06:41:31 after both clients disconnected. The bootloader output establishes the reboot, and its trigger remains unknown. Neither event explains the later repeatable request-without-reply behavior. The captures identify the running USB MAVLink profile and do not carry the flashed image's SHA-256.

For a telemetry-only Mission Planner retry, version 1.3.83 provides **Config → Planner → Params Download in BackGround**. This moves the unfinished download out of foreground connection setup. Use the [ER8/M10 BENCH binary](../../tempfiles/phase_10/betaflight_ARIESV3_er8_m10_bench.bin) for USB Configurator. Simultaneous use of the two clients on a single board requires a port assignment that gives each protocol a supported endpoint. [Mission Planner setting](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/GCSViews/ConfigurationView/ConfigPlanner.resx#L2408)

## 9. Device checks with this binary

The USB bench ELF links the ER8 CRSF decoder and receiver scheduler fix, ICM-42688P, ADS1015, LIS3MDL, BMP388, and the SPI3 logger. It lacks the M10 UBX path, IST8310, and an INA219 meter source. This earlier binary was built with `ARIES_M10_GPS_BENCH=0`. The later [combined bench image](phase_10_m10_mavlink_combined.md) enables the M10 drivers with USB MAVLink. [Target sensor selection](../../src/platform/ARIES/target/ARIESV3/target.h#L194) · [Profile constraint](../../src/platform/ARIES/mk/ARIES.mk#L59) · [MAVLink send table](../../src/main/telemetry/mavlink.c#L1429)

Connect at 115200, enable background parameter download, and open **Ctrl+F → MAVLink Inspector**. Keep the controller disarmed. Capture a USB-only baseline, power down to attach each device, and start a new `.tlog` for each setup. [MAVLink Inspector](https://ardupilot.org/planner/docs/common-mp-tools.html#MAVLink-Inspector)

| Device | Evidence available in Mission Planner | Acceptance for the bench |
| --- | --- | --- |
| ER8 on UART1 | `RC_CHANNELS_RAW` reports the first eight processed channels. | Move each of the four sticks and the first four mapped AUX controls. The corresponding values should move and settle. This tests receiver input with USB MAVLink. CRSF return telemetry is disabled in this build. |
| ICM-42688P gyro and accelerometer | `ATTITUDE` reports estimated roll, pitch, and yaw. The rate fields in this message are fixed at zero. | With the IMU attached at boot, tilt the assembly by hand. Roll and pitch should respond in the expected directions and settle when held level. |
| ADS1015 | Board-reported voltage and current in `SYS_STATUS` and `BATTERY_STATUS`. | Compare the USB-only baseline with a known pack reading from an independent meter and the confirmed sense wiring. The existing 6.28–6.57 V readings leave voltage accuracy open. |
| BMP388 and LIS3MDL | Detection in `SYS_STATUS.onboard_control_sensors_present`. Estimated altitude and heading in `VFR_HUD` are indirect indicators. | Check the respective status bit after boot, then check whether altitude or heading responds. Raw pressure and magnetic XYZ are outside this MAVLink send table. |
| M10 GPS and IST8310 | Neither driver is linked in this binary. | Use the ER8/M10 BENCH image with Configurator for the existing GPS and compass checks. For Mission Planner, use the later [combined bench image](phase_10_m10_mavlink_combined.md). |
| INA219 | The USB bench battery source is the onboard ADS1015. | Use the standalone INA219 probe for module readout. [Prior INA219 bench](phase_10_m10_battery_sense_capture.md#12-valid-ina219-reads-with-near-zero-sense-voltage) |
