# Phase 10 MAVLink ground logger test plan

Branch `optimization/navigation`. Target THEJAS32 RV32IM at 100 MHz. This extends the [no-logs comparison](phase_10_cutdown_no_logs_comparison.md) and follows the [telemetry and scheduler micro-plan](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md).

## Scope

Add an opt-in Python recorder to the existing COM proxy so Configurator and Mission Planner can stay connected. Record the bidirectional MAVLink timeline, including telemetry, GCS commands, acknowledgements, mission messages, and link events. Retain frame bytes and produce a searchable decoded record. Read-only capture starts before arming and runs until the proxy stops. Preserve the existing transport and signing behavior.

The current telemetry covers attitude, position, altitude, power, RC inputs, status, and mission messages. Add an opt-in cutdown firmware profile that disables the SPI3 recorder and its MAVLink downloads and streams sampled IMU inputs and commanded motor outputs. Use standard MAVLink messages and existing driver state. Report the units and actual cadence. Ground capture depends on packet delivery and cannot reconstruct samples during outages.

## Coverage against the SPI3 record

| SPI3 field | MAVLink source to verify |
| --- | --- |
| Onboard time and attitude | `ATTITUDE.time_boot_ms` and roll, pitch, yaw. Measure stream cadence independently of host reception timestamps. |
| Latitude, longitude, and altitude | `GPS_RAW_INT`, `GLOBAL_POSITION_INT`, and `VFR_HUD`. Document altitude datum and how fix or sensor availability is reported. |
| Battery voltage and current | `SYS_STATUS` and `BATTERY_STATUS`. Preserve the protocol's unavailable-value markers. |
| Arming, flight mode, and mission waypoint | `HEARTBEAT`, `CURRENT_MODE` when sent, `MISSION_CURRENT`, and `MISSION_ITEM_REACHED`. Keep commands and acknowledgements on the same timeline. |
| Failsafe phase and validity flags | Verify exact coverage explicitly. A reported failsafe mode and per-message sensor availability only cover part of the SPI3 record's phase and validity data. |

The motor messages should sample the ARIES PWM driver's scheduled pulse widths and enabled state. A logic analyzer or equivalent bench measurement is needed to confirm actual wire pulses. The IMU samples should use defined MAVLink units and existing aligned sensor values. Report available RC fields and their channel count. Keep raw frame bytes even when the selected decoding dialect cannot interpret a frame.

## Test cases

| Case | Arrange | Act | Assert | Flight or bench consequence |
| --- | --- | --- | --- | --- |
| Mixed-protocol capture | Valid v1 and v2 MAVLink frames, MSP traffic, fragmented serial reads, and a v2 frame with signature bytes | Run traffic through proxy receive and send paths | Record each complete MAVLink frame once with original bytes and direction. Maintain MSP forwarding. Keep wire bytes intact and preserve signing behavior. | A Configurator session can coexist with the flight record. |
| Commands and telemetry | Heartbeats, telemetry, mission upload/start, acknowledgement, progress, and status messages | Record traffic and inspect the saved timeline | Decoded message names and fields, source IDs, UTC and monotonic times, and direction correspond to captured traffic. | An operator can correlate inputs and flight activity. |
| Dropout and failed transmission | Simulate a serial disconnect, a truncated frame, a later reconnect, a rejected write, and a received sequence discontinuity | Continue capture and shut down cleanly | Identify link transitions, preserve parser separation across connections, and distinguish transmission attempts from successful writes. Surface sequence discontinuities as evidence of possible gaps. | Reviewers can identify limits of the recording. |
| Recorder overload and shutdown | Simulate a saturated queue or output error and then terminate a healthy session | Keep relaying commands and flush the healthy capture | Report capture failure or dropped input without stalling the proxy, and save buffered records on normal shutdown. | Logging remains separate from control-link availability. |
| Firmware sensor and motor messages | Provide known IMU values, unavailable sensors, and known PWM commands through existing firmware accessors | Encode and decode telemetry from the opt-in profile | Axis order, units, signed bounds, validity handling, per-motor output, timestamp, and disarmed behavior match the data sources. | A captured trace supports interpretation of sensor and actuator activity. |
| Combined firmware build | Build the logger replacement with the same navigation, holds, MSP, and MAVLink setup as the previous A/B build | Audit ELF and compare SRAM and binary sizes | Verify the added message paths, removed SPI3 and onboard download paths, stock SRAM cap, SRAM origin, and zero RVC. Run related telemetry and proxy regressions. | The replacement can be compared directly with both prior images. |
| Physical confirmation | User connects hardware over the existing proxy on the host with propellers removed | Observe normal boot, Configurator, Mission Planner, input changes, disarmed motor output, arm/disarm, and telemetry loss/recovery | Confirm live traces and both clients. Review actual update rates and correlate commanded output with physical bench evidence. | A host simulation alone cannot verify real link capacity or hardware behavior. |

## Baseline and decision scores

The existing COM proxy suite passes **14/14** with `python3 -m unittest src/test/unit/aries_com_proxy_unittest.py -q`. The [existing no-logs image](phase_10_cutdown_no_logs_comparison.md) uses **231,392 B** of linked SRAM and leaves **16,416 B**. The replacement's footprint, scheduling cost, and silicon checks are pending implementation. This design uses the existing serial and PWM paths. It needs no new register maps, pin assignments, or changes to the eight silicon invariants.

| Decision | Score | Rationale |
| --- | --- | --- |
| Observe the proxy serial boundary | 9/10 | One serial owner can capture both directions with MSP and MAVLink clients attached. The record covers traffic observed by this proxy. |
| Reuse standard MAVLink messages | 9/10 | Keeps data interoperable and limits new FC code. Some previous log fields need explicit parity checks. |
| Treat ground capture as continuous in a flight | 3/10 | The host can record link gaps, and samples unavailable over the link cannot be recovered. |
