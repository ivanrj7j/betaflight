# Phase 10 MAVLink ground logger

## 1. Traceability

Branch `optimization/navigation`, base commit `8a803ee83`, target ARIESV3 THEJAS32 RV32IM at 100 MHz. [Approved test plan](phase_10_mavlink_ground_logger_test_plan.md) · [Telemetry micro-plan](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md) · [Prior A/B comparison](phase_10_cutdown_no_logs_comparison.md)

## 2. Start a ground recording

On the computer that owns the serial port, run from the checkout:

```sh
python -m pip install pyserial pymavlink
python scripts/com_proxy.py COM9 --mavlink-port 5762 --mavlink-log --quiet-hex
```

Replace `COM9` with the connected port. Connect Betaflight Configurator in Manual mode to `ws://127.0.0.1:5761` (web) or `tcp://127.0.0.1:5761` (desktop). Connect Mission Planner by TCP to `127.0.0.1:5762`. The proxy prints the exact journal path when it starts. Stop the proxy with Ctrl+C to finish and flush the journal. For a formatted view, run `python -m json.tool --json-lines PATH_TO_MAVLINK_FLIGHT.jsonl`.

Each JSON Lines record contains UTC and monotonic host timestamps. MAVLink rows include direction, system and component IDs, sequence, message name and decoded fields when available, and the original frame in `raw_hex`. RX is telemetry the ground station received. TX represents bytes accepted by the host serial driver, with MAVLink acknowledgements recorded separately. Signature bytes are retained as received. An observed signature flag provides no authentication verdict. Link changes, failed writes, capture overflow, incomplete frames, decode errors, and RX sequence discontinuities are visible. Sequence discontinuities indicate possible gaps and can also result from sender restart or link routing.

The journal captures the available MAVLink stream, including attitude, GPS, altitude, battery, the first eight RC channels, arm and mode, MAVLink operator commands and acknowledgements, mission progress, and the additional sensor and actuator messages below. The proxy must be running for the duration of the flight. Packets lost before reaching the host are unrecoverable. The firmware records neither local logs nor data during outages for later retransmission. Host-only competition acceptance remains unconfirmed.

## 3. Test rationale

- Mixed v1 and signed v2 wire fixtures exercise independent RX/TX parsing with MSP bytes interleaved. Captured bytes, message identity, direction, and decoded mission fields agree with the input. The existing proxy cases verify protocol routing and separate clients.
- Deliberately corrupted and unknown messages test retention of wire evidence and continued decode. Reconnect tests verify that a partial packet cannot become part of the next connection. Unavailable/failed serial writes appear as events. Sequence gaps are attached to the next decoded RX packet from that source.
- A deliberately full queue and an output error test failure reporting and drain on normal shutdown. An existing journal in the same directory is protected by exclusive creation.
- The firmware telemetry fixture assigns distinct sensor values and output commands to catch axis, unit, and channel swaps. It checks IMU availability flags, omitted IMU data with both sensors absent, the FC timestamp, PWM values, and the numeric failsafe phase. The production PWM driver fixture checks clamping, rounding, unavailable slots, and disabled outputs after shutdown.

## 4. Implementation rationale

The proxy uses the same mixed MSP/MAVLink framing logic for forwarding and recording with independent parser state. A bounded queue moves decoding and disk I/O onto a worker. `pymavlink` provides message decoding for the observer. The recorder has no serial write path, and the proxy forwards the original bytes through the established connection. A recognized frame with a checksum error or an unrecognized frame retains its wire bytes for review.

`ARIES_MAVLINK_GROUND_LOG=1` requires `ARIES_CUTDOWN=1`. It omits the SPI3 flight recorder and MAVLink log download service, and adds three messages at a nominal 10 Hz each through the existing telemetry scheduler. `HIGHRES_IMU` carries aligned accelerometer values in m/s² and gyro values in rad/s with field-validity bits. `SERVO_OUTPUT_RAW` carries the ARIES driver's motor commands in microseconds and reports 0 for an output the driver has disabled. It reports the driver command at sample time, so it can show idle pulses while disarmed. It cannot measure actual pin pulses or motor speed. `NAMED_VALUE_INT` with name `failsafe` carries the [firmware failsafe phase enum](../../src/main/flight/failsafe.h#L53). Existing attitude, position, and mission messages remain at their own rates. Backpressure and ground-station stream requests can affect the observed cadence.

The maximum size contribution of the three v2 messages at their default rates is about 1.54 kB/s before signing overhead or RF retransmission, computed from maximum payload sizes and 12 bytes of v2 framing per message. This is a wire budget, with actual UART and radio cadence pending. The VEGA SDK UART and STM32 and ESP32 PWM references were checked against ARIES. The profile reads already scheduled output state and uses the existing TX path. It requires no new register access, pin assignment, or motor timing change.

## 5. Expected and measured output

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 \
  ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_DEV_LOGGING=0 ARIES_NAV=1 \
  ARIES_PROBE_DEBUG=0 ARIES_CUTDOWN=1 ARIES_MAVLINK_GROUND_LOG=1 -j5
```

| Build | BIN bytes | Linked SRAM placement | Headroom |
| --- | ---: | ---: | ---: |
| Logging to onboard SPI3 | 206,832 | 246,656 | 1,152 |
| All flight logging off | 194,828 | 231,392 | 16,416 |
| MAVLink ground logging profile | **195,752** | **232,320** | **15,488** |

The ground profile saves **11,080 B** in the BIN and **14,336 B** of placed SRAM against the SPI3 build. Its telemetry adds **924 B** to the BIN and **928 B** of placed SRAM relative to the no-logs binary. Link placement accounts for six bytes of alignment beyond the section sum. Symbol inspection found the IMU, motor, and failsafe senders, with the SPI3 flight logger and MAVLink download code absent. [BIN](../../tempfiles/phase_10/cutdown_mavlink_logger.bin) · [ELF](../../tempfiles/phase_10/cutdown_mavlink_logger.elf) · [Map](../../tempfiles/phase_10/cutdown_mavlink_logger.map)

| Verification command | Result |
| --- | --- |
| `python -m unittest src/test/unit/aries_mavlink_ground_logger_unittest.py src/test/unit/aries_com_proxy_unittest.py -q` | 20 passes with pymavlink 2.4.50, including six recorder cases |
| `make -C src/test test_aries_mavlink_ground_log_unittest test_aries_batch4_pwm_contract_unittest test_aries_dual_usb_mavlink_unittest` | 44 passing test executions across three suites, including shared command regressions and three new FW cases |
| `./src/test/unit/aries/build_verify.sh tempfiles/phase_10/cutdown_mavlink_logger.elf` | 10/10 passes |
| `ARIES_EXPECT_M10_MAG=1 python src/test/unit/aries_elf_invariants_unittest.py -v` | 12/12 passes |

A localhost integration run connected two TCP clients through the CLI proxy to a simulated serial port. MSP traffic reached the Configurator socket, MAVLink traffic reached the Mission Planner socket, and mission TX and RX each appeared once in the journal. Ctrl+C produced a closing record. [Verification output](phase_10_mavlink_ground_logger.log)

## 6. Silicon audit and physical verification

| Audit | Result |
| --- | --- |
| Branch | `optimization/navigation` |
| ELF | 318,956 B, valid RISC-V ELF32 |
| Footprint | SRAM placement 232,320 B under the stock 247,808 B limit |
| Entry | `0x00202000` |
| Opcode scan | Zero RVC, M-extension, or hardware FPU instructions |
| Precision helpers | Zero double-precision float helpers |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter groups | 1,232 B registry and 8 KiB retained configuration area |
| Stack and memory ceiling | 8 KiB stack, `_end=0x0023AB80` |
| Binary parity | Staged BIN matches the ELF load bytes |

Physical verification pending. With the bench setup powered and propellers removed, observe the usual LED heartbeat and normal Configurator/MSP and Mission Planner heartbeats. The bench profile has the thin probe off. Check live journal entries for `HIGHRES_IMU`, `SERVO_OUTPUT_RAW`, and `NAMED_VALUE_INT` with the `failsafe` name. Review the response to sensor motion, RC changes, arm/disarm, and a serial link interruption. Measure actual message cadence with both clients connected before relying on it for a flight.

## 7. Retrospective and decision scores

| Decision | Score | Rationale |
| --- | --- | --- |
| Capture at the proxy serial boundary | 9/10 | Preserves both clients and records ground commands and telemetry in one timeline. Completeness depends on using that ground path. |
| Use a bounded writer and explicit error records | 9/10 | Disk latency is separated from forwarding and recorder gaps are visible. Hard process or power loss can truncate the final record. |
| Add three telemetry messages through the existing scheduler | 9/10 | Extends coverage over the SPI3 record with a measured 928 B SRAM increment. Actual cadence and RF capacity require measurement. |
| Ground-only replacement for autonomous field use | 5/10 | Recovers 14,336 B SRAM and is straightforward to inspect. It lacks autonomous persistence on a lost link. |

## 8. COM9 host capture and TCP listener

The [21 December COM9 capture](../../tempfiles/com9_20261221_194906_proxy.log#L1-L5) opened COM9 at 115200 and announced the Configurator listener on port 5761. The Mission Planner TCP listener and MAVLink journal startup lines were absent. This matches the older standalone proxy defaults. The capture alone cannot identify the exact file path that Windows ran.

An offline decode of the hex dump recovered 154 valid FC heartbeats. After Configurator disconnected, the second client connected over WebSocket and exchanged MAVLink traffic on COM9. The FC returned its version and all three requested startup parameters. This verifies bidirectional serial exchange in that session. Mission Planner TCP on port 5762 and a ground journal require a fresh Windows capture with both features enabled. [WebSocket connection](../../tempfiles/com9_20261221_194906_proxy.log#L2189) · [Version and parameter exchange](../../tempfiles/com9_20261221_194906_proxy.log#L2345)

The standalone proxy under `tempfiles/` now matches the [bundled proxy](../../tempfiles/mavlink_logger/com_proxy.py). Both default to a Mission Planner TCP listener on 5762, Configurator on 5761, and an enabled journal. Use the startup lines for the TCP listener and journal as the first check. **10/10 for verifying listener startup first.** It explains the unavailable endpoint directly and avoids attributing the host configuration to a serial or firmware fault.

The later [20:18 proxy capture](../../tempfiles/com9_proxy.log#L1-L7) confirms COM9 at 115200, Configurator on 5761, and the Mission Planner TCP listener on 5762. The [20:19 attempt](../../tempfiles/com9_proxy.log#L2743) arrived as WebSocket on the Configurator listener. The [matching journal](../../tempfiles/mavlink_flight.jsonl) contains 147 received heartbeats and zero client MAVLink frames sent to the board. The Windows test still needs a Mission Planner connection using **TCP** on 5762. The distributed proxies save `HHMMSS_com9_proxy.log` and `HHMMSS_mavlink_flight.jsonl` together in `proxy_logs/com9_YYYYMMDD_HHMMSS/`.

## 9. December 21 20:30 concurrent connection and state capture

The [proxy log](../../tempfiles/203035_com9_proxy.log) and [MAVLink journal](../../tempfiles/203035_mavlink_flight.jsonl) cover about 41 seconds on COM9. Mission Planner 1.3.83 joined over TCP at 20:30:43.801 and received the autopilot version and all three advertised parameters. Configurator used its WebSocket from 20:30:57.835 through 20:31:06.904, while Mission Planner stayed connected until 20:31:10.735. The session ended with Ctrl+C at 20:31:16.367. This confirms concurrent client operation on the physical bench and bidirectional journal capture.

All 80 FC heartbeats report disarmed Acro standby. All 396 motor reports show four 1,000 µs PWM commands, and all 396 failsafe phase reports read 0 (idle). Forty mission reports show zero waypoints and no active mission. Configurator sent the MSP arming inhibit at 20:30:58.758 and released it at 20:31:06.475. The FC reported `NOGYRO RXLOSS MSP` and then `NOGYRO RXLOSS`. The captured MSP status sensor masks were zero. No raw IMU or GPS telemetry was recorded, battery values indicated unavailable, and the reported attitude and altitude stayed at zero. Those reported zeroes cannot establish physical position or motion. No sampled arming, mode change, motor-output change, or mission execution occurred.

**10/10 for confirming concurrent communication and journal startup.** TCP MAVLink requests and replies continued while Configurator was connected. The capture establishes reported bench state. A sensor-equipped flight trace remains pending.

## 10. December 21 20:36 waypoint upload diagnosis

The [MAVLink journal](../../tempfiles/203642_mavlink_flight.jsonl), [Mission Planner tlog](../../tempfiles/2026-12-21%2020-36-46.tlog), and [proxy log with pasted errors](../../tempfiles/203642_com9_proxy.log#L7675) agree on the failure sequence. All three uploads advertised two mission items, and all 147 vehicle mission status messages reported zero stored items.

| Local time | Result |
| --- | --- |
| 20:37:22 and 20:37:42 | Mission Planner sent item 0 in `MAV_FRAME_GLOBAL_RELATIVE_ALT`. The flight controller immediately returned `MAV_MISSION_INVALID`. This altitude frame requires its GPS home state, and the capture shows no GPS or home telemetry. [Relative altitude check](../../src/main/telemetry/mavlink_mission.c#L231) |
| 20:37:59 | The vehicle returned a mission count of zero to the read-back. The accepted ACK at this point came from the GCS to close the download. |
| 20:38:18 | Item 0 in `MAV_FRAME_GLOBAL` passed firmware validation and entered the staging buffer. The FC requested item 1 with `MISSION_REQUEST_INT`. The Mission Planner tlog shows that packet arrived. |
| 20:38:18 through 20:38:32 | Mission Planner sent item 0 eleven times in total and sent no item 1. The FC kept requesting the expected sequence and ended the incomplete upload with `MAV_MISSION_OPERATION_CANCELLED`. [Duplicate and advance handling](../../src/main/telemetry/mavlink_mission.c#L552) |

The published Mission Planner 1.3.83 integer upload routine advances on the legacy `MISSION_REQUEST` and ignores the integer request received in this capture. The upstream development source accepts both. A replacement GCS build still needs an on-bench retry with absolute-altitude waypoints and verified read-back. **10/10 for cross-checking both journals and the tagged GCS source.** This distinguishes the altitude rejection from the GCS sequence-handling timeout. [Mission Planner 1.3.83 source](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs#L4220) · [Upstream request handling](https://github.com/ArduPilot/MissionPlanner/blob/master/ExtLibs/ArduPilot/Mavlink/MAVLinkInterface.cs#L4261)

The [official Mission Planner beta](https://github.com/ArduPilot/MissionPlanner/releases/tag/betarelease) lists the upload fix in [PR #3869](https://github.com/ArduPilot/MissionPlanner/pull/3869). This is the preferred way to preserve the existing firmware and standard mission upload. Mission Planner 1.3.83 also exposes Fast Write with [Ctrl+Shift+F in PLAN](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/GCSViews/FlightPlanner.cs#L394). That path [inserts planned Home as mission item 0](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/GCSViews/FlightPlanner.cs#L6094) and sends short mission lists without waiting for each intermediate request. The ARIES build stores that item as a waypoint and has six slots total. Verify Fast Write by downloading the stored items. A firmware fallback to legacy `MISSION_REQUEST` could be evaluated if that client version is mandatory. Preserve the normal `MISSION_REQUEST_INT` path and GPS-home validation. The beta remains untested on the bench. [Verified Fast Write result](#12-december-21-2054-absolute-fast-write-and-read-back)

## 11. December 21 20:49 Fast Write rejection

The [proxy capture](../../tempfiles/204909_com9_proxy.log) and [journal](../../tempfiles/204909_mavlink_flight.jsonl#L484) cover four Fast Write attempts. Each sent three items (home and two waypoints), all with frame 3 (`MAV_FRAME_GLOBAL_RELATIVE_ALT`). The FC rejected each transaction with `MISSION_ACK.type=5` after item 0. The capture contained no GPS or home telemetry. Fast Write itself sent a GCS-to-FC `MISSION_ACK` with type 0. The vehicle's only accepted ACK followed a separate `MISSION_COUNT=0` clear request. All three read-backs returned zero items.

Fast Write takes the altitude frame from Mission Planner's global PLAN altitude selector for the home item and waypoint commands. [Selector binding](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/GCSViews/FlightPlanner.cs#L2134-L2144) · [Frame selection and final GCS ACK](https://github.com/ArduPilot/MissionPlanner/blob/MissionPlanner1.3.83/GCSViews/FlightPlanner.cs#L6174-L6239)

**10/10 for checking ACK direction and stored count.** A successful physical retry with the props off needs frame 0 on each outgoing item, an accepted ACK from FC system/component `1:1`, and a read-back with the expected nonzero count. Fast Write's UI completion alone is insufficient.

## 12. December 21 20:54 Absolute Fast Write and read-back

The [proxy capture](../../tempfiles/205432_com9_proxy.log) and [journal](../../tempfiles/205432_mavlink_flight.jsonl) verify two uploads from Mission Planner 1.3.83 over TCP. Every transmitted item uses frame 0 (`MAV_FRAME_GLOBAL`), and the FC returns frame 5 (`MAV_FRAME_GLOBAL_INT`), the equivalent absolute-altitude frame. System/component `1:1` sent `MISSION_ACK.type=0` after the last item in each upload. Matching each item by its sequence number shows identical coordinates, altitude, command, and parameters on both read-backs.

| Accepted at local time | Stored items | Read-back |
| --- | ---: | --- |
| 20:54:47.005 | 3 | Home plus two waypoints. [ACK](../../tempfiles/205432_mavlink_flight.jsonl#L541) · [Read-back count](../../tempfiles/205432_mavlink_flight.jsonl#L694) |
| 20:55:44.146 | 5 | Home plus four waypoints. [ACK](../../tempfiles/205432_mavlink_flight.jsonl#L2501) · [Read-back count](../../tempfiles/205432_mavlink_flight.jsonl#L2923) |

**10/10 for a verified mission round trip on the bench.** The heartbeats stayed disarmed and the mission executor remained inactive. Flight execution and retention through a reboot were outside this capture. Five stored items leaves one of the six mission slots available.
