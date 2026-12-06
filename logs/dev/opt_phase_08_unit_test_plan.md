# Optimization Phase 8 MAVLink test plan

Phase 8 covers MAVLink 2 telemetry, command dispatch and integer mission transfer. The branch's generic MAVLink code and its unit-test fixture provide a baseline for the lean ARIES implementation. UART1 is the proposed telemetry port. The Phase 7 target still assigns UART1 to serial RX, so tests for the final port mapping depend on the selected receiver and telemetry topology. The host script takes a transport endpoint and baud explicitly.

References: [optimization roadmap](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), [hardware gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [ARIES target](../../src/platform/ARIES/target/ARIESV3/target.h), [MAVLink mission protocol](https://mavlink.io/en/services/mission.html), [command protocol](https://mavlink.io/en/services/command.html), [common messages](https://mavlink.io/en/messages/common.html).

## Executable C++ mission tests

The fixture drives the real mission handler with MAVLink C packers and a controlled clock. It inspects addressed replies and the committed parameter group. The save hook counts calls. These tests specify transaction behavior even where the generic baseline currently disagrees.

| Arrange and act | Assert |
| --- | --- |
| Seed a prior mission, then upload five signed-coordinate items. Inspect state before every item. | Each request goes to the owning GCS. The committed mission stays visible until the final item, then all five replace it and exactly one save occurs. |
| Send a valid initial item followed by a checksummed item with latitude one unit beyond +90 degrees. | Return `INVALID_PARAM5_X`; preserve count, coordinates and altitude; never invoke the save hook. |
| Send capacity plus one, then exercise exact capacity in an independent fixture. | Oversize returns `NO_SPACE` without a request or mutation. Exact capacity accepts all items, including both signs of the legal latitude and longitude limits. |
| Send zero-count writes to another system and another component. | No response, save or mutation on this system. |
| Send item 1 before item 0, then duplicate item 0 with altered coordinates. | Re-request the expected sequence each time. Commit only the first valid copy of item 0. |
| Send a competing count from a second component of the same GCS system mid-transfer. | The original system/component pair keeps ownership and completes its own transfer. |
| Start near `UINT32_MAX`, accept the first item, then drop the rest. | No retry before the deadline, five retries for the missing sequence, cancellation at exhaustion, and the prior committed plan intact. These clock values reflect the existing 1,500 ms / five-retry baseline. |

The generic baseline clears the previous mission's count at transfer start, writes accepted items into its live array, rejects future sequence numbers, and lets a rival COUNT claim the active transfer. The new contract tests are expected to expose these differences during TDD. Results await the host run.

## Executable C++ transport, telemetry and command tests

[Telemetry suite](../../src/test/unit/aries_phase8_mavlink_unittest.cc) runs the real `telemetry/mavlink.c` module through its public port and task entry points. The fixture supplies bytes, a clock, sensor data, UART capacity, and mocked flight actions. It decodes every response from emitted bytes and verifies MAVLink 2 framing and source IDs.

| Feature | Executable cases |
| --- | --- |
| Receive and routing | All interior split points of a command frame, invalid CRC, unsupported incompatibility flag, leading noise, flood recovery across scheduler ticks, broadcast routing, and independent target-system and target-component mismatch. |
| Transmit and port lifecycle | UART unable to open, later reopening and draining input, and no lost ACK or partial frame while the TX ring has zero capacity. |
| Heartbeat and scheduled streams | Quadrotor type, armed state, all eight mode codes, overlapping failsafe and mode flags, and disable/reset of an individual message stream without silencing the heartbeat. |
| Battery and attitude | Centivolts to millivolts, signed current field, percent, absent-data sentinels, and signed roll/pitch/yaw in radians. |
| GPS messages | 2D → 3D → loss of fix, signed coordinates and NED velocity, MSL versus relative altitude, course, heading, and millisecond boot timestamp. |
| Commands and GCS discovery | Unsupported command; invalid arm parameters including fractional, NaN and infinity; disarm hook; remote-arm-disabled policy; all six supported mode overrides and ACRO clear; forbidden/missing/fractional modes; RTL eligibility and mocked override; valid and invalid version requests; stream interval enable/disable/reset ACK. |

[Mission suite](../../src/test/unit/telemetry_mavlink_mission_unittest.cc) also covers the opposite sides of latitude and longitude range, NaN and infinities, unsupported frame and command, wrong mission type, home-required relative altitude, zero-count clearing, duplicate downloads, wrong download partner, download-idle expiry at clock wrap, upload cancellation and late data, and `MISSION_CURRENT` cadence plus empty/ready/active/complete states.

## Additional cases for the lean ARIES implementation

| Area | Fixture and edge cases | Assertions |
| --- | --- | --- |
| Receive framing | Fake serial byte source and clock. Feed MAVLink 2 frames split at every position, concatenated frames, idle noise, truncated input followed by a valid frame, wrong CRC and CRC-extra, unsupported incompatibility bits, and sequence wrap. | Dispatch only complete valid messages. Recover for the next valid message after faults. Parsing work per scheduler tick stays bounded under continuous RX. |
| Transmit framing and backpressure | Capture encoded bytes and decode with an independent MAVLink implementation. Fill the TX ring, release it in small chunks, interleave telemetry and ACKs. | Exact source IDs, MAVLink 2 framing and valid checksums, no partial or interleaved frames, bounded task return, and acknowledgement delivery after backpressure releases. |
| HEARTBEAT and MISSION_CURRENT | Mock state transitions from disarmed to armed and back. Supply empty, ready and active mission snapshots and rollover in the fake clock. | Mode, armed status, current sequence, count and state match the snapshot. No duplicate output before the configured interval. |
| SYS_STATUS | Supply unavailable battery voltage/current, empty/full charge and boundary voltage/current. | Wire units and unknown sentinels match the common dialect. Invalid samples cause no wrap or invented percentage. |
| ATTITUDE | Supply zero, positive and negative Euler angles and gyro rates, then non-finite input. | Radians and radians/sec match the known values and chosen invalid-sample behavior. |
| GPS_RAW_INT and GLOBAL_POSITION_INT | Supply no fix, then a fixed position with negative coordinates, signed NED velocity, known MSL and relative altitudes and heading. Age the sample and cross the clock boundary. | Correct scaling, signs and unknown fields. A stale or invalid fix does not advertise fresh data. |
| COMMAND_LONG | Mock arming, mode, RTL and abort hooks. Test valid transitions, each state guard, unknown commands, malformed/NaN/Inf/fractional parameters, wrong target, and repeat confirmation. | Addressed `COMMAND_ACK` with accepted, denied, temporarily rejected or unsupported result as applicable. No side effects for invalid cases. A retry cannot repeat a one-shot action. Positive command tests use mocked hooks; mode and abort IDs need the implementation contract. |
| Mission input and persistence | Extend the existing fixture with empty replacement, exact capacity per build, latitude and longitude one unit outside both limits, altitude conversion overflow, non-finite floats, home-required relative altitude, unsupported command and mission type, wrong-peer items and wrong mission type during transfer. | Specific error ACKs and no partial publication or extra save. Successful zero-count replacement clears exactly once. Failed transfer or persistence failure leaves old committed content intact. |
| Mission download | Mock empty, five-item and full storage. Request a duplicate, wrong sequence and wrong peer. Omit final ACK and advance clock. | Correct ordering, current/auto-continue metadata and units, repeated request handled without corrupting cursor or state, bounded expiry, and a subsequent download succeeds. |
| ARIES integration | Mock UART RX/TX, time and build profile. Verify ownership against UART0 MSP and existing RC configuration. Feed traffic bursts while scheduler work is pending. | No cross-port bytes or competing claims. The selected profile retains required telemetry and mission functions. Firmware ELF should meet SRAM, opcode and no-double-helper requirements at implementation verification. |

## Host-side pymavlink test

[Script source](../../scripts/phase8_mavlink_test.py). Install `pymavlink` and `pyserial` on the host. Example commands from the repository root:

```sh
python scripts/phase8_mavlink_test.py COM9 --baud 57600
python scripts/phase8_mavlink_test.py COM9 --baud 57600 --mission-write --capacity 5
python scripts/phase8_mavlink_test.py udpin:127.0.0.1:14550 --command-validation
```

Use the actual target endpoint and its configured mission capacity. Mission writes expect a disarmed, disposable bench or SITL target with an empty mission and attempt to clear the fixture on exit. Command validation sends invalid arm and mode requests, so run it with motor power isolated or with SITL. The wire suite covers telemetry presence and field sanity, unknown commands, wrong-target routing, corrupt CRC and recovery, mission download, five-waypoint and exact-capacity round trips, oversize, invalid coordinates/altitude/frame, dropped items, retries, cancellation, and out-of-order/duplicate items. Check the exit code for failures. The C++ fixture is responsible for deterministic clock, mocked flight command, and prior-state assertions that require firmware-side visibility.

Host C++ commands

```sh
make -C src/test -k test_aries_phase8_mavlink_unittest test_telemetry_mavlink_mission_unittest
```

Both host C++ test binaries compiled and linked. Test execution is left to the host. The `pymavlink` script adds both signed coordinate overflows, non-finite altitude, unsupported mission commands, repeated downloads, and per-case rejected arm/mode inputs. The optional `--gcs-discovery` checks the MAVLink 2 and integer mission capability bits. Hardware acceptance still requires the Phase 8 GCS display and five-waypoint verification on the selected telemetry link.


## Expectations that need an implementation decision

- Bind the abort case to the selected command ID and define the ACK for already-idle, accepted, and denied aborts. Unit tests should drive a mocked executor and prove that duplicate confirmations cannot run the action twice.
- Exercise remote-arm-enabled separately with a mock that records attempted arming and can deny it for every guard. The current host fixture covers the repository's disabled-by-default policy.
- Bind persistence-failure injection to a result-bearing save interface. The generic fixture's save hook returns no status, so it can assert call count and commit timing only.
- Run exact byte-budget and UART-ownership checks for each actual ARIES build variant once the lean module and receiver wiring are selected. Scheduler and UART fixtures should cover burst traffic, both zero and insufficient free TX space, priorities under a pending ACK, timed retry after TX releases, and sustained starvation of a low-priority message.
- Expand telemetry sensor fault cases for the final policy, including numeric saturation, unknown fields, GNSS freshness, loss/reacquisition, heading wrap, and age arithmetic at rollover. Verify round-trip waypoint altitude quantization and all supported frame and command mappings selected for the lean build.
