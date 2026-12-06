# Phase 8 USB MAVLink bench fix plan

The approved [bench regression suite](../../src/test/unit/aries_phase8_bench_unittest.py) covers firmware profile selection, heartbeat discovery, protocol diagnosis, and WebSocket behavior. This guide is for the implementation and verification agents. It addresses the temporary USB bench route while the airborne telemetry assignment remains pending. [Phase 8 staging notes](opt_phase_08_mavlink_and_mission_staging.md) · [Hardware gap register](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)

## Evidence and scope

At 12:41:44.663, COM9 returned a valid MSP API version reply. During the three later MAVLink attempts the WebSocket opened, carried five GCS heartbeats each time, and closed normally after roughly five seconds. Sequence 2 in the outgoing MAVLink heartbeat placed byte `0x02` on the MSP/CLI stream. The observed `02 03` reply matches the CLI start/end bytes, and the board continued emitting `[HBHEX]` with advancing uptime. COM9 was serving the MSP/CLI bench profile in this capture. The exact flashed binary is unidentified. The capture also cannot establish whether the staged MAVLink image initializes correctly, since it contains no traffic from that image. [Capture handshake](../../tempfiles/phase8.log#L253) · [First script attempt](../../tempfiles/phase8.log#L10745) · [CLI entry](../../src/main/msp/msp_serial.c#L652)

A separate source defect is visible in the preprocessor. The `MAVLINK_ONLY` branch undefines `MSP_UART`, then a later unconditional USB-UART block defines it again. This creates an inconsistent target configuration. The profile still disables `USE_MSP` and excludes the MSP sources, so the macro alone does not explain the captured MSP replies. [Target macros](../../src/platform/ARIES/target/ARIESV3/target.h#L289) · [Source selection](../../src/platform/ARIES/target/ARIESV3/target.mk#L139)

## Firmware profile and artifact

1. Put the `MSP_UART` assignment under the profile that owns it in `target.h`. Keep physical UART0 enabled in all profiles. For the temporary `MAVLINK_ONLY` image, require telemetry enabled by default, the MAVLink provider on UART0, and `BAUD_115200`. The final macro set must omit `MSP_UART`, `USE_MSP`, and `USE_CLI`. Confirm that both `BENCH` and `LEAN_MSP` retain MSP on UART0 and that the no-flag build still selects `BENCH`. [Profile definitions](../../src/platform/ARIES/mk/ARIES.mk#L59) · [Target configuration](../../src/platform/ARIES/target/ARIESV3/target.h#L279)
2. Verify the effective provider using the real parameter-group reset and boot ordering. Test a clean configuration and a retained configuration from the MSP bench build. Check the loaded `FEATURE_TELEMETRY` bit, selected provider, UART ownership, and baud before the first telemetry task. If a retained configuration leaves the temporary image silent, reproduce that case and confine any correction to the temporary bench profile. Preserve unrelated parameter groups. [Provider reset and lookup](../../src/main/telemetry/telemetry.c#L91) · [Boot configuration load](../../src/main/fc/init.c#L409) · [Telemetry startup](../../src/main/fc/init.c#L1038)
3. Build from a clean profile-specific state with `ARIES_FLIGHT_MODE=MAVLINK_ONLY ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0`. Run the ELF and build audits. Verify SRAM entry `0x00202000`, the 247,808-byte bootloader-safe ceiling, zero RVC and hardware M-extension opcodes, and no double-float helpers. Check effective build definitions and linked MAVLink code, as well as the absence of linked MSP/CLI handlers. Stage the exact audited binary under the existing `betaflight_ARIESV3_mavlink_only_uart0_temp.bin` name and record its SHA-256, exact size, build flags, and paired ELF. This allows the host run to identify the artifact independently of its filename. [Build verifier](../../src/test/unit/aries/build_verify.sh)
4. Keep Phase 8 capability verification separate from transport bring-up. Inspect the exact image for GNSS and mission features before promising GPS frames or mission transfers. Compare that build's mission capacity against the script's fixture. Maintain a transport success result when a feature is intentionally absent, and record the corresponding Phase 8 acceptance item as pending. Verify full telemetry and five-waypoint transfer on a build that includes those capabilities. [Phase 8 exit criteria](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)

## Client diagnostics for the implementation agent

Keep the existing startup deadline and WebSocket binary transport. Classify the bytes already received from the selected transport while waiting for an autopilot heartbeat. Use bounded buffers and retain only the state needed to recognize split frames. Preserve raw bytes for logs and feed them unchanged to pymavlink.

| Observation at deadline | Required diagnostic and behavior |
| --- | --- |
| No inbound transport bytes | Report that zero bytes arrived while waiting for the heartbeat. |
| `[HBHEX]` and optional `02 03` markers | Report diagnostic traffic from a live board and suggest checking the profile. These bytes alone provide no validated MSP frame. |
| Complete MSP reply with a valid checksum | Report that the endpoint emitted MSP while waiting for MAVLink, even when the MSP packet spans reads. Validate framing and integrity before claiming MSP. A checksum mismatch remains unclassified traffic. |
| Valid MAVLink heartbeat from another system or component | Report the observed and expected IDs. Give GCS heartbeats separate treatment from eligible autopilot heartbeats. |
| MAVLink 1 heartbeat from the expected autopilot | Preserve the existing explicit version error. |
| Valid matching MAVLink 2 heartbeat before the deadline | Select its source and continue even if other bytes were observed earlier. Keep that source for the session. |
| HTTP upgrade error, WebSocket close, or non-binary WebSocket message | Retain the distinct transport error. Keep RX/TX byte totals and close-state logging for failure and success. |

Use the existing test fixtures to preserve split and coalesced WebSocket handling. Any added MSP recognition must be passive. The MAVLink script should not send CLI commands or try to switch the board's protocol. [Client](../../scripts/phase8_mavlink_test.py) · [Approved tests](../../src/test/unit/aries_phase8_bench_unittest.py)

## Verification and handoff

1. Run `python3 -m unittest src.test.unit.aries_phase8_bench_unittest -v`. Expect all 18 approved cases to pass. Run the existing Phase 8 MAVLink and mission C++ suites and compare build results across the three profiles.
2. On the host, record the flashed artifact's hash, start the proxy on the verified COM port at `115200`, and run the script against `ws://127.0.0.1:5761`. First capture a decoded autopilot heartbeat, including its protocol version and system/component IDs. Save both logs from the same run. Complete the advertised telemetry and mission checks on the corresponding test build.
3. If the verified image still gives a timeout, classify the new capture before changing firmware again. A valid MSP response points back to the actual booted image or the proxy's serial target. A silent link after a successful WebSocket connection calls for checking the UART0 provider and telemetry startup. A received MAVLink frame with an ineligible heartbeat points to client discovery or source filtering.
4. Treat the Build Key and RTC rejections observed in the MSP session as separate follow-ups. They do not explain why the MAVLink-only test failed to find a heartbeat. Preserve the normal MSP handshake under the MSP profiles.
