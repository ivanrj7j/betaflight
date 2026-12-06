# Phase 9 MAVLink bench fix guide

The Phase 9 capture establishes a heartbeat timeout and a misleading host diagnostic. COM9 returned the CLI delimiters `02 03` during each attempt, which points to an MSP/CLI profile on the wire. The exact booted image is unresolved. The staged Phase 8 and Phase 9 MAVLink-only binaries differ only in the `POSITION` task period, from 10 ms to 20 ms. Their MAVLink code is identical and both paired ELFs omit the MSP parser and CLI entry. Use the existing artifacts for the host retest. [Phase 9 capture analysis](opt_phase_09_nav_estimator_holds_and_failsafe.md#7-phase-9-host-bench-capture) · [Working Phase 8.1 heartbeat](../../tempfiles/phase8.1.log#L2211)

## Fix the confirmed client diagnostic

1. In `Suite._scan_unparsed_bytes()`, track the observed CLI delimiter sequence `02 03` separately from the `[HBHEX` and `[T2FRZ` text markers. Use the existing bounded tail so markers still match across reads. Inspect only the bytes the harness receives and preserve the raw RX log. [Current marker scan](../../scripts/phase8_mavlink_test.py#L184)
2. In `Suite._timeout_message()`, report the observed evidence. For the Phase 9 capture, use wording such as `Timed out waiting for HEARTBEAT. Received CLI delimiters 02 03. Check the firmware profile.` Reserve `[HBHEX]` and `[T2FRZ]` for their corresponding text markers. Keep the existing checksum check for a valid MSP reply. Preserve the distinct silent-link and wrong-autopilot diagnostics. An eligible MAVLink 2 heartbeat still selects the target immediately, including after CLI bytes were seen. [Timeout and heartbeat selection](../../scripts/phase8_mavlink_test.py#L239) · [Existing startup cases](../../src/test/unit/aries_phase8_bench_unittest.py#L110)
3. On the host, run the focused regression first, then the full bench suite. The focused test covers both a single `02 03` chunk and two separate reads. It must report `CLI` and `02 03` while leaving the target unset. Use the existing cases to verify true probe text, valid MSP and bad MSP checksum handling, heartbeat source selection, and WebSocket behavior. [Phase 9 regression](../../src/test/unit/aries_phase8_bench_unittest.py#L140)

```powershell
python -m unittest src.test.unit.aries_phase8_bench_unittest.StartupTest.test_heartbeat_timeout_with_only_phase9_cli_markers_names_the_observed_bytes -v
python -m unittest src.test.unit.aries_phase8_bench_unittest -v
```

## Verify and boot the Phase 9 image on the host

Both artifacts use the temporary UART0 USB route at 115200 baud. Verify the file on the flashing host and retain the exact flasher command and completion output. Record the flash verification or readback result if the host tool exposes one. A checksum of the selected local file identifies the flasher input. The ROM boot banner identifies the boot process. Use the wire traffic after boot to identify the live protocol. [Project flashing procedure](../../Flash_GUIDE.md) · [Temporary UART0 target configuration](../../src/platform/ARIES/target/ARIESV3/target.h#L301)

| Artifact | Bytes | SHA-256 |
| --- | ---: | --- |
| [Phase 9 UART0 MAVLink-only](../../tempfiles/phase_9/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) | 104,004 | `28e506732adf31099b8ad251ac51b8838350aa83536fbc45e760bbf60faa6940` |
| [Phase 8 UART0 MAVLink-only baseline](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) | 104,004 | `39e8a97cbc53c9c48f88699af0131e90a735a43edf12abb99ec80dc67541ed3f` |

1. Close the proxy and Configurator before flashing. From the host checkout, check the Phase 9 file with PowerShell. Use that exact file with the existing VEGA flashing procedure. Record the boot mode and keep the serial capture from startup. [Host flashing procedure](../../Flash_GUIDE.md#step-2-flash-the-firmware-using-the-vega-sdk-tool)

   ```powershell
   Get-FileHash -Algorithm SHA256 .\tempfiles\phase_9\betaflight_ARIESV3_mavlink_only_uart0_temp.bin
   ```

2. After the flasher releases COM9, run the proxy and the harness in separate host terminals. Save the matching proxy and `pymavlink_logs/` files. Look for `[TARGET] MAVLink heartbeat from 1:1` followed by command acknowledgements. `--transport-only` skips mission transfer. The harness still checks GPS and mission telemetry, which the temporary image omits. Use the heartbeat and command results for the transport verdict. [Harness check order](../../scripts/phase8_mavlink_test.py#L635) · [Production image capabilities](opt_phase_09_nav_estimator_holds_and_failsafe.md#L6)

   ```powershell
   python scripts/com_proxy.py COM9
   python scripts/phase8_mavlink_test.py ws://127.0.0.1:5761 --transport-only
   ```

3. If Phase 9 still fails, run the same procedure with the Phase 8 baseline. Keep the host, COM port, baud, proxy, and boot method consistent. Use the result to choose the next check.

| Result | Next check |
| --- | --- |
| Phase 9 reports the `1:1` MAVLink 2 heartbeat and command acknowledgements | Record the restored Phase 9 transport. Complete GPS telemetry and five-waypoint upload and readback separately with the mission-enabled image. |
| Phase 9 returns `02 03` or a valid MSP reply | Verify file selection, flash completion, boot mode, and the COM port. An independent checksum-valid MSP API reply confirms the live protocol. Record the running build identifier if Configurator can read it. |
| Phase 8 passes and Phase 9 stays silent after verified flashing | Repeat once in the same boot and configuration conditions. If reproducible, trace Phase 9 startup to the first telemetry task. Check effective `FEATURE_TELEMETRY`, UART0 provider ownership and baud, and the retained `.noinit` path before proposing a firmware change. |
| Both images fail | Check the shared flash, boot, COM9, and proxy path. For a direct comparison, stop the proxy and use `COM9` as the harness endpoint at `--baud 115200`. |
| The proxy sees valid MAVLink but the harness rejects discovery | Compare protocol version, source system and component IDs, and the autopilot heartbeat type against the harness selection rules. |

[Phase 8 retained-config recovery](../../src/main/config/config.c#L218) · [Telemetry provider reset](../../src/main/telemetry/telemetry.c#L91) · [Phase 8 exit criteria](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#L76)

## Handoff criteria

The client patch is ready when the focused regression and existing bench suite pass on the host. The transport retest is complete when the recorded flasher input matches the Phase 9 artifact and the same run shows a MAVLink 2 heartbeat and command acknowledgement. If a verified-image retest exposes a target startup fault, use that capture to specify its own regression before changing firmware. [TDD workflow](../../DEVELOPMENT_GUIDE.md) · [Hardware debug protocol](../../.agents/skills/hardware-debug/SKILL.md)

The Phase 9.1 capture met the wire criteria in all three sessions. It establishes live MAVLink transport, with the flashed artifact hash and mission-enabled checks still pending. [Phase 9.1 retest result](opt_phase_09_nav_estimator_holds_and_failsafe.md#phase-91-retest-result)
