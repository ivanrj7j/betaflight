# Optimization Phase 7 Configurator save investigation

## Capture and timeline

The COM9 proxy captured Configurator 2027.6.0 (`58432d3`) over Manual WebSocket and firmware reporting API 1.49.0, built December 6 at 11:21:12. The capture includes a user reset before the session. The flight controller stayed responsive after the failed saves and the WebSocket closed normally at 11:30:25. [Phase 7 capture](../../tempfiles/phase7.log#L51134)

| Time | Wire evidence |
| --- | --- |
| 11:25:17.290–17.318 | `MSP2_GET_TEXT (0x3006)` type 1 succeeds with payload `01 00`, meaning an empty pilot name. The earlier negative text reply is for type 5, Build Key. [Capture](../../tempfiles/phase7.log#L302) |
| 11:25:23.353–23.474 | The Configurator sends an immediate CLI lookup for `esc_sensor_uart`. Firmware returns `INVALID NAME`. An I2C2 error also appears during this part of the run and remains at one. Neither event is a reply to a save request. [Capture](../../tempfiles/phase7.log#L1186) |
| 11:25:52.123–54.147 | First save attempt. Three identical `MSP_SET_FEATURE_CONFIG (37)` requests with mask bytes `08 00 40 10`. The proxy receives all three checksum-valid ACKs, each within 22–24 ms. [Request and first ACK](../../tempfiles/phase7.log#L5430) |
| 11:26:02.442–04.710 | Second attempt. Three more command 37 requests and three checksum-valid ACKs within 167–267 ms. [Capture](../../tempfiles/phase7.log#L6806) |
| 11:26:09.779–11.975 | Third attempt. Three more command 37 requests and three checksum-valid ACKs within 162–192 ms. [Capture](../../tempfiles/phase7.log#L7932) |
| 11:25:55, 11:26:05, 11:26:12 | Configurator reports three save failures. The capture contains no outgoing `MSP2_SET_TEXT (0x3007)` or `MSP_EEPROM_WRITE (250)`. [Configurator log](../../tempfiles/phase7.log#L51167) |

## Confirmed mechanism and open question

**Save stopped at the feature-configuration exchange.** The host proxy saw all nine valid command 37 replies, each `24 4D 3E 00 25 25`. The retries continued at roughly one-second intervals and the client never advanced to the name or EEPROM writes. That explains why the name did not change in this run. It also rules out a pilot-name validation or EEPROM rejection as the cause of the three reported failures. The capture ends at the proxy boundary. It cannot distinguish delivery to the browser from Configurator parser state or request matching. The public Configurator source documents retry-on-timeout behavior, but the capture contains no client-side receive bytes or pending-request trace from this revision. [MSP handlers](../../src/main/msp/msp.c#L4261) · [Configurator MSP retry logic](https://github.com/betaflight/betaflight-configurator/blob/master/src/js/msp.js)

**The thin probe independently corrupts the MSP stream.** At 11:26:11.600, `[HBHEX` appears immediately after `…;PR` in the declared 89-byte `MSP_BOXNAMES (116)` payload. After the heartbeat newline, `EARM;…` resumes and the proxy reports bad CRC. Replaying the reconstructed frame yields observed checksum `0x3B` and expected `0x12`, matching the proxy. Removing the heartbeat restores the valid original checksum `0x02`, which the proxy flagged as stray after losing framing. The source checks only the hardware THRE/TEMT bits and synchronously emits text, even if the UART0 software TX ring holds the remainder of a reply. The capture contains 30 MSPv1 CRC errors and 39 stray-`0x02` warnings. Heartbeat insertion is confirmed for the pictured corrupt frame. Its contribution to the missed save ACKs remains unproven, and the first three ACKs were logged as intact, standalone six-byte chunks. [Corrupt frame](../../tempfiles/phase7.log#L8220) · [Heartbeat gate](../../src/platform/ARIES/aries_probe.c#L143)

The capture reports zero trap panics, Timer 2 freeze reports, and serial disconnects. The maximum loop interval latched at `65535` in the 16-bit probe field by 11:25:31.475, so the reported value is a lower bound on a previous gap. This field does not timestamp the gap or identify the task responsible. [Heartbeat sample](../../tempfiles/phase7.log#L2585)

## Regression coverage and results

| Test | Arrange, act, and assert | Host baseline |
| --- | --- | --- |
| `Phase7_FeatureConfigRetry_EmitsExactAckWithoutInvokingSave` | Push the captured request through the real UART0/MSP path three times. Require the exact ACK and zero writes to the mocked EEPROM handler on every retry. | Pass |
| `Phase7_ExplicitPilotNameWrite_ReadsBackAndCallsSaveHandler` | Explicitly send the MSPv2 name write, EEPROM request, and readback that are missing from the capture. Require correct wire replies and one call to the mocked persistence handler. This tests dispatch and readback in RAM. | Pass |
| `Phase7_HeartbeatDue_DefersUntilUart0SoftwareRingDrains` | Queue reply bytes using the real driver with hardware TX busy. Mark THRE/TEMT idle while the ring remains nonempty, then advance the probe past its deadline. Require the heartbeat to defer and emit after the ring drains. | Fails as expected. It prints early and consumes the heartbeat deadline. |

`make -C src/test test_aries_msp_cli_full_protocol_unittest` passed 8/8. `make -C src/test test_aries_thin_probe_unittest` passed 6/7 with the new regression failing. [MSP suite](../../src/test/unit/aries_msp_cli_full_protocol_unittest.cc) · [Thin-probe suite](../../src/test/unit/aries_thin_probe_unittest.cc)

## Evidence scoring

| Evidence | Score | Rationale |
| --- | ---: | --- |
| Save failure occurs before name or persistence commands | 10/10 | Nine replies match the captured feature request byte-for-byte. The command log contains no name or persistence writes. |
| Thin probe can inject ASCII into a binary response | 10/10 | The physical byte trace, current source, and host regression agree on the mechanism. |
| Heartbeat corruption caused the save ACK retries | 3/10 | The shared stream contains corruption, but the ACKs themselves validate at the proxy. A browser receive/dispatch trace or controlled clean-versus-probe capture would distinguish the remaining explanations. |
