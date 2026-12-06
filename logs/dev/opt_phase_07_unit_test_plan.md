# Optimization Phase 7 unit test plan

TDD Steps 1 and 2 on `optimization/nidar-v2-2-footprint-and-nav`, baseline `7df5fab5c`. This plan covers receiver input, ESC PWM cadence, and GNSS transport and parsing. Hardware selections remain pending. [Phase 7 roadmap](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) · [Hardware gap register](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)

## Executable cases

| Case | Arrange and act | Expected result and reason |
| --- | --- | --- |
| PPM frame publication | Acquire an eight-channel lock, then send changed controls one edge at a time. | The old sample remains visible through the eighth pulse. The sync gap publishes the complete frame once, keeping sticks and arm switch on the same sample. |
| PPM exact boundaries | Send 751 µs and 2,249 µs channels, followed by a 2,701 µs sync gap. | All channels publish intact. These are the first accepted values at the existing decoder's exclusive boundaries. |
| PPM malformed widths | Inject 749, 750, 2,250, 2,251, or 2,700 µs in a channel and send another valid frame. | The malformed frame leaves the last good sample unchanged and never marks RX fresh. The next valid frame publishes, so a glitch neither delays loss detection nor latches the decoder. |
| PPM wrong channel count | Send two channels or nine after acquiring eight. | No new sample publishes and no channel is overwritten. The next eight-channel frame recovers. |
| PPM counter rollover | Set up a capture at `0xff00` and send the first channel through the 16-bit wrap. | The complete frame preserves the first and last channel widths. This guards the timer-backed reference decoder against wrap-induced stick jumps. |
| PWM frame period | Set 50 Hz or 400 Hz explicitly, drive the real motor vtable, and raise the Timer 1 interrupt to finish each pulse. | Repeated frames stay low 1 µs before their deadlines and start at 20,000 or 2,500 µs. Timer 1 initially schedules a 1,100 µs pulse and then a 1,900 µs pulse. A premature call cannot slide the next start. |
| UART2 receive ring | Inject three 100-byte bursts through the real trap and UART2 RX driver with mocked 16550 registers. | The UART2 software ring reads all 300 bytes in order, including across wrap. |
| NAV-PVT partial input and units | Split a 100-byte frame across reads and hold back the final checksum byte. | Publication waits for that byte. Signed coordinates, MSL altitude, NED velocities, speed, course, and fix status follow the Betaflight units. |
| NAV-PVT checksum | Corrupt CK_A and CK_B independently before sending another valid frame. | Either checksum error leaves the last solution intact. The next valid frame publishes. |
| NAV-PVT payload length | Seed a valid solution, then send checksummed messages with 24-, 91-, or 93-byte payloads. | Reject each malformed message without advancing the solution. A short message could otherwise publish a new time with stale data from the previous payload. |
| NAV-PVT noise and message class | Send ASCII noise, a false preamble, and a checksummed message with the NAV-PVT ID under an unrelated class. | Only the following valid NAV-PVT frame can publish a position. |
| NAV-PVT fix loss | Send a valid 3D fix, followed by a 3D record without `gnssFixOK` or a 2D fix. | The flight controller clears its current GPS fix in both cases. |
| NAV-PVT epoch timing | Send epochs 100 ms apart across the GPS week boundary. | The solution interval remains 100 ms across rollover. This verifies decoding of the intended cadence. |

The PPM suite exercises the shared timer-backed decoder through synthetic capture callbacks. The PWM and UART2 suites use the existing ARIES host MMIO fixture. The NAV-PVT suite feeds raw bytes directly into the current parser. It uses the u-blox M10 message layout and tests the receive contract for the Phase 7 implementation. [PPM suite](../../src/test/unit/aries_phase7_ppm_unittest.cc) · [PWM suite](../../src/test/unit/aries_pwm_motor_unittest.cc) · [UART suite](../../src/test/unit/aries_uart_hw_unittest.cc) · [NAV-PVT suite](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc) · [u-blox M10 interface description](https://content.u-blox.com/sites/default/files/documents/u-blox-M10-SPG-5.30_InterfaceDescription_UBXDOC-304424225-20395.pdf#page=108)

## Host baseline

```sh
make -C src/test -j4 -k test_aries_phase7_ppm_unittest test_aries_phase7_nav_pvt_unittest \
    test_aries_pwm_motor_unittest test_aries_uart_hw_unittest
```

PPM passed 5/5, PWM passed 28/28, UART passed 21/21, and NAV-PVT passed 5/6. The host command returns a failure because the existing parser accepts all three malformed NAV-PVT lengths and changes the published epoch. The suite stays enabled so the failing test is visible to the implementation agent.

## Integration cases for the Phase 7 implementation

| Area | Test design |
| --- | --- |
| Receiver hardware and routing | With PPM selected, inject timed IRQ 11 events for the confirmed Bank 1 input. Inject an IRQ 10 gyro event between channel edges to verify there is no cross-dispatch. Require a complete frame to refresh RX, and stop edges to exercise the existing receiver-loss path. The physical input pin, triggering edge, and measured receiver timing are fixture inputs once confirmed. The shared decoder tests use synthetic timing only. |
| ESC target defaults | With the bench-confirmed rate and endpoints, initialize from the target defaults. Exercise disarmed output, minimum and maximum commands, and exit from an active pulse. Assert the selected cadence and pulse widths through mocked Timer 1 and GPIO. Both rates and the pulse-width examples in the current fixture are explicit test inputs. |
| GNSS startup and configuration | Capture writes to the GNSS port and check valid UBX framing, a 100 ms measurement period with one measurement per navigation epoch, recurring NAV-PVT enabled, and NMEA output disabled. Exercise missing ACK and NAK paths and check that the task returns without blocking. The startup baud and receiver profile come from the selected module. |
| GNSS runtime integration | Deliver valid packets and UART2 overrun/framing faults to the firmware receive path. Check that a damaged packet cannot refresh a solution, a complete packet restores updates, and silence ages out the last fix. The plan separately calls for a ten-minute physical soak with zero UART2 overrun or framing errors. |
