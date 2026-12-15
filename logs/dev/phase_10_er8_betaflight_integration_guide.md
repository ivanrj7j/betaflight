# Phase 10 follow-up · Replaceable receiver implementation and bench guide

## 1. Baseline and scope

The first receiver-only integration run exposed a scheduler dependency on gyro detection. The [receiver-only handoff](phase_10_er8_receiver_only_scheduler_handoff.md) records the diagnosis and the additional regression and bench checks for this setup.

Test-first baseline on 2026-12-15 at `d7f8c1a1b` on `optimization/m10-gps-betaflight-test`, with the current workspace changes. ARIES v3 uses the THEJAS32 RV32IM core at 100 MHz. The target already selects serial RX, generic CRSF, and UART1. The ER8 capture verified non-inverted CRSF at nominal 420000 baud into `J2_15` (`PB3`). The M10 profile uses UART0 for MSP at 115200 baud and UART2 for GPS. [Target configuration](../../src/platform/ARIES/target/ARIESV3/target.h#L327), [physical ER8 capture](phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture), [RX micro-plan](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md#microcomponent-06_a-serial-receiver-subsystem--non-inverted-crsfelrs-engine-uart1)

A compatible CRSF receiver can reuse the same provider and settings. A different supported protocol uses an explicit, disarmed software handover. Power down before changing bench wiring. The replacement receiver's interface, pinout, and power requirements depend on its own specifications. Firmware approval is the next TDD gate. [Test plan and fixture rationales](phase_10_er8_betaflight_integration_unit_test_plan.md), [development workflow](../../DEVELOPMENT_GUIDE.md#step-2-present-tests--await-user-approval-the-mandatory-gate)

## 2. Implement the provider boundary after approval

1. **Use generic CRSF for the ER8.** Keep the provider's baud, polarity, framing, parser and metrics behind the receiver callbacks in `rxRuntimeState_t`. Use the configured port instead of an ER8-specific path. `SERIALRX_TARGET_CUSTOM` is enabled only in the host test and supplies eight independent channels to catch assumptions about CRSF's 16. Reuse the existing startup dispatch for both initial startup and selection during handover. [RX dispatch](../../src/main/rx/rx.c#L241), [RX runtime](../../src/main/rx/rx.h#L183), [CRSF init](../../src/main/rx/crsf.c#L659)
2. **Reset the decoder as a single operation.** Give CRSF initialization access to its write position, frame timing, completion flag and link-state bookkeeping. Start each session with clean frame assembly and no publishable sample. Pair clean decoded channel defaults with an empty receive status. This closes both reproduced restart cases even when an old frame suffix arrives within the ordinary inter-byte timeout. [CRSF input](../../src/main/rx/crsf.c#L360), [CRSF status](../../src/main/rx/crsf.c#L514)
3. **Validate and serialize the handover in the RX core.** The tests specify `rxApplySerialReceiverConfig(const rxConfig_t *candidate)` as the proposed in-memory entry point. Run at a receiver task boundary after verifying the vehicle is still disarmed and no RX task update is in progress. Check the candidate pointer, compiled provider and port ownership before touching the active receiver. Use the existing provider selection and serial ownership sources for validation. An exact match to a healthy current receiver is a no-op. A later retry must still attempt initialization if the receiver slot is unavailable. Preserve existing persistence behavior and connect an approved disarmed caller to this entry point so normal operation can reach it. [RX processing boundary](../../src/main/rx/rx.c#L570), [serial claiming](../../src/main/io/serial.c#L508), [MSP write path](../../src/main/msp/msp.c#L4304)
4. **Retire UART1 before exposing the replacement.** Quiesce the old UART's interrupt/callback and clear pending RX using the platform driver and bounded operations. `closeSerialPort()` releases the callback and claim. The platform path must provide any additional interrupt masking and receive drain needed to prevent buffered bytes from crossing sessions. Preserve UART0 MSP and UART2 GPS claims and interrupt state. Keep register writes in the ARIES driver and apply the established divisor-latch and FIFO rules. [Serial close](../../src/main/io/serial.c#L578), [ARIES UART](../../src/platform/ARIES/serial_uart_aries.c#L247), [VEGA SDK UART](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c), [STM32 UART](../../src/platform/STM32/serial_uart_ll.c#L182), [ESP32 UART](../../src/platform/ESP32/serial_uart_esp32.c#L228)
5. **Publish clean receiver state.** Invalidate pending status, channel count and held samples from the old provider, per-channel validity, frame timestamps, and receiver-derived signal metrics. Use the existing mapping and signal-loss processing. Set the receiver-loss arm guard for the new validity epoch and keep the real failsafe recovery interval. A fresh valid frame can update the Receiver tab before the arming guard clears. If the new open fails, expose an empty active receiver and safe throttle, keep the saved settings, and allow explicit retry. Ensure a shorter provider leaves no stale AUX values or active modes and that MSP uses the number of channels available from the active provider. [RX loss handler](../../src/main/rx/rx.c#L749), [failsafe recovery](../../src/main/flight/failsafe.c#L186), [MSP channels](../../src/main/msp/msp.c#L1423)

## 3. Verify on the host

Run the following from the repository root on Linux. Use a fresh object directory when test defines change. The alternate provider uses a test-only compiler define, and the test makefile can otherwise reuse an object built with earlier flags.

```sh
make -C src/test -j4 -k OBJECT_DIR=/tmp/betaflight-er8-verification \
  'LDFLAGS=-Wl,-T,unit/pg.ld' \
  test_aries_rx_crsf_unittest \
  test_aries_msp_cli_full_protocol_unittest \
  test_aries_m10_gps_msp_unittest \
  test_aries_rx_link_failsafe_edge_unittest \
  test_aries_m10_gps_startup_unittest \
  test_aries_m10_gps_bench_unittest \
  test_aries_target_config_unittest \
  test_aries_er8_uart1_bench_unittest
```

The baseline ran 104 host cases. The six failures are the expected starting point for production changes. After implementation, every suite should pass.

| Suite | Baseline |
| :--- | :--- |
| UART1, CRSF and provider handover | 35 passed, 6 failed |
| UART0 MSP and M10 MSP | 10 and 13 passed |
| Receiver link and failsafe | 14 passed |
| M10 GPS startup and M10 bench profile | 14 and 5 passed |
| Target configuration and standalone ER8 capture | 2 and 5 passed |

The two CRSF restart tests reproduce `RX_FRAME_COMPLETE` where the test requires `RX_FRAME_PENDING`. The four handover tests deliberately fail at the missing entry point before attempting the swap. Once the entry point exists, these cases check the real behavior through the tested UART1 interrupt and RX callbacks. The host verifies UART1 → CRSF → normalized receiver state and fixture receiver state → real UART0 MSP as separate paths. The real failsafe harness exercises its recovery delay. Physical testing closes the UART1 → receiver → UART0 path and verifies interaction with the live GPS. [UART1 and handover tests](../../src/test/unit/aries_rx_crsf_unittest.cc), [MSP tests](../../src/test/unit/aries_m10_gps_msp_unittest.cc), [failsafe tests](../../src/test/unit/aries_rx_link_failsafe_edge_unittest.cc)

## 4. Build and audit after the host tests pass

Use the existing `TARGET=ARIESV3 ARIES_M10_GPS_BENCH=1` profile in a clean cross-build. Use the thin probe only when needed for verification. Stage the resulting ELF and BIN with distinct integration filenames under `tempfiles/phase_10/` and copy the BIN to `obj/main/betaflight_ARIESV3.bin` for the verifier. Record sizes, SHA-256, audit output and expected serial behavior before the user flashes it. The test-only stage generated host executables. Firmware checks are pending as shown below. [Previous M10 build and staging](phase_10_m10_size_integrity.md), [build verifier](../../src/test/unit/aries/build_verify.sh), [ELF checks](../../src/test/unit/aries_elf_invariants_unittest.py)

| Audit | Result at the test gate |
| :--- | :--- |
| Branch | Verified permitted optimization branch |
| Artifact identity | Integration ELF/BIN and hashes pending |
| SRAM image and linked footprint | Pending safe ceiling and linker-cap checks |
| SRAM origin and entry | Verify `0x00202000` after linking |
| RVC instruction count | Verify zero |
| Soft-float and forbidden float operations | Pending disassembly and symbol audit |
| Trap vector alignment | Pending ELF audit |
| Stack reservation and image end | Pending ELF audit |
| Retained configuration | Verify `CONFIG_IN_RAM` and 8192-byte retained region |
| Silicon input and coexistence | Standalone UART1 receive evidence available. Integrated Receiver tab, loss/recovery and GPS coexistence pending. |

## 5. Run the hardware bench

1. Remove propellers, keep the vehicle disarmed and use the verified ER8 wiring. After the manual host flash, release the serial port from the flasher, then run the proxy at the full Betaflight build's UART0 rate. Use the board's COM port in place of `COM9` as needed. [Proxy](../../scripts/com_proxy.py)

   ```powershell
   py scripts/com_proxy.py COM9 --baud 115200
   ```

2. In Configurator choose **Manual**. Connect to `ws://127.0.0.1:5761` for the web client or `tcp://127.0.0.1:5761` for the desktop client. Verify `ARV3` and the proxy's `[CLIENT CONNECTED]` entry. Confirm the Receiver tab shows the configured map, 16 CRSF slots, correct directions for roll, pitch, yaw and throttle, and the expected response to one assigned AUX switch.
3. Turn the transmitter off and record the Receiver tab and loss indication. Turn it back on and record resumed stick updates and recovery timing while remaining disarmed. Check GPS readback before and after. Save the proxy capture and the sequence of stick and switch inputs under `tempfiles/phase_10/`.
4. For a second compatible CRSF receiver, power down, change the receiver, and repeat the same checks with its specified power and wiring. For another supported protocol, exercise the approved disarmed configuration handover and check the new channel count. Use the standalone 576000-baud ER8 logger separately if the full build needs wire-level UART1 diagnosis. [Standalone capture instructions](phase_10_er8_uart1_bench.md#5-verification-and-running-the-capture)

## 6. Decisions and baseline findings

| Decision | Score | Rationale |
| :--- | :--- | :--- |
| Reuse Betaflight's CRSF provider and RX callbacks | 10/10 | The same wire protocol and runtime can serve compatible hardware without linking an ER8-specific driver. |
| Test an independent eight-channel provider | 9/10 | The different frame and channel count expose assumptions the two CRSF fixtures share. Silicon validation still depends on the selected replacement hardware. |
| Require a disarmed, failure-safe handover | 9/10 | The proposed contract preserves a working link on validation failure and blocks stale control after an attempted replacement. The teardown path still needs implementation and timing review. |
| Exercise real UART interrupt and MSP paths separately | 8/10 | Each host fixture checks real processing plus exact state or wire output. The bench closes the control path and verifies concurrent GPS traffic. |

The capture proves the ER8 wire protocol and the host replay checks fixture-to-firmware interpretation. The two restart failures isolate independent pieces of old parser state, which motivates testing the restart directly as well as through the full handover. [Receiver restart evaluation](../../knowledgebase/codebase_evaluations/21_EVAL_CRSF_RECEIVER_RESTART.md)
