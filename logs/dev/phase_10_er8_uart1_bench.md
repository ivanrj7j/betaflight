# Phase 10 follow-up · Standalone ER8 UART1 receiver capture

## 1. Traceability

Branch `optimization/m10-gps-betaflight-test`, baseline `d7f8c1a1b` plus workspace changes. Target ARIES v3 and THEJAS32 at 100 MHz. This follow-up implements the [approved test plan](phase_10_er8_uart1_bench_test_plan.md) for [serial receiver microcomponent 06_A](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md#microcomponent-06_a-serial-receiver-subsystem--non-inverted-crsfelrs-engine-uart1). Manufacturer and protocol references are in the [ER8 knowledge entry](../../knowledgebase/datasheets/radiomaster-er8/README.md). Host verification is complete. Four physical COM9 sessions verified 17,009 RC frames and 692 link-statistics frames at the 576000-baud host setting. See [Sections 9 and 10](#9-verified-er8-link-and-input-sequence) for the evidence and timestamps.

## 2. Scope and artifacts

- [Flashable receiver-only image](../../tempfiles/receiver_test.bin), **5604 bytes**, and [matching ELF](../../tempfiles/phase_10/receiver_test.elf), **41396 bytes**. SHA-256 for the BIN is `8ad672cf8480c9c0c1aff854927696a57f52f8a7baef3bceb0bf5a5cae4d1b00`.
- UART1 passively captures the ER8 CRSF line at **420000 baud nominal, 8N1**. The image uses the two UARTs and the cycle counter. The host utility saves raw UART1 bytes and decodes link-statistics and channel frames.
- A [paired copy](../../obj/main/receiver_test.elf) is available to the existing verifier under the dedicated receiver test name. The M10 firmware uses its own artifact names.

## 3. Unit-test rationale

The [five firmware mock cases](../../src/test/unit/aries_er8_uart1_bench_unittest.cc) validate latch sequencing and divisors, UART1 RX under a stalled USB output, the exact boot record, clear-on-read error flags and overflow recovery. These cases distinguish electrical corruption from logger backpressure and protect the separate UART directions.

The [ten host cases](../../src/test/unit/aries_er8_capture_unittest.py) validate USB fragmentation, both packed-channel formats, signed RSSI and SNR, bad CRSF lengths and CRCs, unknown CRSF frame types, damaged USB records, sequence gaps, counter serialization, gap-induced parser reset, RC staleness and recovery, wrap and reboot, and preservation of more than 256 KiB. Together they cover cases in which stale or damaged data could otherwise look like valid stick movement. The test plan contains the input and expected outcome for each group.

## 4. Implementation rationale

[The firmware](../../src/platform/ARIES/bench/er8_uart1_capture.cpp) reuses ARIES startup, trap entry and SRAM layout. It enters with UART interrupts disabled. The [capture engine](../../src/platform/ARIES/bench/er8_uart1_capture.h) follows the VEGA SDK divisor-latch sequence, observes the ARIES one-byte FIFO erratum, and reads line status once per receiver poll. The comparison sources were the [VEGA UART driver](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c), [STM32 UART implementation](../../src/platform/STM32/serial_uart_ll.c) and [ESP32 UART implementation](../../src/platform/ESP32/serial_uart_esp32.c).

The 2048-entry receive ring preserves ordering when UART0 is temporarily busy. The transmitter checks THRE before writing, and record framing services UART1 between processing individual bytes. It sends explicit gap markers and separate counts for overruns, line errors and known software drops. The trap record preserves cause, PC, fault value and return address. The build targets RV32I with Zicsr and Zifencei for the no-RVC and no-M bench audit, uses the soft-float `ilp32` ABI, and links without runtime libraries.

The [host logger](../../scripts/er8_uart1_capture.py) uses pyserial at **576000 baud**. Each CRSF observation is derived on the host after writing the accepted raw bytes. Channel freshness describes frame arrival on UART1. RF health is shown separately when the ER8 sends link statistics. The raw RF mode value is kept as transmitted by the receiver.

## 5. Verification and running the capture

[Verification transcript](phase_10_er8_uart1_bench.log) records 10/10 Python cases, 5/5 C++ cases and the ELF/BIN checks. A mocked COM9 run also exercised the CLI and verified the binary, JSONL, and optional hex files. The physical host runs used the proxy. The decoded logger was exercised in the mock.

The standalone cross-build used `riscv32-esp-elf-g++ -march=rv32i_zicsr_zifencei -mabi=ilp32 -std=c++17 -O2 -ffreestanding -fno-exceptions -fno-rtti -nostdlib` with [startup.S](../../src/platform/ARIES/startup.S), [the receiver source](../../src/platform/ARIES/bench/er8_uart1_capture.cpp), [the ARIES linker script](../../src/platform/ARIES/link/aries_v3.ld), section GC and the ARIES include path. `riscv32-esp-elf-objcopy -O binary` produced the flash image.

With propellers removed, flash the BIN manually from the host. Release the flasher and any Configurator proxy from the COM port before starting this capture from the repository root. Substitute the board's COM port as needed. The logger creates a new capture directory and requires pyserial in the host Python environment.

```powershell
py -m pip install pyserial
py scripts/er8_uart1_capture.py COM9 --hex --output-dir tempfiles/phase_10/er8_capture
```

Expect status lines once per second. With the receiver bound and sending CRSF, `raw_bytes` and frame counts increase, and `rc_active` shows all 16 channel values. Move the sticks and switches and verify corresponding values. After switching the radio off, observe link quality or watch for `rc_stale` if RC frames stop. Switch it back on and confirm recovery. This image uses serial status as its activity indicator. Press Ctrl+C and keep `uart1_raw.bin`, `status.jsonl` and `uart1_raw.hex` from the capture directory for review.

## 6. Silicon invariant audit

| Check | Result |
| :--- | :--- |
| Branch | Permitted optimization branch |
| Artifacts | Dedicated ELF and BIN staged and paired |
| Image and SRAM | 5604 B BIN, 18528 B reserved from origin to `_end`, 229280 B headroom against the 247808 B ceiling |
| Entry | `0x00202000` |
| Instruction audit | 0 RVC, 0 M-extension opcodes, 0 hardware float opcodes |
| Double helpers | 0 |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter groups | Omitted by the standalone capture image |
| Stack and end | 8192 B stack, `_end` at `0x00206860`, linker ceiling `0x0023E800` |
| Image identity | Packaged BIN byte-for-byte matches the ELF's loadable output |

## 7. Decision scoring and remaining verification

| Decision | Score | Rationale |
| :--- | :--- | :--- |
| Receiver-only startup and two UARTs | 10/10 | Limits the capture to ER8 RX and diagnostics. |
| Binary transport and host decoding | 9/10 | Leaves logging overhead below UART0's theoretical throughput and preserves malformed receiver input. Sustained throughput needs a physical run. |
| Gap tracking on both links | 9/10 | Prevents cross-gap RC decoding and makes hardware overrun events visible even when the exact missing byte count is unknown. |
| Live mode based on observed UART frames | 10/10 | Identifies CRSF and fresh channel data without assigning an unobservable receiver operating mode. |

The user-flashed captures verify standalone receiver input and link statistics. Return telemetry, controlled link loss and recovery, and the full Betaflight Receiver tab remain open.

## 8. COM9 capture review

The [uploaded proxy capture](../../tempfiles/com9_20261215_172057_proxy.log#L5) opened `COM9` at **115200 baud**. The [receiver logger](../../scripts/er8_uart1_capture.py#L16) expects **576000 baud** for the receiver bench image. The proxy records 2578 receive chunks and 75110 bytes over 51.546 s (`17:20:57.927` to `17:21:49.473`).

Replaying every received hex chunk in timestamp order through `CaptureSession` recovered zero valid USB capture records. A separate direct scan of the bytes recovered zero CRC-valid `0x16` channel frames or `0x14` link-statistics frames. The baud mismatch is confirmed between the recorded host setting and the bench build requirement. This capture does not establish the receiver's physical UART1 state or the order of the operator's inputs.

The capture also has zero Configurator client connections and zero host writes. A host-only mock at 576000 confirmed that the proxy passes the rate to its serial opener, preserves the exact input with `--raw`, and produces bytes the receiver decoder can read. The eight existing proxy unit tests passed. This verifies the capture and decode path without measuring the physical USB link.

Either use the live receiver logger in Section 5 or record the session through the existing proxy and decode it offline. To use the proxy, run the following on the host with Configurator disconnected and provide the session's `raw_rx.bin`. The raw file includes board timestamps in the binary records. The proxy keeps its text log alongside it.

```powershell
py scripts/com_proxy.py COM9 --baud 576000 --raw --quiet-hex
```

Checking the configured baud and record CRC before attributing channel changes scores **10/10** because a validated frame is required to attribute an input to a channel. The correctly configured follow-up captures are recorded below.

## 9. Verified ER8 link and input sequence

Three [host-flashed](../../tempfiles/receiver_test.bin) capture sessions at 576000 baud each replayed to `rc_active`. Each full hex dump was reconstructed in chronological order and validated first by the bridge CRC and sequence count and then by the CRSF frame CRC. No Configurator client was required.

| COM9 capture | RC frames | Link-statistics frames | Material channel changes |
| :--- | ---: | ---: | :--- |
| [17:28:54 session](../../tempfiles/com9_20261215_172854_proxy.log) | 5474 | 223 | CH3 moved first at `17:28:57.412`, then CH4 moved both ways from `17:28:57.754` to `17:29:01.318`. CH1 swept from `17:29:02.224` to `17:29:05.209`, with a brief CH2 increase at `17:29:04.411`. CH1 and CH2 moved again around `17:29:15`. |
| [17:29:46 session](../../tempfiles/com9_20261215_172946_proxy.log) | 467 | 19 | All 16 channels stayed constant. |
| [17:29:52 session](../../tempfiles/com9_20261215_172952_proxy.log) | 3161 | 129 | CH4 moved first at `17:29:56.068`, with CH3 following at `17:29:56.177`. CH1 swept from `17:29:59.630` to `17:30:02.067`; CH2 rose in three short excursions from `17:30:00.130` to `17:30:02.114`, peaking at 1434 from a 992 center. |

All 371 link-statistics frames reported 100% uplink link quality and RF mode byte `7`. There were zero bridge checksum errors, missing record numbers, CRSF checksum errors, or reported UART overruns, framing errors, parity errors, breaks or software drops within the three captured windows. The observed gaps between files span separate host sessions. The preceding 115200-baud capture could not establish an RC timeline, and the 576000-baud captures verify the receiver link in the available windows.

Under the [default AETR order](../../src/main/pg/rx.c#L126), CH1 is roll, CH2 pitch, CH3 throttle, and CH4 yaw. The capture establishes channel numbers and changes. Axis assignments depend on the handset model's channel mapping and directions. CH5–CH16 stayed constant across all three files. Telemetry-menu actions produced no observable changes to those channels or the RF mode and power index in these captures.

This host replay scores **10/10** for separating physical receiver data from what the proxy prints. `--quiet-hex` suppresses the normal live hex display while leaving it in the log. For a live decoded display, open COM9 with the receiver logger from Section 5 after closing the proxy. The observed windows verify RC and link-statistics reception. A controlled radio-off/reconnect interval was not present in these files.

## 10. Timestamped follow-up capture

The [17:35:42 session](../../tempfiles/com9_20261215_173542_proxy.log) yielded 7907 channel frames and 321 link-statistics frames from `17:35:42.818` through `17:36:15.270`. All link reports showed 100% uplink quality. Bridge record gaps, CRC errors, and reported UART errors or drops were zero. CH5–CH16 stayed constant.

| Proxy timestamp | Observed channel action |
| :--- | :--- |
| [17:35:46.177](../../tempfiles/com9_20261215_173542_proxy.log#L636) | CH3 rose from its low value of 174 and reached 1808. Five periods above 1750 began at `17:35:46.834`, `17:35:48.724`, `17:35:50.084`, `17:35:50.598`, and `17:35:51.552`. |
| [17:35:52.770](../../tempfiles/com9_20261215_173542_proxy.log#L1878) | CH4 swept high, low, high, low, high, then dipped below center and returned. The first high and low extremes were 1811 at `17:35:53.614` and 174 at `17:35:54.536`. |
| [17:35:57.521](../../tempfiles/com9_20261215_173542_proxy.log#L2781) | CH3 returned to 215 or below and subsequently stayed at 174. |
| [17:36:00.006](../../tempfiles/com9_20261215_173542_proxy.log#L3249) | CH2 moved high, low, then high again. Extremes were 1811 at `17:36:00.208`, 186 at `17:36:01.130`, and 1705 at `17:36:02.333`. |
| [17:36:03.348](../../tempfiles/com9_20261215_173542_proxy.log#L3879) | CH2 dipped below center as CH1 started upward at `17:36:03.380`. CH1 reached 1811 at `17:36:03.536`. |
| [17:36:04.958](../../tempfiles/com9_20261215_173542_proxy.log#L4185) | CH1 moved the other way, reaching 183 at `17:36:05.223`. CH2 dipped again at `17:36:05.254`. |
| [17:36:08.443](../../tempfiles/com9_20261215_173542_proxy.log#L4848) | CH2 made a final smaller dip to 853, then the channels settled back to their opening values. |

For onset times, the replay grouped excursions at least 45 raw counts away from the opening value in each direction. The timestamp is the proxy receive time of the chunk completing the frame. Physical stick directions depend on the handset's channel mapping and reversal settings.
