# Phase 10 I²C2 follow-up and queued probe output

2026-12-08 · `optimization/nidar-v2-2-footprint-and-nav` · Phase 10 remediation worktree based on `15214a0fd`

## 1. What the new capture shows

The 22:43:41 image eliminated the recurring ready-phase aborts. The new capture contains 38 complete `[I2C2D]` records reconstructed from RX text and hex dumps, with `stepRdy=0`, `stepHung=0`, `txnHung=0`, `nack=0`, and `rxFfe=0`. The heartbeat count matches `txnRdy` in every record. The traced boot reaches **99,009 successful I²C2 transactions and 17 total-deadline aborts** at 205.111 s. I²C0 stays at two and the UART1, UART2 and SPI3 counters stay at zero. The previous probe reached 209 I²C2 errors in the first 20 s. The new probe has zero at 20.011 s and reaches one by 30.011 s. [New capture](../../tempfiles/i2c2.log#L6-L25) · [Previous capture](../../tempfiles/i2c_betaflight.log#L268-L273) · [Final counters](../../tempfiles/i2c2.log#L15664-L15674) · [Firmware identification](../../tempfiles/i2c2.log#L15683-L15693)

| Hypothesis | Verdict |
| --- | --- |
| Phase timeout still discards ready I²C2 transfers | **Refuted in this run.** Every captured I²C2 error is a whole-transaction deadline abort. |
| Remaining errors come from a NACK or missing ready status | **Refuted as the recorded abort mechanism.** The last-abort snapshots are phase 5 (`RD_WAIT_ADDR_TXC`) with `SR0=0x9A` or `0xBA`, both with `TxC` and `RxC` set. `SR1=0`. |
| The UART probe adds enough poll delay to push an already-active read beyond its total deadline | **Source mechanism confirmed, per-event attribution pending.** `ariesProbeTickMain()` ran after `ariesAdcUpdate()` and emitted both records through a synchronous character loop. The final two raw reads total 107 bytes, about 9.29 ms of wire time at 115,200 baud, 8N1. The reported longest poll gap was 9.416 ms and longest transaction age was 10.481 ms. Each snapshot interval added at most one error. The capture has no per-transaction timestamp or no-probe control run to assign all 17 errors to UART output. |

The 10 ms check still guards the whole transaction. A diagnostic pause can exceed that budget when added after the initial register-select write. Keeping that check avoids masking actual transfers that exceeded their bound. The source of the diagnostic pause can be removed without changing I²C controller sequencing or ADC cadence. [Phase deadline and total guard](../../src/platform/ARIES/bus_i2c_aries.c#L367-L423) · [System task order](../../src/main/fc/tasks.c#L158-L173) · [Early UART transmitter](../../src/platform/ARIES/system.c#L251-L268)

## 2. Implementation

The periodic heartbeat now formats `[HBHEX]` and optional `[I2C2D]` together and queues the complete records on idle UART0 using the existing serial vtable. Queuing requires space for the entire payload. A pending telemetry reply or insufficient capacity defers the heartbeat without advancing its due time. The system and serial task calls to `uartPollTx()` handle wire transmission later through the existing bounded drain. The byte layout stays compatible with the proxy. The fixed format fits 67 bytes for the heartbeat and 141 for the diagnostic, plus a terminator. The thin build allocates only the heartbeat buffer. Timer 2 freeze reporting continues to use the emergency UART path. [Probe change](../../src/platform/ARIES/aries_probe.c#L98-L140) · [Ring writer](../../src/main/drivers/serial_uart.c#L527-L575) · [Bounded UART drain](../../src/platform/ARIES/serial_uart_aries.c#L280-L318)

The VEGA SDK's direct transmitter waits on `UART_LSR` around the write. STM32's TXE and ESP32's TX FIFO service show the common separation between depositing bytes in the software ring and moving them onto the wire. ARIES keeps its previously verified polled drain and IRQ handling. [VEGA SDK UART](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c#L121-L131) · [STM32 UART](../../src/platform/STM32/serial_uart_ll.c#L500-L513) · [ESP32 UART](../../src/platform/ESP32/serial_uart_esp32.c#L290-L304)

## 3. Tests and results

| Test | Arrange, act and assert |
| --- | --- |
| Idle heartbeat and canary | Hold TEMT low through a due heartbeat. Release it, check the queued text, drain it through the normal UART poll and verify that an early tick enqueues nothing. Corrupt the canary and verify the next queued status reports the fault. [Test](../../src/test/unit/aries_thin_probe_unittest.cc#L274) |
| Pending MSP response | Leave a prior reply suffix in the software ring while hardware reports idle. Ensure the bytes are preserved and the probe queues only after the suffix drains. [Test](../../src/test/unit/aries_thin_probe_unittest.cc#L316) |
| Whole record admission | Supply a ring too small for the two records. Verify that no prefix is queued, the UART data register is untouched and the heartbeat stays due. Restore capacity at a ring-wrap boundary and verify both complete records, wire delimiters and unchanged hardware register. [Test](../../src/test/unit/aries_thin_probe_unittest.cc#L346) |
| Maximum diagnostic values | Format maximum 32-bit counters and maximum byte-sized register fields. Verify that all decimal and zero-padded hexadecimal fields and the final line ending fit. [Test](../../src/test/unit/aries_thin_probe_unittest.cc#L378) |

The first host probe run reproduced three assertion failures on the synchronous implementation. After the change, **147 C++ tests passed across eight focused suites** covering the probe, UART, MSP preflight, I²C, ADC and logger. This includes the 62 I²C/ADC/logger tests that guard the previous fix and the 10 ms deadline. **48 Python tests passed** across the transport, proxy, ELF invariants and artifact suites.

```sh
probe_host_obj=$(mktemp -d /tmp/aries-probe-tx-tests.XXXXXX)
make -C src/test -k -j8 OBJECT_DIR="$probe_host_obj" USE_COVERAGE= \
  CXX='g++ -D_Static_assert=static_assert' \
  test_aries_thin_probe_unittest test_aries_phase6_i2c_sensors_unittest \
  test_aries_adc_i2c_battery_unittest test_aries_phase10_integration_unittest \
  test_aries_phase10_logger_unittest test_aries_uart_rx_unittest \
  test_aries_uart_tx_drain_unittest test_aries_preflight_uart_msp_unittest
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest \
  src.test.unit.aries_phase8_bench_unittest src.test.unit.aries_com_proxy_unittest \
  src.test.unit.aries_elf_invariants_unittest src.test.unit.aries_phase10_artifact_unittest -v
```

## 4. Build and physical verification

| BENCH profile | BIN bytes | SRAM section total | `_end` | Artifact pair |
| --- | ---: | ---: | --- | --- |
| I²C2 diagnostic, queued | 172,712 | 201,214 | `0x00233200` | [BIN](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_i2c_probe_queued.bin) · [ELF](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_i2c_probe_queued.elf) |
| Thin probe, queued | 171,756 | 200,214 | `0x00232E20` | [BIN](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_thin_queued.bin) · [ELF](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_thin_queued.elf) |
| Clean | 170,844 | 199,270 | `0x00232A70` | [BIN](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_clean.bin) · [ELF](../../tempfiles/phase_10/i2c2_followup/betaflight_ARIESV3_bench_clean.elf) |

All three builds passed `build_verify.sh` 10/10 with entry `0x00202000`, zero RVC, M-extension and FPU opcodes, no double-float helpers, and matching ELF/BIN load bytes. The diagnostic has 46,592 bytes from `_end` to the `0x0023E800` linker ceiling. All six staged hashes matched. The clean pair and its map are in `obj/main/` for the repository ELF suite. [Build verifier](../../src/test/unit/aries/build_verify.sh) · [Staged manifest](../../tempfiles/phase_10/i2c2_followup/SHA256SUMS)

For the host bench check, use the **I²C2 diagnostic, queued** image. Capture at least 30 seconds before opening Configurator, around three minutes of normal polling and another 30 seconds after closing. Compare `txnRdy`, `maxPollGapUs`, and `maxTxnDtUs` in `[I2C2D]` against the latest capture. `okTxns` should keep rising and the previous pattern of total-deadline increments should disappear or decrease. `stepRdy` should stay at zero, MSP should retain valid checksums, and the Timer 2 deadman should stay quiet. The new records may take longer to arrive on the host because the queue drains in ordinary task visits. Their counters represent the snapshot when queued. A clean-profile repeat can help distinguish any remaining probe effect from bus behavior. [Host proxy](../../scripts/com_proxy.py) · [Comparison capture](../../tempfiles/i2c2.log)

### Queued build bench result

The ARIESV3 Configurator log reports build time `Dec  8 2026 23:00:34`, matching the staged queued diagnostic ELF. Reassembling the COM9 receive text and hex dumps yielded 26 paired heartbeat and I²C2 snapshots from 15.012 to 140.036 s of board uptime. The successful transaction counter rose from 7,123 to **67,947**. The heartbeat I²C2 count and all six I²C2 error counters remained zero in every snapshot. [Capture start](../../tempfiles/i2c3.log#L6-L17) · [Final counters](../../tempfiles/i2c3.log#L5393-L5398) · [Firmware identification](../../tempfiles/i2c3.log#L5411-L5415)

| Metric | Synchronous probe, `i2c2.log` | Queued probe, `i2c3.log` |
| --- | ---: | ---: |
| I²C2 aborts at about 140 s uptime | 10 | 0 |
| Longest I²C2 poll gap in each capture | 9.416 ms | 1.914 ms |
| Longest I²C2 transaction in each capture | 10.481 ms | 3.120 ms |
| Largest heartbeat loop time in each capture | 9.414 ms | 1.958 ms |

Configurator exchanged MSP traffic for 70.721 s. I²C2 completions kept rising before, during, and after the connection. The proxy logged no bad checksums, stall, Timer 2 freeze, or trap. I²C0 was already at two errors in the first snapshot and stayed there. [Prior 140 s checkpoint](../../tempfiles/i2c2.log#L8507) · [Configurator connection](../../tempfiles/i2c3.log#L42) · [Configurator disconnect](../../tempfiles/i2c3.log#L5359)

**Bench verdict:** The I²C2 regression did not recur with queued diagnostics. The lower poll gap and transaction age support the UART scheduling explanation. The capture covers 125.024 s between the first and last snapshots, including a shorter connected period than the planned soak.

## 5. Assessment

| Decision | Score | Evidence |
| --- | --- | --- |
| Previous phase-timeout fix | 10/10 for captured behavior | Zero ready-phase timeouts across 38 probe records. |
| Remaining timeout attribution | 9/10 | The UART wire wait fits the earlier poll gaps. The queued trace shows lower poll gaps and zero aborts. The synchronous capture lacks per-abort timestamps. |
| Queued probe implementation | 9/10 | Ordered TX ring, complete admission, maximum field tests, three verified firmware profiles and a passing physical bench capture. The longer soak remains open. |
