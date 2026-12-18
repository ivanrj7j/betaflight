# Phase 10 bench follow-up — automatic INA219 serial output

## 1. Traceability

2026-12-18. ARIESV3 THEJAS32 at 100 MHz. The checkout remains at `6f2f8caa7` on `optimization/uart1-mavlink-raw-probe`. The audited build used an isolated checkout of the same revision with the current source changes and the audit-permitted branch name. [Serial microcomponent](../../PLAN/03_SERIAL_COMMUNICATION_MSP_AND_CLI.md) · [Prior INA219 integration](phase_10_ina219_betaflight_bench.md) · [Standalone electrical and register evidence](../../knowledgebase/retrospective_logs/16_RETROSPECTIVE_INA219_BATTERY_BENCH.md)

## 2. Outcome

The INA219 status appears in the USB serial output about once a second when UART0 is idle. It reports the actual config word at `0x00`, raw bus-voltage bytes at `0x02`, and the same voltage and estimated cell count as standalone v3. The read count and the age of the last accepted voltage help confirm the readings are live. A failed or expired read is printed as unavailable. Mission Planner continues to use USB MAVLink through the existing COM proxy. The image uses the CLI-free dual USB bench profile.

## 3. Tests and rationale

| Arrange and act | Expected result and reason |
| --- | --- |
| Mock the v3 registers with `config=0x319F` and bus data `0x7E92` | The firmware queues exactly one complete status line at 1,000 ms. It shows the actual config word, `16.20 V`, and `4S (estimated)`. A hardcoded power-on word would hide a different sensor configuration. |
| Inject valid zero, conversion pending, and expired voltage | The text distinguishes `0.00 V` from an unfinished conversion and unavailable data. A failed measurement cannot appear to be a measured zero. |
| Set UART hardware busy, then leave a pending binary byte in the software ring, then provide a ring too small for the entire line | The probe defers until both parts of the UART are idle and the whole record fits. Earlier bytes are preserved and the probe retries without blocking UART TX. |
| Request config read while monitoring voltage, then fail a config transfer | A config read uses its own register and transaction sequence. It preserves the last accepted voltage and success count. |
| Split the INA219 line between reads and mix MSP and MAVLink frames into the same reads | The proxy logs and displays the complete INA219 record. Neither protocol client receives the ASCII bytes. |

[Probe tests](../../src/test/unit/aries_ina219_serial_probe_unittest.cc) · [Battery tests](../../src/test/unit/aries_ina219_battery_unittest.cc) · [Proxy tests](../../src/test/unit/aries_com_proxy_unittest.py)

## 4. Implementation rationale

The existing asynchronous ARIES I²C engine retains ownership of SDA/SCL, transfer deadlines, and errors. A due `I2C0/0x40` bus-voltage read takes priority before the optional config read. The config request is armed at probe startup and refreshed with each queued report. A report uses the last completed measurements without waiting for I²C or UART wire time. The serial code reuses the thin probe's UART0 hardware-idle and TX-ring admission checks. The host parser recognizes the bracketed record independently of protocol frames. The active source and bench options leave the existing motor timer, UART pin assignments and USB physical baud at their established values. [INA219 driver](../../src/platform/ARIES/ina219_aries.c) · [Thin probe](../../src/platform/ARIES/aries_probe.c) · [Host proxy](../../scripts/com_proxy.py)

The implementation references are the [TI datasheet](../../knowledgebase/datasheets/ina219.pdf), the [standalone v3 code](../../tempfiles/older%20files/phase_10/ina219_battery_monitor/ina219_battery_monitor.ino), and the existing I²C paths in the [VEGA SDK](../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c), [STM32](../../src/platform/STM32/bus_i2c_ll.c) and [ESP32](../../src/platform/ESP32/bus_i2c_esp32.c).

## 5. Build and bench verification

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 \
    ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 -j4
ARIES_EXPECT_M10_MAG=1 ARIES_EXPECT_M10_PROBE=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v
```

The [BIN](../../tempfiles/phase_10/betaflight_ARIESV3_ina219_serial_probe.bin) is 171,164 bytes with SHA-256 `7ebcf282966ee5278b58359214dcf4853481a88d661646323524808f255ef846`. The [ELF](../../tempfiles/phase_10/betaflight_ARIESV3_ina219_serial_probe.elf) is 305,564 bytes. The BIN is 34,768 bytes smaller than the previous 205,932-byte USB image. The compact CLI and the CLI-over-MSP handler are compiled out. The BIN also resides at `obj/main/betaflight_ARIESV3.bin` for comparison with the ELF.

The C++ suites for the INA219, thin probe, CLI regression and shared USB passed. The proxy passed 14 tests, including mixed UART chunks, and the ELF passed 12 checks. The Linker reported the existing RWX SRAM load-segment warning. [Build audit](../../tempfiles/phase_10/ina219_serial_probe_verification/build_audit.log) · [ELF invariants](../../tempfiles/phase_10/ina219_serial_probe_verification/elf_invariants.log)

The physical bench run is pending. Flash from the host. With props off, run the existing proxy as `python scripts/com_proxy.py COM10 --mavlink-port 5760 --quiet-hex` and connect Mission Planner over TCP to `127.0.0.1:5760`. Look for `[INA219 ...]` alongside the established `[HBHEX ...]` records. Compare the reported voltage with the meter, and verify `reads_ok` advances. A responding INA219 with the pack absent can read `0.00 V` and `cell count unknown`. A missing sample should show `voltage=unavailable` with its status.

## 6. Silicon audit results

| Check | Result |
| --- | --- |
| Branch | Audit-permitted isolated checkout, same source revision |
| ELF and BIN | Paired and byte verified |
| SRAM | 208,598 of 247,808 bytes, 39,210 bytes free |
| Execution origin | `0x00202000` |
| Compressed, M-extension and hardware FPU instructions | 0 each |
| Double-precision helpers | 0 |
| Trap vector | `0x00202140`, aligned to 64 bytes |
| Parameter group registry | 1,176 bytes |
| Upper SRAM bound | `_end=0x00234ee0` |
| Binary identity | 171,164 bytes match the ELF loadable image |

## 7. Decision scores and pending sign-off

| Decision | Score | Rationale |
| --- | ---: | --- |
| Report the actual v3 register fields in the thin probe | 10/10 | The same raw readings can be compared across standalone and Betaflight firmware. |
| Queue only complete records when UART0 is idle | 10/10 | Preserves binary framing and keeps UART wire time out of the scheduler visit. |
| Read config between due voltage reads | 9/10 | Adds one short transfer per report under ordinary operation without making battery voltage wait for the configuration status. |
| Retain shared USB telemetry and use the standard CLI-free bench profile | 10/10 | Both MSP and MAVLink remain available, with room for the probe and the standard MAVLink log handler. |

Physical logging must still confirm the v3 fields, pack voltage and Mission Planner heartbeat on the same USB cable.
