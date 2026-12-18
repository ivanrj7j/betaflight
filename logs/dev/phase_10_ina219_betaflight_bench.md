# Phase 10 bench follow-up — INA219 voltage in Betaflight

## 1. Traceability

2026-12-17. ARIESV3 / THEJAS32 at 100 MHz. The source checkout is `optimization/uart1-mavlink-raw-probe` at `6f2f8caa7`. Firmware was built and audited in an isolated checkout of that revision and the same implementation files on the audit-permitted `optimization/m10-gps-betaflight-test` branch. [Microcomponent 06_B](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md#microcomponent-06_b-analog-adc-architecture--safe-battery-telemetry-fallback-adc_ariesc-u9) · [Prior wiring and v3 evidence](../../knowledgebase/retrospective_logs/16_RETROSPECTIVE_INA219_BATTERY_BENCH.md)

## 2. Outcome

`ARIES_INA219_VBAT=1` selects external INA219 voltage for an ARIES bench image. Explicit I²C errors, malformed or pending conversions, and readings aged at least 250 ms clear the displayed voltage and detected cell count. CLI distinguishes these conditions from a completed `0.00 V` measurement. On a disarmed bench, a valid zero clears pack presence immediately. The onboard ADS1015 remains available for analog current and default builds. The production battery sensor decision is still open. [Gap 4](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#gap-4-analog-adc-telemetry-u9-external-adc-on-i2c2--0x10001000-vs-sdk-adch)

## 3. Test design and rationale

The INA219 tests drive the real ARIES sample state machine and Betaflight voltage/battery code with mocked I²C transactions. The CLI tests use the real parser and formatter with controlled sample snapshots. The ADS1015 and shared-bus regression suites drive the real ARIES `_REG8` driver against the host MMIO model. [INA219 battery tests](../../src/test/unit/aries_ina219_battery_unittest.cc) · [CLI tests](../../src/test/unit/aries_msp_cli_protocol_edge_unittest.cc) · [Phase 6 I²C tests](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc)

| Arrange and act | Assert | Failure prevented |
| --- | --- | --- |
| Start with no data and force an I²C error, with a nonzero analog stub available | No battery voltage, zero cells, and `BATTERY_NOT_PRESENT` | Phantom voltage from the unrelated ADC |
| Submit known big-endian register words and status bits | Valid zero, rounded `3.29 V`, `16.20 V`, and `26.00 V` | Byte swap, bad shift, and wrong units |
| Follow a valid reading with conversion pending, out-of-range, or `0xFFFF` | No new success count and zero published voltage | Register failure presented as live pack voltage |
| Occupy the bus or present a foreign completion | Retry when available and query only the saved sequence | A compass or barometer read becomes a battery sample |
| Advance to 249,999 µs and then 250,000 µs across tick wrap | Fresh before expiry, then stale with both voltages and cell count cleared | Old telemetry remains displayed after sensor loss |
| Abort a read after bytes were written to the RX buffer | No pack voltage from the aborted transfer, and subsequent valid zero recovers the reader | Partial or failed transactions appear successful |
| Change the analog scale and exercise the independent current meter | INA219 retains fixed scaling and normal meter ID, ADC still supplies current | Divider settings silently distort INA219 voltage |
| Feed valid zero after pack detection, disarmed and armed | Disarmed pack presence clears immediately, armed voltage takes the normal low-voltage alert path | Disarmed display trails a removed pack or a valid critical reading suppresses alerts |
| Schedule repeated updates and switch the voltage meter off | At most one read per 50 ms and cached readings hidden when the meter is disabled | Excess shared-bus traffic or stale telemetry after disable |
| Run `i2c_probe ina219` for live, zero, pending, failed, invalid, and stale states | Live output shows raw and voltage. Every unavailable state suppresses voltage. Bad arguments and disabled mode leave the sensor alone. | CLI confuses measured zero, missing data, and misconfiguration |

## 4. Implementation rationale

- The [INA219 state machine](../../src/platform/ARIES/ina219_aries.c) polls the existing ARIES I²C transaction API from the scheduler. It requests two bytes from `I2C0/0x40`, register `0x02`, checks `CNVR`, and uses `(raw >> 3) × 4 mV`. A transaction sequence identifies the owner on the shared I²C0 bus. The existing 400 kHz ceiling is within the sensor's fast-mode specification. The driver uses the continuous conversion configuration observed in the v3 probe. [INA219 datasheet](../../knowledgebase/datasheets/ina219.pdf) · [VEGA SDK](../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c) · [STM32](../../src/platform/STM32/bus_i2c_ll.c) · [ESP32](../../src/platform/ESP32/bus_i2c_esp32.c)
- The [voltage path](../../src/main/sensors/voltage.c) converts the sample to centivolts before filtering and serves the same data to pack voltage and meter ID 10. A valid sample primes the filter after recovery. The [battery state](../../src/main/sensors/battery.c) clears cached presence when the source becomes unavailable. Existing MSP commands and parameter group formats carry the result.
- The [CLI command](../../src/main/cli/cli.c) reports the scheduler's sample and age without launching a second transaction. Build flags restrict the opt-in to bench profiles and allow the CLI to be excluded independently. The ARIES architecture, linker, motor scheduling, SPI and UART configuration follow the existing target settings. [Build options](../../src/platform/ARIES/mk/ARIES.mk)

## 5. Verification and bench acceptance

`make TARGET=ARIESV3 ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=1 ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4` produced the [bench BIN](../../tempfiles/phase_10/betaflight_ARIESV3_ina219_bench.bin) and [ELF](../../tempfiles/phase_10/betaflight_ARIESV3_ina219_bench.elf). The bench BIN is also paired with the ELF in `obj/main/` for the audit. SHA-256 `03595b5d15e49afd0db68d616ea87ab62744873192860602ca80e8dadfab2c14`.

| Build configuration | BIN bytes | SRAM bytes | Headroom bytes | Build audit |
| --- | ---: | ---: | ---: | --- |
| INA219 and CLI | 186,352 | 219,930 | 27,878 | 10/10 |
| INA219, CLI disabled | 142,684 | 175,878 | 71,930 | 10/10 |
| ADS1015 control with CLI | 185,284 | 218,826 | 28,982 | 10/10 |

All images link the onboard ADC driver. ELF symbol and string checks show that INA219 state is linked in both enabled builds and that `i2c_probe` appears only in the CLI-enabled INA219 build. `ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v` passed 12/12. Both INA219 and control builds emit the same SRAM LOAD-segment RWX linker warning.

The [host suite summary](../../tempfiles/phase_10/ina219_verification/host_tests.log) records 63 passes. The command used was:

```sh
make -C src/test -j4 test_aries_ina219_battery_unittest \
    test_aries_adc_i2c_battery_unittest test_aries_phase6_i2c_sensors_unittest \
    test_battery_profile_unittest test_aries_msp_cli_full_protocol_unittest \
    test_aries_msp_cli_protocol_edge_unittest
```

Physical verification is pending. Flash the bench BIN from the host and use the known v3 voltage-only wiring on a disarmed bench with propellers removed. Via the Configurator CLI or host proxy, run `i2c_probe ina219` twice. `status=OK` with an advancing `reads_ok` and fresh `age_ms` confirms live reads. Compare `voltage_mV` and Configurator voltage with the external meter. With the sensor still responding and the pack absent, expect `status=OK` and `voltage_mV=0`. With the sensor unavailable, expect the CLI to report `voltage=unavailable` and the battery state and cell count to clear. Save the host capture under `tempfiles/phase_10/`.

## 6. Ten-point silicon audit for the CLI image

| Check | Result |
| --- | --- |
| Audit branch | `optimization/m10-gps-betaflight-test` in isolated checkout |
| ELF | Paired with staged BIN |
| SRAM footprint | 219,930 / 247,808 bytes |
| Entry | `0x00202000` |
| Compressed, M-extension, hardware FPU opcodes | 0 each |
| Double-precision helpers | 0 |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter group registry | 1,148 bytes |
| SRAM upper bound | `_end = 0x00237b20` |
| Binary identity | 186,352 bytes identical to ELF loadable image |

## 7. Decision scores and pending verification

| Decision | Score | Rationale |
| --- | ---: | --- |
| Validate positive and missing samples through Betaflight's meter path | 10/10 | Covers stale voltage, pack presence, alerts, and Configurator consistency. |
| Reuse the existing I²C engine and completion history | 10/10 | Bounds work per scheduler tick and isolates each device's transaction outcome. |
| Use cached CLI diagnostics | 10/10 | Reflects the same measurements as telemetry and avoids contention generated by the probe. |
| Use the v3 continuous measurement format for the first bench image | 8/10 | The standalone evidence supports the register format. Shared-bus behavior and pack accuracy still need the manual capture. |
