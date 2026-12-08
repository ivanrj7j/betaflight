# ARIESV3 regression tests for audit Batches 2 and 4

2026-12-08 · `optimization/nidar-v2-2-footprint-and-nav` · firmware baseline `15214a0fd`

The subsequent physical probe superseded the original `DRV-7` phase-deadline expectation below. The current fixture accepts ready phase status inside the total transaction budget and adds two tests for delayed I²C2 and ADC polling. The table and counts below record the original audit baseline. [Probe verdict and current test results](phase_10_i2c2_probe_regression_report.md)

## 1. Scope and status

The tests specify the fixed behavior for `DRV-1` through `DRV-8` and `TEL-1` through `TEL-8`. They run against the current production code using the existing host fixtures. The stock build profiles keep their current hardware and mission feature configuration. This is the test-first approval step for Phase 10 remediation. [Implementation guide](opt_phase_10_audit_batches_2_4_implementation_guide.md) · [Driver audit](phase_10_audit_batch_2_drivers_sensors_board_integration.md) · [Telemetry audit](phase_10_audit_batch_4_telemetry_configuration_logging.md) · [Repository TDD workflow](../../DEVELOPMENT_GUIDE.md#step-1-write-unit-test-cases-first-tests-as-living-documentation)

## 2. Test design and baseline observations

| Finding | Arrange and act | Fixed behavior asserted | Observed baseline |
| --- | --- | --- | --- |
| `DRV-1` | Publish positive ADS1015 voltage and current. NACK register reads and configuration writes in separate runs. Sustain the outage over the 32-bit tick wrap, call the actual meter refresh functions, then reconnect. | The voltage display filter stops receiving duplicate input. Current mAh stays unchanged while invalid, and both readings recover without backfilling consumption. A valid zero remains covered by the existing conversion test. | Voltage filtering continued to change and mAh increased during the simulated outage. [ADC fixture](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L629) |
| `DRV-2` | Produce good BMP388 and LIS3MDL data. Inject a BMP388 data-read NACK and a failed forced-conversion write. Give the compass a read NACK and complete a successful transaction for a different client on I²C0 before the compass task resumes. | BMP388 pressure and freshness stay at the previous measurement until a successful new one. LIS3MDL does not raise its fresh-data flag for the failed request and publishes the changed vector after recovery. | BMP388 updated its measurement timestamp for both failures. LIS3MDL raised its fresh-data flag after the other client finished. [Barometer fixture](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L722) · [Compass fixture](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L808) |
| `DRV-3` | Hold SPI0 RX-complete low for the checked register read, write, and transfer helpers. In a second read, allow the register byte and first data byte through, then remove RX-complete at the second payload byte. | Helpers return failure, the stored error is observable, CS goes idle, and unwritten buffer bytes stay intact. A subsequent valid register read succeeds and clears the error. | Checked helpers returned success after the timeout. [SPI fixture](../../src/test/unit/aries_spi_hw_unittest.cc#L938) |
| `DRV-4` | Give two motor slots the same resolved pin using explicit tags and an override/default collision. Separately assign a pin owned by an LED and held high. | Initialization rejects the entire conflicting mapping. GPIO direction, ownership, unrelated resources, the LED's high state, and Timer 1 IRQ state are preserved. Existing sparse and distinct-remap cases remain controls. | Both duplicate mappings initialized, and the occupied pin was claimed and driven low. [PWM fixture](../../src/test/unit/aries_pwm_motor_unittest.cc#L1370) |
| `DRV-5` | With UART0 open and RX pending, change baud and mode through the serial vtable. Observe the MMIO fences while DLAB is set. | UART0 IRQ is masked while its data and enable registers address the divisor. Timer 1 remains enabled at those boundaries, the divisor is correct, and mode changes restore the intended RX IRQ state. | UART0 remained unmasked at four observed divisor fences. [UART fixture](../../src/test/unit/aries_uart_rx_unittest.cc#L1332) |
| `DRV-6` | Register two Bank 1 clients and an independent Bank 0 client. Dispatch each bank IRQ, then disable the first Bank 1 client and register the second. | A bank IRQ invokes only the admitted client, and Bank 0 delivery and Bank 1 replacement continue to work. The test specifies the single-client policy described in the guide. | Both Bank 1 callbacks received one IRQ. [EXTI fixture](../../src/test/unit/aries_exti_unittest.cc#L699) |
| `DRV-7` | Hold STOP-ready until one tick before, at, or after the phase deadline across clock wrap. In a separate read, advance through ready phases inside their phase budgets until the full transaction expires. | Ready before deadline succeeds. Ready at or after the applicable deadline aborts once and does not extend the total timeout. The next transaction succeeds. | Late STOP-ready was accepted under both phase and total deadlines. [I²C deadline fixture](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L494) |
| `DRV-8` | Reprobe a populated SPI3 catalog. Charge 240 simulated µs per SPI transfer and invoke the real logger task across clock wrap. | Dispatch yields within one 1 kHz flight-loop interval, leaves work pending, and eventually recovers the catalog. This measures a simulated scheduling budget. | One dispatch used 2,400 simulated µs and completed the entire probe. [Scheduler and logger fixture](../../src/test/unit/aries_phase10_integration_unittest.cc#L436) |
| `TEL-1` | Apply the existing arming sequence before probe completion and while the previous session's commit is pending. Separately disarm before probe completion and request the list on JEDEC failure and on healthy empty media. | At most one log opens per still-armed cycle, after readiness or previous close. Disarm clears the pending work. Successful recording creates a non-empty committed log. A failed probe produces one storage warning and a healthy empty list produces the normal empty entry. | Neither delayed arming case produced a new log, and failed media had no separate warning. The disarm-before-ready control passed. [Logger lifecycle fixture](../../src/test/unit/aries_phase10_integration_unittest.cc#L455) |
| `TEL-2` | Commit a known log. Fail the next program after part of a page changes, or corrupt the post-program readback. Restore transport while retaining logger state and try a distinct payload. | No subsequent program overlaps the range of uncertain bytes. A safely admitted session succeeds, or storage reports it cannot admit. A reboot recovers the earlier ID and exact payload. | The next session reused the same address and failed in both fault modes. The earlier committed bytes survived. [NOR fixture](../../src/test/unit/aries_phase10_logger_unittest.cc#L757) |
| `TEL-3` | Erase the first sector containing a known log, then arm or drop the next status response. In a separate reboot case, provide a blank prefix followed by programmed residue. | Altered bytes are unavailable through the old catalog. No new erase follows interruption while armed. Boot does not admit a writer on uncertain media, and protected bytes stay intact. | Both interruptions left a readable catalog entry for erased media. Reboot reported the blank prefix as ready for a new writer. [Erase fixture](../../src/test/unit/aries_phase10_logger_unittest.cc#L816) |
| `TEL-4` | Upload terminal RTL after a valid waypoint, RTL alone, and fence geometry. Start each mission case with a saved plan. | Capabilities lacking an executor report unsupported. No waypoint prefix or empty replacement is saved and no fence is advertised as stored. Existing waypoint upload remains a positive control. | Both RTL requests committed and acknowledged success. Fence upload also acknowledged success and was advertised in the catalog. [RTL fixture](../../src/test/unit/telemetry_mavlink_mission_unittest.cc#L308) · [Fence fixture](../../src/test/unit/mavlink_mission_unittest.cc#L157) |
| `TEL-5` | Stage a valid two-item upload, activate autopilot before the final item, then retry with mode off. | The final item is denied while in autopilot. The saved PG and executor state are unchanged, no save occurs, and a later valid retry saves once. | The last item replaced the active plan and saved it. [Mission commit fixture](../../src/test/unit/telemetry_mavlink_mission_unittest.cc#L340) |
| `TEL-6` | Split checksum-valid frames with `$` in the payload. Separately abandon valid prefixes over a one-second idle gap that crosses tick rollover, then send a complete API handshake. Run both scenarios for MSP v1, native v2 and v2-over-v1. | Each healthy split and each post-idle request generates exactly one wire reply. No CLI entry or reboot occurs. | All healthy split frames passed. The incomplete frames swallowed the next request in all three encodings. [MSP fixture](../../src/test/unit/aries_cli_entry_unittest.cc#L239) |
| `TEL-7` | Edit one RX PG in a real retained EEPROM image to remove the record or change its schema version. Recompute and assert the real image CRC. Restore defaults in RAM and run the boot decision. Control images have an invalid CRC or a valid CRC with the wrong board ID. | An isolated PG mismatch defaults that group and retains the compatible craft name and PID value. Bad CRC and wrong-board images still reset. | A single missing or mismatched group reset compatible settings. Both invalid-image controls still reset. [Retained EEPROM fixture](../../src/test/unit/aries_phase8_mavlink_boot_unittest.cc#L297) |
| `TEL-8` | Record two logs and download a 9,000-byte log and a 900-byte range under MAVLink TX backpressure. Request several forward, backward and overlapping offsets after the sequential transfer. | Both sequential reads stay within a linear SPI transaction bound. Payload bytes and offsets are exact, with one EOF marker for the full exact-90-byte-multiple download. | The 9,000-byte download used 2,063 transfers against a 400-transfer bound. Payload, offsets, seeks, and EOF were correct. [Wire download fixture](../../src/test/unit/aries_phase10_integration_unittest.cc#L574) |

## 3. Host fixture boundaries

- The host-only MMIO observer instruments the existing fences in the UART RX and SPI hardware suites. It exposes the divisor alias window and allows a scripted mid-payload SPI fault without changing firmware sources. [Observer](../../src/test/unit/aries_host_mmio_observer.h) · [Host MMIO backing](../../src/test/unit/aries_host_mmio.c) · [Test build](../../src/test/Makefile)
- The Phase 10 fault tests use production logger, scheduler and MAVLink modules. Flash outcomes and transfer duration are supplied by host NOR models. Arming-edge admission is represented by the existing flag, `ariesLoggerSetArmed()` and `ariesLoggerStartLog()` sequence. Actual arming and disarming, committed SPI3 record/download, and worst-case dispatch jitter remain bench checks.
- The mission tests enable the mission module in the host fixture. Their ACK and PG assertions reflect the executor capability current in the audit. Tests for active hardware selection, navigation execution, and control behavior require confirmed equipment and configuration. [Hardware gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)

## 4. Baseline verification

The 19 host targets compiled and ran 375 C++ cases. **351 passed and 24 failed at the intended baseline regressions.** There are 23 new cases and four updated cases. Three added controls passed. The 32 existing Python transport and proxy tests also passed. The expected test-first `make` exit is nonzero until remediation. After the fixes the same run should exit zero.

```sh
aries_audit_objects=$(mktemp -d /tmp/aries-audit-tests.XXXXXX)
make -C src/test -k -j8 OBJECT_DIR="$aries_audit_objects" USE_COVERAGE= \
  CXX='g++ -D_Static_assert=static_assert' \
  test_aries_phase6_i2c_sensors_unittest test_aries_imu_pipeline_integration_unittest \
  test_aries_spi_hw_unittest test_aries_io_unittest test_aries_pwm_motor_unittest \
  test_aries_exti_unittest test_aries_uart_hw_unittest test_aries_uart_rx_unittest \
  test_aries_uart_tx_drain_unittest test_aries_preflight_uart_msp_unittest \
  test_aries_phase10_logger_unittest test_aries_phase10_integration_unittest \
  test_aries_cli_entry_unittest test_aries_msp_handshake_unittest \
  test_aries_pg_eeprom_migration_unittest test_aries_phase8_mavlink_boot_unittest \
  test_aries_phase8_mavlink_unittest test_telemetry_mavlink_mission_unittest \
  test_mavlink_mission_unittest
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest \
  src.test.unit.aries_phase8_bench_unittest src.test.unit.aries_com_proxy_unittest -v
```

## 5. Silicon checkpoint

| Invariant | Test-first evidence |
| --- | --- |
| Branch | Permitted optimization branch at `15214a0fd`. |
| RVC and ISA | Inherited Phase 10 verification of zero compressed, M-extension, and hardware FPU instructions. |
| Image origin | Prior release links at `0x00202000`. |
| Occupied SRAM | Prior checked limit is `247,808 B`. |
| ELF/BIN consistency | Verified by prior paired artifact checks. |
| PG storage | Retained configuration procedure exercised with the ARIES boot fixture. |
| Loop cadence | Tested 1 kHz budget in the scheduler model. On-target measurement remains open. |
| Interrupt masking | Live UART0 masked-window behavior asserted under host MMIO. |
| Motor and peripheral wiring | Pin ownership, Timer 1 resources, SPI0 and I²C failures checked in fixtures. Physical equipment remains a separate verification step. |
| Hardware feedback | Existing Phase 10 captures only. This package builds host test binaries. |

[Prior release checks](opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-audit-batch-1--batch-3-remediation-sign-off)

## 6. Retrospective scores

| Coverage decision | Score | Basis |
| --- | --- | --- |
| Driver faults through consumers | 9/10 | Asserts meter integration, sample freshness flags and timestamps, bus release, GPIO ownership, and live IRQ state. Physical sensor timing and UART behavior remain open. |
| NOR and protocol recovery | 9/10 | Checks bytes, catalog state, failed writes and erases, arm/disarm ordering, mission commit protection, and framed replies. NOR hardware recovery still needs bench confirmation. |
| Timing and throughput | 8/10 | Uses wrap-safe simulated timing and exact SPI operation counts. The physical service budget must be measured. |
| Compatibility controls | 9/10 | Tests healthy split frames, payload and EOF semantics, valid operations after faults, disarm cancellation, and invalid-image defaults alongside each regression. |
