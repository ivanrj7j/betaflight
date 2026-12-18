# Phase 10 bench follow-up — INA219 and IST8310 shared I2C0

## 1. Traceability and observed failure

18 December 2026. ARIESV3 on THEJAS32 at 100 MHz. Branch `optimization/m10-gps-betaflight-test`, base revision `802101944`. This plan covers Step 1 of the [TDD guide](../../DEVELOPMENT_GUIDE.md#step-1-write-unit-test-cases-first-tests-as-living-documentation), following the [sensor, receiver and scheduler micro-plan](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md) and the [Phase 10 bench integration](phase_10_ina219_betaflight_bench.md). Production battery sensor selection remains open under [Gap 4](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#gap-4-analog-adc-telemetry-u9-external-adc-on-i2c2--0x10001000-vs-sdk-adch).

The fixed image passed host and build verification, and the user reported that the combined hardware bench passed. [Verification log](phase_10_ina219_shared_i2c0.md#6-silicon-build-audit-and-bench-acceptance)

| Evidence | Observation |
| --- | --- |
| [Betaflight COM10 capture](../../tempfiles/com10_20261218_193855_proxy.log) | Across two observed boot sessions, INA219 stayed at `reads_ok=1` with `status=STALE`. Observed sample ages include 354 ms after restart and 492,091 ms before restart. The 76 checksum-valid `MSP_BATTERY_STATE` replies all reported zero voltage and zero cells. The 55 checksum-valid `MSP_STATUS_EX` replies carried mask `0x000C` (MAG and GPS). |
| [Receiver traffic in the same capture](../../tempfiles/com10_20261218_193855_proxy.log#L3723) | 31 checksum-valid `MSP_RC` replies carried 11 distinct channel snapshots. CH3 ranged from 1,097 to 2,012 µs and CH4 from 997 to 1,210 µs. UART1 receiver data reached Configurator while battery readings were stale. This window has no `MSP_RAW_IMU` replies to establish ongoing compass sample updates. |
| [Standalone INA219 capture](../../tempfiles/com10_20261218_194019_proxy.log#L7) | The immediately subsequent standalone run read config `0x399F` and live bus voltages including 13.88 V, 23.90 V and 15.90 V. |

The shared bus has a software busy flag that clears when the driver is polled. The compass task polls the bus and can start another IST8310 transfer in the same visit. A due INA219 read goes directly to `i2cReadBuffer()`, which rejects a busy bus before polling it. The INA219 may therefore miss every opportunity to start a read, even when a compass transfer is ready to retire. After 250 ms without a valid sample, the INA219 reports `STALE` and the battery path clears voltage and pack presence. [Evaluation 23](../../knowledgebase/codebase_evaluations/23_EVAL_INA219_SHARED_I2C0_STARVATION.md) · [I2C driver](../../src/platform/ARIES/bus_i2c_aries.c#L578) · [Compass scheduling](../../src/main/sensors/compass.c#L596) · [INA219 update](../../src/platform/ARIES/ina219_aries.c#L64)

`MSP_BATTERY_CONFIG` reported `0x01` because the bench profile uses the existing `VOLTAGE_METER_ADC` setting. With `ARIES_INA219_VBAT=1`, that setting runs `ariesIna219Update()` and routes VBAT through the INA219 cache. The field identifies the Betaflight configuration path, while the build selects the device behind it. Keep `0x01` as the expected Configurator value during verification. The `i2c0Err` plateau at 8 from uptime 18,996 to 35,757 ms is consistent with the starvation symptom. It cannot identify earlier I2C failures, so capture the counter again during the fixed-image run. [MSP payload](../../tempfiles/com10_20261218_193855_proxy.log#L1554) · [Task dispatch](../../src/main/fc/tasks.c#L177) · [VBAT routing](../../src/main/sensors/voltage.c#L214)

## 2. Host tests before implementation

The [existing battery fixture](../../src/test/unit/aries_ina219_battery_unittest.cc) runs the real INA219, voltage and battery code with a modeled I2C0. Track read **attempts** separately from accepted requests, and record the poll and request counts before each act. The mock keeps the compass transaction busy until polled, with configurable polls before completion. Use the ARIES MMIO fixture for the transport contract and timeout behavior.

| Case | Arrange and act | Assert and regression caught |
| --- | --- | --- |
| Retire a completed compass transfer | Start with a valid 16.20 V, four-cell sample. At the next 50,000 µs voltage deadline, leave a completed compass transfer marked busy. Call `ariesIna219Update()`, complete its read with raw `0x7E92`, and refresh the battery meter. | The update polls before issuing exactly one INA219 request for address `0x40`, register `0x02`, and two bytes. Its own sequence publishes the next sample, raises `reads` by one, and keeps 16.20 V and `BATTERY_OK`. The current RED test demonstrates the missing poll. |
| Defer while the compass still owns I2C0 | Make the first poll leave the sibling transaction in flight and the next poll release it. Call the update on two successive scheduler visits with voltage due. | The first visit returns with zero INA219 read attempts and no sample or deadline change. The second starts exactly one read. A busy controller cannot cause an overwrite, repeated submission in the same visit, or a missed 50 ms window. |
| Keep both devices progressing | In the real-driver MMIO fixture, interleave asynchronous compass transfers on I2C0 with due INA219 work over several voltage periods. Give the compass the first submission, let INA219 poll before the compass's next visit, and repeat after a sibling timeout. Record each submitter's sequence and completion. | Each client completes across consecutive periods. The sibling's successful payload or failed completion cannot increment the INA219 success count. During recovery, the next valid battery read restores fresh voltage. The timeout remains bounded by the existing transport and the busy-reject contract still holds for unpolled callers. |
| Preserve cadence and probe priority | Check 49,999 µs and 50,000 µs since the last accepted voltage request. At the deadline, request probe config while the compass holds I2C0. Release the bus and allow both requests to complete. | A due voltage read takes priority. Config register `0x00` is read between voltage samples, survives deferral, and leaves voltage and its success count intact. The existing 249,999/250,000 µs stale and timer-wrap cases protect the validity boundary. |

## 3. Candidate fix after approval

In [`ariesIna219Update()`](../../src/platform/ARIES/ina219_aries.c#L64), poll the bus with `i2cBusy(I2CDEV_0, NULL)` once a new voltage or config read is due. Return when the bus remains busy. Otherwise submit the due read in the same scheduler visit. An existing INA219 transaction continues through `ariesI2cQuerySeq()`, and the next voltage deadline advances only on successful submission. This uses the controller's existing bounded poll and transfer deadlines. The expected change is confined to the new-transfer path in the INA219 client. [VEGA SDK](../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c) · [STM32 I2C](../../src/platform/STM32/bus_i2c_ll.c#L586) · [ESP32 I2C](../../src/platform/ESP32/bus_i2c_esp32.c#L435)

## 4. Expected and actual results

| Run | Expected before the fix | Observed |
| --- | --- | --- |
| `make -C src/test test_aries_ina219_battery_unittest` | The new shared-bus regression fails. Standalone battery behavior passes. | 12 pass, 1 fail. `bus.polls=0`, `bus.rx=nullptr`, and the successful read count stays at 60 where it should reach 61. |
| `make -C src/test -j4 test_aries_phase6_i2c_sensors_unittest test_compass_ist8310_unittest test_aries_rx_crsf_unittest test_aries_rx_no_gyro_scheduler_unittest` | Existing bus, compass and receiver behavior passes. | 69 pass (14 I2C, 10 IST8310, 41 CRSF, 4 scheduler). |

After approval, strengthen the RED assertions, then take the INA219 suite to GREEN. Repeat the four neighboring suites and run the INA219 probe, battery/MSP and ADS1015 control suites. Build the same combined bench profile with the INA219 and M10 options and thin probe enabled. Stage the paired BIN and ELF under `tempfiles/phase_10/` and stage the audit BIN in `obj/main/`. Record sizes, headroom, origin, build stamp and hash for the manual host flash. [Prior combined profile](phase_10_ina219_serial_probe.md#5-build-and-bench-verification)

For physical acceptance, capture at least 60 seconds on COM10 with INA219, IST8310 and ER8 active on the disarmed, propellers-off bench. In the same window confirm that `reads_ok` continues to rise with `status=OK` and age under 250 ms. Compare Configurator voltage with the bench meter and check that `MSP_BATTERY_STATE` and VBAT meter ID 10 agree after protocol rounding. Verify that the magnetic XYZ fields in `MSP_RAW_IMU` and the channels in `MSP_RC` respond to deliberate compass and transmitter inputs. Repeat on a warm reboot to catch the one-read startup pattern. Record I2C and UART errors relative to startup, and inspect persistent errors or stale readings before closing the phase.

## 5. Silicon audit status

The fixed image passed all 10 build audits and 12 ELF checks. The user subsequently reported the combined hardware bench pass. [Build and bench results](phase_10_ina219_shared_i2c0.md#6-silicon-build-audit-and-bench-acceptance)

## 6. Review scores

| Decision | Score | Rationale |
| --- | ---: | --- |
| Compare standalone and Betaflight captures and inspect the shared bus path | 9/10 | The standalone voltage and repeated Betaflight staleness support the client poll diagnosis. Live readings on the fixed image will verify the remedy. |
| Keep the test focused on request admission and ownership | 9/10 | The current test reproduces starvation. Per-visit poll and attempt counts will distinguish a real deferral from repeatedly firing rejected requests. |
| Verify RC, compass samples and VBAT together on COM10 | 9/10 | The existing capture verified receiver movement and sensor detection. Deliberate input and raw samples are needed to verify that both I2C clients and the receiver keep working together. |
