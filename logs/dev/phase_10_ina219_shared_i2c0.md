# Phase 10 bench follow-up — INA219 and IST8310 shared I2C0 verification

## 1. Traceability

18 December 2026. ARIESV3 / THEJAS32 at 100 MHz. Branch `optimization/m10-gps-betaflight-test`, base revision `802101944` with the working-tree fix. [Approved test plan](phase_10_ina219_shared_i2c0_test_plan.md) · [Evaluation 23](../../knowledgebase/codebase_evaluations/23_EVAL_INA219_SHARED_I2C0_STARVATION.md) · [Sensor and receiver micro-plan](../../PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md)

## 2. Fault and scope

The INA219 previously called `i2cReadBuffer()` directly for due voltage and config reads. When the IST8310 left I2C0 busy, the INA219's submission failed before the shared controller could advance. The baseline COM10 capture showed one good INA219 sample followed by stale battery data while receiver channels continued to update. The combined bench build now advances the shared bus before attempting a new battery read. The user reported successful bench operation with the INA219 battery monitor, IST8310 compass, and ER8 receiver on `combined_fixed.bin`. [Baseline capture](../../tempfiles/com10_20261218_193855_proxy.log)

## 3. Regression tests

| Arrange and act | Assert |
| --- | --- |
| Settle the battery at 16.20 V and leave an IST8310 transfer marked busy with completion ready. Run the due INA219 update and publish the completed read. | The new visit polls once and submits once. Only that request's sequence refreshes the sample and retains four-cell `BATTERY_OK`. |
| Leave the sibling transfer in flight for one more poll, then let it complete on the next visit. | The first visit makes zero submission attempts and preserves the old timestamp. The next visit starts the due read without another 50 ms delay. |
| Request diagnostic config at the 50 ms voltage deadline with a busy bus. Introduce a second sibling transfer before the deferred config read. | Voltage takes priority, the config request survives both deferrals, and completing it preserves the voltage sample and its timestamp. The cadence test also checks that no new admission poll runs before 50 ms when no request is due. |
| Use the real ARIES I2C driver and INA219 client against a two-device MMIO model. Interleave four compass/INA219 cycles, with one compass timeout. | Both clients complete on their own sequences. The timeout belongs to the compass, increments the controller error count once, and leaves the next INA219 voltage and the following compass transfer usable. |

[INA219 battery tests](../../src/test/unit/aries_ina219_battery_unittest.cc) · [ARIES MMIO bus tests](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc)

## 4. Implementation

[`ariesIna219Update()`](../../src/platform/ARIES/ina219_aries.c#L83) calls `i2cBusy(I2CDEV_0, NULL)` only when it has a new request due. That call advances the existing bounded I2C state machine. A still-busy controller defers the submission until another scheduler visit, while a completed transaction allows the new request to start in the same visit. The existing sequence query handles reads already in progress. This uses the existing ARIES controller, scheduler, bench profile, and thin-probe diagnostics. Betaflight's ADC voltage setting continues to route to the INA219 on the opt-in profile. [VEGA SDK](../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c) · [STM32](../../src/platform/STM32/bus_i2c_ll.c#L586) · [ESP32](../../src/platform/ESP32/bus_i2c_esp32.c#L435)

## 5. Host tests and build

Before the fix, the INA219 suite returned 12 pass and 3 fail. The new MMIO test failed with both sequence IDs still equal to 2, and the other 14 bus tests passed. After the fix, 126 targeted C++ cases passed across the battery, I2C, IST8310, receiver, scheduler, MSP and probe suites. A broader run of all ARIES C++ suites and the upstream scheduler suite passed 793 cases across 56 targets. The Python proxy and build-audit suites passed 20 checks. [Host test summary](../../tempfiles/phase_10/ina219_shared_i2c0_verification/host_tests.log)

```sh
make -C src/test -j4 test_aries_ina219_battery_unittest test_aries_phase6_i2c_sensors_unittest \
    test_compass_ist8310_unittest test_aries_rx_crsf_unittest test_aries_rx_no_gyro_scheduler_unittest \
    test_aries_adc_i2c_battery_unittest test_aries_msp_cli_full_protocol_unittest \
    test_aries_msp_cli_protocol_edge_unittest test_aries_ina219_serial_probe_unittest test_battery_profile_unittest
python3 -m unittest src/test/unit/aries_com_proxy_unittest.py src/test/unit/aries_build_verify_script_unittest.py -v
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 \
    ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 -j4
bash src/test/unit/aries/build_verify.sh
ARIES_EXPECT_M10_MAG=1 ARIES_EXPECT_M10_PROBE=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v
```

Build stamp `Dec 18 2026 20:00:10`. The staged [combined_fixed.bin](../../tempfiles/phase_10/combined_fixed.bin) is 171,156 bytes with SHA-256 `fbd74068af6483492162bf60792511d3c7fa0681f69525febd29a7dc32fc50e6`. The paired [combined_fixed.elf](../../tempfiles/phase_10/combined_fixed.elf) is 305,556 bytes. The build emitted the usual SRAM LOAD-segment RWX warning. [Build audit](../../tempfiles/phase_10/ina219_shared_i2c0_verification/build_audit.log) · [ELF checks](../../tempfiles/phase_10/ina219_shared_i2c0_verification/elf_invariants.log)

## 6. Silicon build audit and bench acceptance

| Check | Result |
| --- | --- |
| Branch | `optimization/m10-gps-betaflight-test` |
| ELF | Paired with staged BIN |
| SRAM footprint | 208,598 of 247,808 bytes, with 39,210 bytes free |
| Entry point | `0x00202000` |
| RVC, M-extension and FPU opcodes | Zero each |
| Double-precision helpers | Zero |
| Trap vector | `0x00202140`, 64-byte aligned |
| Parameter group registry | 1,176 bytes |
| SRAM upper bound | `_end=0x00234ee0` |
| Binary identity | All 171,156 bytes match the ELF loadable image |

The build audit passed 10/10 and the ELF invariant suite passed 12/12. On 18 December 2026, the user confirmed the combined hardware bench passed with [combined_fixed.bin](../../tempfiles/phase_10/combined_fixed.bin). The confirmation comes from the user's report. The repository contains the baseline COM10 capture and the fixed-image host and build logs. The fixed-image capture, sample counts, voltage comparison, soak duration, and warm-restart results have no archived measurements. The planned checks remain available for reproducing the bench run. [Acceptance plan](phase_10_ina219_shared_i2c0_test_plan.md#4-expected-and-actual-results)

## 7. Decision review

| Decision | Score | Rationale |
| --- | ---: | --- |
| Poll only when INA219 has a new request due | 10/10 | Fixes admission at the affected client and retains the transport's existing deadline and per-transfer ownership. |
| Reproduce the handoff in the client fixture and real-driver MMIO suite | 9/10 | Separates submission order from transport behavior and proves that a sibling timeout cannot become an INA219 error. The MMIO model cannot establish electrical or scheduling behavior on the physical board. |
| Use the paired combined thin-probe build for COM10 | 9/10 | Retains live voltage, compass, and receiver checks in the failing configuration with no increase in the audited SRAM budget relative to the prior thin-probe reference build. |
