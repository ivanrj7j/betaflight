# M10 SKU12040 IST8310 compass: test-first plan

**Implementation status:** The user approved the red tests. The opt-in build now compiles IST8310 and excludes LIS3MDL; the normal build retains LIS3MDL. Host, ELF and ten-point silicon audits pass. The [dedicated verification log](phase_10_m10_ist8310_compass_bench.md) contains the source changes, metrics and remaining physical I2C checks. The red results below remain the historical TDD baseline.

**Date:** 2026-12-13. **Branch:** `optimization/m10-gps-betaflight-test`. **Scope:** Select the existing IST8310 compass driver in the temporary M10 GPS/Configurator build while retaining the LIS3MDL driver for the ordinary ARIES profile. This is an I2C compass bench test, not a flight navigation sign-off.

**Evidence:** [Holybro M10 SKU12040](https://holybro.com/products/m10-gps) identifies the standard 10-pin SKU12040 as the IST8310 variant. The [M10 pinout and GPS bench record](gnss_testing_m10_2026_12_12.md) put module SCL/SDA at pins 4/5 and ARIES external I2C0 at J10_12/J10_10. The [phase 10 GPS profile](phase_10_m10_gps_betaflight_bench.md) already proves UART2 GPS and Configurator output. [Phase 6 I2C/compass log](opt_phase_06_i2c_sensors_and_ads1015.md) explicitly marks attached compass hardware verification as pending. [Development guide](../../DEVELOPMENT_GUIDE.md) requires tests, user approval, implementation, then host/ELF and physical verification.

## Existing code boundary

The [ARIES target](../../src/platform/ARIES/target/ARIESV3/target.h) currently enables `USE_MAG_SINGLE_DRIVER` and `USE_MAG_LIS3MDL` on external `I2CDEV_0`. [ARIES.mk](../../src/platform/ARIES/mk/ARIES.mk) excludes `drivers/compass/compass_ist8310.c` from the firmware build. The source [IST8310 driver](../../src/main/drivers/compass/compass_ist8310.c) and its [existing unit suite](../../src/test/unit/compass_ist8310_unittest.cc) are present. They test `WHO_AM_I`, default I2C address, data conversion, and basic retry behavior; no user-flashed IST8310 I2C capture exists yet. The normal target suite expects LIS3MDL to remain selected.

## Test cases written before implementation

| Case | Arrange / act / assert | Hardware consequence if it fails |
| :--- | :--- | :--- |
| M10 profile selection in [target suite](../../src/test/unit/aries_m10_gps_bench_unittest.cc) | Compile with `ARIES_M10_GPS_BENCH=1`; assert `USE_MAG`, single-driver gate, `USE_MAG_IST8310`, no `USE_MAG_LIS3MDL`, and I2C0 PB6/PB7. | GPS coordinates work but the attached compass is never queried, or wrong bus/pins are selected. |
| Normal profile retention in [existing target suite](../../src/test/unit/aries_target_config_unittest.cc) | Compile without M10 opt-in; assert the existing LIS3MDL selection. | A temporary M10 test silently changes the normal/competition-oriented build. |
| Existing driver behavior in [IST8310 suite](../../src/test/unit/compass_ist8310_unittest.cc) | Mock I2C detection, error, address override, DRDY, sample decode and retry. | The driver links but cannot detect or read the chip reliably. |
| Built ELF driver selection in [ELF suite](../../src/test/unit/aries_elf_invariants_unittest.py) | With `ARIES_EXPECT_M10_MAG=1`, require `ist8310Detect` in the map and reject `lis3mdlDetect`; retain the usual 0-RVC/SRAM audits. | Header macros pass on host but the flashed image still omits IST8310 or includes the wrong detector. |

## Test-first baseline

`make -C src/test test_aries_m10_gps_bench_unittest` runs five cases: four pass and the new compass case fails because `USE_MAG_IST8310` is absent. `make -C src/test test_compass_ist8310_unittest` passes all ten existing driver cases. `ARIES_EXPECT_M10_PROBE=1 ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v` fails the new link case against the last GPS-only build because `ist8310Detect` is absent. No production implementation or new firmware build has been made in this step.

## Planned implementation after test approval

Select IST8310 only under `ARIES_M10_GPS_BENCH=1`, keep LIS3MDL as the default profile, and conditionally include the already present IST8310 source in ARIES firmware. Check the driver against the ARIES nonblocking I2C contract and manufacturer `WHO_AM_I`/address evidence without guessing a physical orientation. Run focused and default-profile tests, build the M10 probe image, enforce the 242 KB SRAM and zero-RVC audits, then let the user flash and report detection/heading from physical I2C0. Until orientation and calibration are measured, compass heading must not be treated as flight-usable.
