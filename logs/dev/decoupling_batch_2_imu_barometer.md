# Hardware Decoupling — Batch 2 Verification Log (IMU & Barometer)

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (`master` untouched)
- **Base Commit:** `8e3e9a51d` (Batch 1 bare-board capture note)
- **Batch 2 Commits:** `421ba783f`, `bce1bf79f`, `03f6dab25`, `7e88e6846`, `9406053e7`
- **Scope:** Batch 2 only (`ARIES_IMU`, `ARIES_BARO`, `accgyro_spi_icm426xx.c`, `gyro_init.c`, `bus_spi_aries.c`, `barometer_bmp388.c`, `device_registry.mk`, `ARIESV3/target.h`, `scripts/build_aries.py`). `exti_aries.c` Erratum 6 guardrail, Batches 3–4 production code, and Batch 5 remain untouched.

---

## 1. High-Level Executive Overview & Silicon Context

Batch 2 adds declarative IMU (`none`, `icm42688p`) and barometer (`none`, `bmp388`) slot selection to `src/platform/ARIES/mk/device_registry.mk` and `scripts/build_aries.py` (`--imu`, `--baro`), while resolving all software-fixable Batch 2 audit findings (`HD2-02`, `HD2-04` SPI divider, `HD2-05`, `HD2-07`) in separate `git revert`-able `BEHAVIOR_FIX(<ID>)` commits.

Triple-reference consultation completed prior to implementation:
- VEGA SDK: `lib/vega-sdk/vega-sdk/bsp/include/{spi.h,gpio.h,interrupt.h}` and `lib/vega-sdk/vega-sdk/bsp/drivers/spi/spi.c` (`SPI_BAUD_CFD_4..2048` = `0..9`).
- STM32 reference: `src/platform/STM32/exti.c`.
- ESP32 reference: `src/platform/ESP32/{bus_spi_esp32.c,exti_esp32.c}`.

Silicon invariants preserved:
- `DIV_8` (`12.5 MHz`) remains the hard SPI ceiling (Ground Truth #7; `DIV_4` / `25 MHz` forbidden).
- `exti_aries.c` retains its 1-active-pin-per-bank guardrail (Erratum 6 / Audit TD-12: THEJAS32 lacks per-pin HW pending status registers on Bank 0 and Bank 1).
- RV32I-only (`0` RVC, `0` M-ext, `0` HW-FP, `0` double-float), `0x00202000` SRAM origin, `eepromData = 8,192 B`, `_stack_size = 0x2000`.

---

## 2. Unit Test Design Rationales

- **IMU contract (`aries_batch2_imu_contract_unittest.cc`, `7/8 PASS` at Batch 2; later `8/8 PASS` once Erratum 6 guardrail test inverted):** Exercises real `bus_spi_aries.c`, `bus_spi.c`, `accgyro_spi_icm426xx.c`, `gyro_sync.c`, and `exti_aries.c` together via MMIO fence hooks. Verifies `gyro_sync.c` full switch matrix (`HD2-03`), all 6 ICM426xx WHO_AM_I IDs, 16g/32g accelerometer scales, `HD2-02` soft-reset/init failure handling, and `HD2-04` `<= 1 MHz` probe divider (`781.25 kHz`). The Bank-0 single-pin test was originally kept RED to flag THEJAS32 Erratum 6, then inverted to `Hd2_04_Bank0ExtiEnforcesSingleActivePin_PerErratum6` to actively enforce the 1-pin-per-bank guardrail.
- **Barometer contract (`aries_batch2_baro_contract_unittest.cc`, `8/8 PASS`):** Exercises real `bus_i2c_aries.c`, `bus_i2c_busdev.c`, `exti_aries.c`, and `barometer_bmp388.c`. Covers BMP388/BMP390 `16+5` split trim reads and `36,939 µs` delay, `HD2-05` stale static `bmp388_chip_id`, trim burst #1/#2 NACKs, `OSR_REG` (`0x1C`) NACK, async `PWR_CTRL_REG` (`0x1B`) NACK via `busBusy(..., &busError)`, `HD2-06` runtime NACK hold, `HD2-07` absent BMP388 with `eocTag` leaving `PA2` `OWNER_FREE` with zero ISR I²C activity, and all 4 curated Batch 2 replay files.
- **Registry & CLI (`aries_batch1_decoupling_unittest.py` `7/7`, `aries_batch1_build_gate_unittest.py` `4/4`):** Verify `build_aries.py --list` / `--dry-run --imu none --baro none` and existing Batch 1 gates stay green.
- **Neighboring regressions:** `aries_spi_hw_unittest` (`32/32`), `aries_imu_pipeline_integration_unittest` (`6/6`), `baro_bmp388_unittest` (`2/2`), `aries_phase6_i2c_sensors_unittest` (`18/18`).

---

## 3. Code Implementation Rationales (Separate Revertable Commits)

| Commit | Kind | Files | Rationale |
| :--- | :--- | :--- | :--- |
| `421ba783f` | Pure refactor | `src/platform/ARIES/mk/device_registry.mk`, `src/platform/ARIES/target/ARIESV3/target.h`, `scripts/build_aries.py` | Adds declarative `ARIES_IMU` (`none`, `icm42688p`) and `ARIES_BARO` (`none`, `bmp388`) registry rows with fail-fast allowlists, single-driver filtering, legacy `ARIESV3/target.h` defaults, and `--imu`/`--baro` CLI flags. |
| `bce1bf79f` | `BEHAVIOR_FIX(HD2-02)` | `src/main/drivers/accgyro/accgyro_spi_icm426xx.c`, `src/main/sensors/gyro_init.c` | `icm426xxSoftReset()` returns `bool` checking bank-select and reset writes; `icm426xxSpiDetect()` fails on reset or `PWR_MGMT0` write failure (eliminating unchecked `spiWriteReg` from the linked ELF); `gyroInit()` drops any gyro with `bus->transferFailed` latched and clears `SENSOR_GYRO` if none remain. |
| `03f6dab25` | `BEHAVIOR_FIX(HD2-04)` | `src/platform/ARIES/bus_spi_aries.c` | Adds VEGA SDK `THEJAS32_SPI_BAUD_DIV_128..2048` (`5..9`) so `spiCalculateDivider(1000000)` returns `DIV_128` (`781.25 kHz <= 1 MHz`) while preserving the `12.5 MHz` (`DIV_8`) ceiling. Leaves `exti_aries.c` Erratum 6 1-pin-per-bank guardrail untouched. |
| `7e88e6846` | `BEHAVIOR_FIX(HD2-05)` | `src/main/drivers/barometer/barometer_bmp388.c` | Clears `bmp388_chip_id = 0` on entry; checks ID read, `INT_CTRL_REG` write, 21-byte NVM trim read (`16+5`), `OSR_REG` write, initial forced conversion start, and `busError` from `while (busBusy(&baro->dev, &busError))`; restores `defaultAddressApplied` and calls `bmp388BusDeinit()` on any failure. |
| `9406053e7` | `BEHAVIOR_FIX(HD2-07)` | `src/main/drivers/barometer/barometer_bmp388.c` | Defers `IOInit(OWNER_BARO_EOC)`, `EXTIHandlerInit`, `EXTIConfig`, and `EXTIEnable` until all probe/setup/first-conversion checks pass, preventing leaked pin claims or blocking ISR I²C reads on absent sensors. |

---

## 4. Expected vs. Actual Outputs

### 4.1 Host Verification (`run_host_baseline.py --batch all --cov --jobs 6`)
- **C++ suites:** **`67 / 72` PASS (`949` passing tests, `0` regressions)**.
- **Only `5` failing suites (`11` tests):**
  - `aries_batch2_imu_contract_unittest`: `7/8` PASS at Batch 2 (`1` HW-limit marker, later inverted to `Hd2_04_Bank0ExtiEnforcesSingleActivePin_PerErratum6` for `8/8` PASS).
  - Untouched Batch 3/4 TDD Step 1 expected-RED suites (`10` tests): `aries_batch3_mavlink_contract_unittest` (`24/1`), `aries_batch3_sbus_handover_unittest` (`1/1`), `aries_batch4_battery_contract_unittest` (`1/7`), `aries_batch4_pwm_contract_unittest` (`3/1`).
- **Python suites:** `5/6` in baseline runner (`70` PASS; `aries_phase10_artifact_unittest.py` `16` expected missing archived `phase_10` artifacts) + `11/11` Batch 1 registry/build-gate suites PASS.

### 4.2 RISC-V Firmware Matrix (Post-Batch-1 vs. Post-Batch-2)

| Profile | `.bin` Size | SRAM (`text+data+bss`) | Delta vs. B1 (`.bin` / SRAM) | `.pg_registry` | `_end` | Object Check | Audits |
| :--- | ---: | ---: | :---: | ---: | :---: | :--- | :--- |
| **`icm42688p + none`** | `123,280 B` | `155,486 B` | *(new)* | — | `0x00227f60` | `accgyro_spi_icm426xx.o` only; no `barometer_bmp388.o` | `10/10` audit |
| **`none + bmp388`** | `127,664 B` | `160,202 B` | *(new)* | `1,120 B` | `0x002291d0` | `barometer_bmp388.o` only; no `accgyro_spi_icm426xx.o` | `10/10` audit |
| **`none + none`** | `118,940 B` | `151,114 B` | *(new)* | `1,092 B` | `0x00226e50` | Neither driver linked (`-12.75 KB` vs. `bench_plain`) | `10/10` audit |
| **`bench_plain`** | `131,288 B` | `163,866 B` | `+24` / `+32 B` | `1,120 B` | `0x0022a020` | Default `icm42688p + bmp388 + lis3mdl` | `10/10` audit |
| **`mavlink_only`** | `121,296 B` | `155,438 B` | `+132` / `+132 B` | `1,148 B` | `0x00227f30` | Default `icm42688p + bmp388 + lis3mdl` | `10/10` audit |
| **`combined_dual_usb_full`** *(shipped)* | **`175,444 B`** | **`213,334 B`** | **`+144` / `+144 B`** (`+212` / `+220 B` vs. base) | `1,176 B` (`0`) | `0x00236160` | `icm42688p + bmp388 + io/gps + ist8310` | `12/12` ELF, `10/10` audit |

### 4.3 Combined ELF Symbol Diff vs. Pre-Decoupling Baseline
- Defined symbols (`nm -S --defined-only`): `1,293 -> 1,291` (`spiWriteReg` eliminated in favor of checked `spiWriteRegRB`; `bmp388BeginForcedMeasurement` inlined into `bmp388StartUP`; `bmp388ReadRegisterBuffer.isra.0` -> `bmp388ReadRegisterBuffer`; plus Batch 1's 5 `ist8310*` statics).
- Changed function sizes: Batch 1 (`busBusy` `-20 B`, `ensureUsbBenchTelemetryConfig` `+72 B`, `ist8310Init` `+16 B`) + Batch 2 (`icm426xxSpiDetect` `+12 B`, `spiWriteRegRB` `+100 B`, `bmp388StartUP` `+32 B`, `main` `+132 B`).
- Staged artifact: `tempfiles/phase_decoupling_b2/betaflight_ARIESV3.bin` (`175,444 B`, SHA-256 `b1fac4d578da826eee6cae26fc9fd67729c099528864b9f1016ac629056df7e2`).

---

## 5. 10-Point Silicon Invariant Audit Results (`combined_dual_usb_full`)

1. Git Branch Check: **PASS** (`optimization/hardware-decoupling`)
2. Target ELF Existence: **PASS** (`obj/main/betaflight_ARIESV3.elf`)
3. Total Binary Footprint: **PASS** (`213,334 / 247,808 B`, headroom `34,474 B`)
4. Execution Origin: **PASS** (`0x00202000`)
5. Compressed Opcode (RVC) / M-ext / FPU: **PASS** (`0` detected)
6. Float Math Precision: **PASS** (`0` double-precision float helpers)
7. Trap Vector Alignment: **PASS** (`0x00202140`, 64-byte aligned)
8. PG Registry Bounds: **PASS** (`1,176 B`, `0 B` delta)
9. SRAM Upper Bound Ceiling: **PASS** (`_end = 0x00236160 <= 0x0023E800`)
10. Binary Output Check: **PASS** (`175,444 B` verified against ELF; `eepromData = 8,192 B`, `_stack_size = 0x2000`)

---

## 6. Retrospective & 0–10 Decision Scoring Rubric

| Decision | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| Preserving `exti_aries.c` Erratum 6 1-pin-per-bank limit | 10/10 | Refused to "turn a test green" by introducing cross-pin IRQ fan-out on silicon lacking per-pin pending-status registers. |
| VEGA SDK `DIV_128..2048` SPI dividers (`HD2-04`) | 9.5/10 | Grounded directly in `lib/vega-sdk/vega-sdk/bsp/include/spi.h:81-90`; meets `<= 1 MHz` probe ceiling while preserving `12.5 MHz` max clamp. |
| Checking async `busBusy(..., &busError)` in `bmp388Detect()` (`HD2-05`) | 9.5/10 | Caught real async NACK swallowing on `PWR_CTRL_REG` (`0x1B`) that synchronous write checks alone missed. |
| Deferring EOC EXTI claim/enable until setup succeeds (`HD2-07`) | 9.5/10 | Prevents leaked `OWNER_BARO_EOC` and blocking I²C ISR traffic when BMP388 is absent. |

- **What went well:** Every software-fixable Batch 2 contract test turned GREEN, unchecked `spiWriteReg` vanished from the linked ELF, `none+none` saved `12.75 KB` cleanly, and all 6 builds passed `10/10` audit with `0` RVC.
- **What could be better / honest limits:** Live ICM-42688P (`781.25 kHz` probe -> `12.5 MHz` run) and BMP388 (`16+5` trim + pressure) hardware verification remain pending until those sensors return. `HD2-04` Bank-0 multi-pin EXTI remains a true THEJAS32 hardware constraint.

---

## 7. Bare-Board Physical Silicon Capture (`com9_20261221_165131_proxy.log`)

- **Capture:** `tempfiles/com9_20261221_165131_proxy.log` (`7,860` lines, `16:51:31.579 → 16:53:32.536`, `121.0 s`, bare ARIES v3.0 board with no external sensors attached).
- **Verified Build:** `MSP_BUILD_INFO` confirmed `Dec 21 2026 16:41:46`, commit `9406053` (`ARV3` / `ARIESV3`) across both boots.
- **Health (`53/53` `[DECODED HBHEX]` samples, `ok=1`):**
  - Pre-reset (`ms 44366..93034`, `25` samples): `maxLoopUs = 2,318 µs`, `minSp = 0x00235D90`, `i2c0Err = 913..1,925`.
  - Post-reset (`ms 2013..65507`, `28` samples): `maxLoopUs = 2,638 µs`, `minSp = 0x00235DF0`, `i2c0Err = 31..1,343`.
  - `0` `[BAD CRC]`, `0` `[T2FRZ]`, `0` `[TRAP]`, `0` `[PANIC]`, `0` `[STRAY 0x02]`, `u1Err=0`, `u2Err=0`, `i2c2Err=0`, `spi3=0`.
- **Note on 1 `[PROXY STALL]` (`L1833`, `17.75 s`):** Artifact of client disconnect (`16:52:18.537`), manual hardware reset (`L1574` `Bootloader, ver 1.0.0`), and reconnect (`16:52:28.516`) with `rxBadCrc=0 rejects=0`.
- **Expected bare-board observations:** `[M10]` `rx=0 nav=0 fix=0 sats=0`, `189` `MSP_STATUS`/`MSP_STATUS_EX` replies with `sensors=0x0`, `[RX1]` `rx=0 crsf=0`, `[INA219]` `I2C_ERROR reads_ok=0` (`~20.8/s` `i2c0Err`, backoff queued in Batch 4), `3` normal `[MSP REJECT]` lines (`MSP2_GET_TEXT`, `MSP_SET_RTC`, `MSP_BEEPER_CONFIG`). Live IMU/baro wire checks and `MSP_SET_GPS_CONFIG` save/reboot remain pending.
