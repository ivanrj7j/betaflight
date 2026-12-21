# Batches 1–4 Hardware Decoupling: Complete Changes & Assumptions Register

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (`master` untouched)
- **Baseline Commit:** `529398c44` (pre-decoupling firmware archived in `tempfiles/decoupling_baseline/`) · TDD Step 1 base `03b404a12`
- **Implementation Range:** `03ef5e387`..`9cb7dc1b3` (**38 commits**, **31 files** under `src/` and `scripts/`, **+919 / -226** lines)
- **Scope:** Batches 1–4 complete, **`72/72` C++ host tests green (`960/960`)**, and **bare-board silicon verified** on all four batches. **Batch 5** (CP2102N, AT25SF161/SPI3 logger, LED0, Timer 2 `PA22` freeze blink) remains frozen and untouched.
- **Related Documents:** [Decoupling strategy](06_DECOUPLING_AND_NO_HW_REGRESSION_STRATEGY.md) · [Audit overview](README.md) · [Knowledge gaps](../../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) · [Batch 1 log](../../../logs/dev/decoupling_batch_1_gnss_compass.md) · [Batch 2 log](../../../logs/dev/decoupling_batch_2_imu_barometer.md) · [Batch 3 log](../../../logs/dev/decoupling_batch_3_rc_telemetry.md) · [Batch 4 log](../../../logs/dev/decoupling_batch_4_battery_esc.md)

---

## 1. Executive Summary & Cumulative Verification State

Batches 1–4 replaced monolithic bench flags (principally `ARIES_M10_GPS_BENCH`) with a declarative per-slot build registry ([`device_registry.mk`](../../../src/platform/ARIES/mk/device_registry.mk)) and thin CLI wrapper ([`build_aries.py`](../../../scripts/build_aries.py)), keeping single-driver linking and pure `RV32I` (`0` RVC / `0` M-ext / `0` FPU / `0` double-float) invariants intact. Every behavioral bug fix landed in its own `git revert`-able commit tagged `BEHAVIOR_FIX(<ID>)`.

| Stage | `.bin` Size | Total SRAM (`text+data+bss`) | Headroom (`247,808 B` cap) | Host C++ Suites | Bare-Board Silicon Capture |
| :--- | ---: | ---: | ---: | :---: | :--- |
| Pre-decoupling baseline | `175,232 B` | `213,114 B` | `34,694 B` | — | Archived (`tempfiles/decoupling_baseline/`) |
| Batch 1 (GNSS & Compass) | `175,300 B` (`+68 B`) | `213,190 B` (`+76 B`) | `34,618 B` | `66/66` (`905` PASS) | **PASS** (`com9_20261221_162639_proxy.log`, `44/44` `ok=1`, Save/Reboot) |
| Batch 2 (IMU & Barometer) | `175,444 B` (`+144 B`) | `213,334 B` (`+144 B`) | `34,474 B` | `67/72` (`949` PASS) | **PASS** (`com9_20261221_165131_proxy.log`, `53/53` `ok=1`, `0` traps/CRC) |
| Batch 3 (RC RX & Telemetry) | `175,468 B` (`+24 B`) | `213,350 B` (`+16 B`) | `34,458 B` | `69/72` (`951` PASS) | **PASS** (`com9_20261221_170858_proxy.log`, `43/43` `ok=1`, `180` HBs, Save/Reboot) |
| Batch 4 (Battery & ESC) | `175,732 B` (`+264 B`) | `213,622 B` (`+272 B`) | `34,186 B` | **`72/72` (`960` PASS)**\* | **PASS** (`com9_20261221_172548_proxy.log`, `44/44` live `ok=1`, `i2c0Err=19.41/s`, `1,069` MAV2) |

*\*After `7ad2213d5` inverted the Batch 2 Erratum 6 Bank-0 single-pin test to enforce the real guardrail. Python decoupling/build-gate/bench suites: `47/47 PASS`; baseline runner: `5/6 PASS` (`70` tests; `aries_phase10_artifact_unittest.py` lacks archived `tempfiles/phase_10/` deliverables). Cumulative Batches 1–4 delta on `combined_dual_usb_full`: **`+500 B` `.bin` (`+0.29%`)**, **`+508 B` SRAM (`+0.24%`)**.*

Other baseline-profile `.bin` totals after Batch 4: `bench_plain` `131,232 -> 131,436 B` (`+204 B`), `mavlink_only` `121,132 -> 121,468 B` (`+336 B`). Final shipped binary: `tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin` (`175,732 B`, SHA-256 `e3828f3d0005496d5ce3041abe01e346ef713b7dac935b2156c9761a17be3286`, `eepromData = 8,192 B`, `_stack_size = 0x2000`, `_end = 0x00236280 <= 0x0023E800`, `12/12` ELF invariants, `10/10` `build_verify.sh`).

---

## 2. Complete Summary of Changes (Batches 1–4)

### 2.1 Declarative Build Registry & CLI (`device_registry.mk` + `scripts/build_aries.py`)

| Slot | Make Variable | Allowed Choices | CLI Flag | Batch | Key Guard / Mapping |
| :--- | :--- | :--- | :--- | :---: | :--- |
| GNSS | `ARIES_GPS` | `none`, `m10_ubx`, `ublox_auto` | `--gps` | 1 | Maps legacy `ARIES_M10_GPS_BENCH` when unset; non-`none` requires `BENCH`/`MAVLINK_ONLY`/`BENCH_DUAL_USB`; emits generic `GPS_FIXED_STREAM_NO_AUTOCONFIG` (zero vendor leakage in `src/main/{io,pg}/gps.c`). |
| Compass | `ARIES_MAG` | `none`, `lis3mdl`, `ist8310` | `--mag` | 1 | Strict single-driver linking (`compass_ist8310.c` vs. `compass_lis3mdl.c`). |
| IMU | `ARIES_IMU` | `none`, `icm42688p` | `--imu` | 2 | Single-driver exclusion on `accgyro_spi_icm426xx.c`. |
| Barometer | `ARIES_BARO` | `none`, `bmp388` | `--baro` | 2 | Single-driver exclusion on `barometer_bmp388.c`. |
| RC RX | `ARIES_RX` | `none`, `crsf` | `--rx` | 3 | Emits only `-DARIES_RX_CRSF=1` (avoids `common_pre.h` `-Werror` redefinition); `none` keeps `USE_SERIALRX` framework while dropping `rx/crsf.c`, `USE_SERIALRX_CRSF`, `SERIALRX_UART`, and setting `DEFAULT_RX_FEATURE = 0`. |
| Telemetry | `ARIES_TELEM` | `none`, `mavlink_usb`, `mavlink_uart1` | `--telem` | 3 | `HD3-01` fail-fast `UART1` conflict gate rejecting `crsf + mavlink_uart1`; flight-mode ownership gates for `mavlink_usb`/`mavlink_uart1`/`none`. |
| Voltage | `ARIES_VBAT` | `ads1015`, `ina219` | `--vbat` | 4 | Bidirectional alias with `ARIES_INA219_VBAT` (conflicts abort fast); `ina219` requires `BENCH`/`BENCH_DUAL_USB`. |
| Current | `ARIES_CURR` | `ads1015`, `none` | `--curr` | 4 | Emits `-DARIES_CURR_ADS1015=1` / `-DARIES_CURR_NONE=1` (`adc_aries.c` stays linked). |
| ESC | `ARIES_ESC` | `pwm_400hz` | `--esc` | 4 | Rejects unsupported protocols (e.g., `dshot600`) loudly at Make parse time. |

### 2.2 Complete Commit Inventory (`03ef5e387`..`9cb7dc1b3`)

- **Batch 1 (GNSS & Compass):**
  - `03ef5e387` *refactor*: `ARIES_GPS`/`ARIES_MAG` registry, `build_aries.py`, generic GPS capability flags (`src/main/io/gps.c`, `src/main/pg/gps.c`, `src/main/target/common_post.h`, `src/main/config/config.c`, `aries_probe.{h,c}`, `ARIESV3/{target.h,target.mk}`, `ARIES.mk`, `device_registry.mk`, `scripts/build_aries.py`).
  - `0ed2f6422` `BEHAVIOR_FIX(GNSS-MAG-01)`: reject non-boolean `ARIES_M10_GPS_BENCH` outside `{0,1}` (`ARIES.mk`).
  - `cdb351985` `BEHAVIOR_FIX(GNSS-MAG-06)`: clear latched `asyncSeq`/`asyncFailed` after `!busStillBusy` delivery (`bus_i2c_busdev.c`).
  - `73be913e0` `BEHAVIOR_FIX(B1-NEW-02)`: promote & reset static IST8310 read FSM fields in `ist8310Init()` (`compass_ist8310.c`).
  - `d6b00b57f` `BEHAVIOR_FIX(GNSS-MAG-07)`: check all 5 LIS3MDL init writes; abort without `delay(100)` (`compass_lis3mdl.c`).
  - `7741004bc` `BEHAVIOR_FIX(GNSS-MAG-03)`: guard bench GPS/RX warm-boot reclaim with `needsBenchReclaim` (`config.c`).
  - `71a8e5dbd` `BEHAVIOR_FIX(B1-NEW-01)`: isolate idle `asyncSeq == 0` on `ARIES` from shared controller `i2cBusy` error (`bus_i2c_busdev.c`).
  - `14bae5f0d` *test*, `4418b0868` *test build*, `d1d21b0c6` *docs*, `8e3e9a51d` *bare-board log*.
- **Batch 2 (IMU & Barometer):**
  - `421ba783f` *refactor*: `ARIES_IMU`/`ARIES_BARO` registry, `ARIESV3/target.h`, `--imu`/`--baro`.
  - `bce1bf79f` `BEHAVIOR_FIX(HD2-02)`: checked `icm426xxSoftReset()` & `PWR_MGMT0`; `gyroInit()` drops `bus->transferFailed` (`accgyro_spi_icm426xx.c`, `gyro_init.c`; eliminated unchecked `spiWriteReg`).
  - `03f6dab25` `BEHAVIOR_FIX(HD2-04)`: VEGA SDK `THEJAS32_SPI_BAUD_DIV_128..2048` (`5..9`) for `<= 1 MHz` probing (`bus_spi_aries.c`; `exti_aries.c` Erratum 6 untouched).
  - `7e88e6846` `BEHAVIOR_FIX(HD2-05)`: reset `bmp388_chip_id`, check all 5 init/trim/OSR/first-conv steps + async `busError`, restore `defaultAddressApplied` & `bmp388BusDeinit()` (`barometer_bmp388.c`).
  - `9406053e7` `BEHAVIOR_FIX(HD2-07)`: defer `OWNER_BARO_EOC` + EXTI setup until probe/setup succeeds (`barometer_bmp388.c`).
  - `0b4ed138c` *docs*, `894d67173` *bare-board log*, and later `7ad2213d5` *test* (inverted Bank-0 single-pin test to `Hd2_04_Bank0ExtiEnforcesSingleActivePin_PerErratum6` for `72/72` green).
- **Batch 3 (RC Receiver & Telemetry):**
  - `92b788502` *refactor*: `ARIES_RX`/`ARIES_TELEM` registry, `HD3-01` `UART1` conflict gate, `ARIESV3/target.h`, `--rx`/`--telem`.
  - `628d9dc6c` `BEHAVIOR_FIX(HD3-03/B3-NEW-01)`: `memset(&sbusFrameData, 0, sizeof(sbusFrameData))` in `sbusInit()` (`sbus.c`).
  - `74900bc97` `BEHAVIOR_FIX(HD3-08)`: `1000 ms` (1 Hz) `HEARTBEAT` discovery floor on `ARIES` when `mavlink_extra2_rate == 0` (`mavlink.c`).
  - `0963558bc` *test build* (`ARIES=1` in `src/test/Makefile`), `475a67bae` *build fix* (`USE_SERIALRX` kept on `ARIES_RX=none`), `b3cb334d5` *build fix* (drop redundant `-DUSE_SERIALRX`/`-DUSE_SERIALRX_CRSF`), `d6e8f066c` *docs*, `bf67cd57a` *bare-board log*.
- **Batch 4 (Battery Sensing & ESC Output):**
  - `b7db3c8b1` *refactor*: `ARIES_VBAT`/`ARIES_CURR`/`ARIES_ESC` registry, `ARIES.mk`, `--vbat`/`--curr`/`--esc`.
  - `c7c6dabb0` `BEHAVIOR_FIX(HD4-03)`: restamp `adcConvStartUs = currentTimeUs` on `WAIT_CFG_WRITE` completion (`adc_aries.c`).
  - `fde436a98` `BEHAVIOR_FIX(HD4-06)`: write `{0x39, 0x9F}` to `CONFIG_REG` (`0x00`) on init with `50 ms` retry (`ina219_aries.c`, `aries_ina219_battery_unittest.cc`).
  - `08c13ee0c` `BEHAVIOR_FIX(HD4-05)`: skip `batteryDisconnect()` on transient INA219 fault while `ARMING_FLAG(ARMED)` (`battery.c`).
  - `3a4d35a17` `BEHAVIOR_FIX(HD4-07)`: `float` cast before multiply in `updateCurrentmAhDrawnState()` (`current.c`).
  - `930ad7b54` `BEHAVIOR_FIX(HD4-09)`: reject invalid non-zero motor `ioTag` in preflight (`pwm_motor_aries.c`, `aries_pwm_motor_unittest.cc`).
  - `3e7fb59c3` `BEHAVIOR_FIX(HD4-04)`: `adcPendingSeq` via `ariesI2cQuerySeq()` + `ariesAdcSelectNextChannel()` on error (`adc_aries.c`).
  - `3e1990592` `BEHAVIOR_FIX(B4-NEW-01)`: file-scope `ibatLastServiced` + `ibatLastServicedValid` reset on init and `batteryCellCount == 0` (`battery.c`).
  - `f8dc73d8c` *test pacing* (`aries_phase6_i2c_sensors_unittest.cc`), `e2cff861d` *docs*, `9cb7dc1b3` *bare-board log*.

### 2.3 All 31 Modified Source/Script/Test Files (`src/`, `scripts/`)
- **Build & CLI:** `scripts/build_aries.py`, `src/platform/ARIES/mk/{device_registry.mk,ARIES.mk}`, `src/platform/ARIES/target/ARIESV3/{target.h,target.mk}`, `src/main/target/common_post.h`, `src/test/Makefile`.
- **Platform ARIES Drivers:** `adc_aries.c`, `aries_probe.{h,c}`, `bus_spi_aries.c`, `ina219_aries.c`, `pwm_motor_aries.c`.
- **Common / Reusable Drivers (`src/main/`):** `config/config.c`, `drivers/accgyro/accgyro_spi_icm426xx.c`, `drivers/barometer/barometer_bmp388.c`, `drivers/bus_i2c_busdev.c`, `drivers/compass/{compass_ist8310.c,compass_lis3mdl.c}`, `io/gps.c`, `pg/gps.c`, `rx/sbus.c`, `sensors/{battery.c,current.c,gyro_init.c}`, `telemetry/mavlink.c`.
- **Updated Tests:** `aries_batch1_ist8310_contract_unittest.cc`, `aries_batch2_imu_contract_unittest.cc`, `aries_ina219_battery_unittest.cc`, `aries_phase6_i2c_sensors_unittest.cc`, `aries_pwm_motor_unittest.cc`.

---

## 3. Complete Explicit Assumptions Register (`ASM-01`..`ASM-18`)

> **Why this table exists:** Batches 1–4 were implemented during a no-peripheral window (bare ARIES v3.0 board only). Every assumption below must stay visible so future engineers know exactly what was assumed, why, what breaks if it turns out false, and how to test or revert it.

| ID | Area | Assumption Made | Basis / Evidence | Risk if Wrong | Verify / Revert | Score |
| :--- | :--- | :--- | :--- | :--- | :--- | :---: |
| **`ASM-01`** | Batch 4 (`HD4-06`) | Writing `{0x39, 0x9F}` to INA219 `CONFIG_REG` (`0x00`) is the desired universal operating mode (`BRNG=1` 32 V, `PG=3` ±320 mV, 12-bit BADC/SADC, continuous shunt+bus). | TI INA219 POR default (`datasheets/ina219.pdf`), `16_RETROSPECTIVE_INA219_BATTERY_BENCH.md`, and healthy seed bytes in `aries_batch4_battery_contract_unittest.cc`. | If a custom shunt/averaging mode is later needed, `0x399F` would overwrite it on init; live wake from power-down (`0x3998`) is untested on silicon. | Attach INA219, test power-down wake, confirm `config[0x00]=0x399F` and voltage accuracy; `git revert fde436a98` restores POR-only behavior. | 8.5/10 |
| **`ASM-02`** | Batch 4 (`HD4-05`) | While `ARMING_FLAG(ARMED)` is set, skipping `batteryDisconnect()` on transient INA219 unavailability/0 V (keeping `batteryCellCount` & thresholds while reporting `0 V`) is safer than wiping `batteryCellCount` to `0`. | Avoids silencing low-voltage warnings permanently mid-flight after a transient `I2C0` glitch; matches armed valid-zero test semantics. | **Ambiguous safety policy:** if a pack is physically disconnected while armed, `voltageState` stays active at `0 V` (`BATTERY_CRITICAL`) instead of `BATTERY_NOT_PRESENT`. | Confirm on bench (props off) with momentary `SDA0`/`SCL0` glitch; confirm desired failsafe policy with team; `git revert 08c13ee0c` restores old behavior. | 8/10 |
| **`ASM-03`** | Batch 4 (`HD4-07`) | Casting `amperageLatest` and `lastUpdateAt` to `float32` before multiplying (`< 6e-8` relative error) is sufficiently accurate for `mAhDrawnF` integration. | Avoids `int32_t` overflow (`10 A * 3 s = 3e9 > INT32_MAX`) and avoids `int64_t` / `__df*` double-float libgcc bloat on RV32I. | Over extreme multi-hour runs with tiny `lastUpdateAt`, `float32` accumulator rounding matches existing `mAhDrawnF` (already `float`). | Check sustained load mAh against watt-meter when PDB/current sensor is attached; `git revert 3a4d35a17` restores original. | 9.5/10 |
| **`ASM-04`** | Batch 4 (`B4-NEW-01`) | On the first `batteryUpdateCurrentMeter()` call after `batteryInit()` or `batteryCellCount == 0`, using `lastUpdateAt = 0` (measuring live amps, integrating `0 mAh`) is correct. | Unknown offline/reacquisition interval (`1.8 s` gap in unit test) cannot legitimately be attributed to pack consumption. | Under-counts at most one `20 ms` (`50 Hz`) sample per connect event (`< 0.5 mAh` even at `80 A`). | Confirm expected mAh after pack hot-plug/reconnect; `git revert 3e1990592` restores static local. | 9.5/10 |
| **`ASM-05`** | Batch 4 (`HD4-09`) | A non-zero `ioTag` that resolves to `IO_NONE` indicates a misconfiguration/typo and must fail `motorPwmDevInit()` rather than compacting remaining motors (`tag == 0` means intentionally empty slot). | Prevents silently routing logical Motor 2 commands to physical `PA3` (Motor 3). | Any saved config containing a stray non-zero unmapped `ioTag` will now refuse motor init instead of spinning 3 motors on shifted channels. | Verify normal `PA1..PA4` spin and intentional `tag == 0` tricopter/sparse configs if used; `git revert 930ad7b54` restores compaction. | 9.5/10 |
| **`ASM-06`** | Batch 4 (`HD4-03`) | Restamping `adcConvStartUs = currentTimeUs` upon `WAIT_CFG_WRITE` completion guarantees a full `ADS1015_CONV_WAIT_US` window after the chip receives the `OS_SINGLE` start bit. | ADS1015 conversion starts only once the I²C config write completes, not when queued in software. | Adds up to one polling interval (`~1.5–2 ms`) to channel rotation latency on busy `I2C2`. | Measure live ADS1015 conversion stability under `I2C2` traffic; `git revert c7c6dabb0` restores submission-time anchor. | 9.5/10 |
| **`ASM-07`** | Batch 4 (`HD4-04`) | Rotating `adcCurChannel` via `ariesAdcSelectNextChannel()` on write or read error is safe across enabled channels, and `ariesI2cQuerySeq()` accurately reflects ADS1015's own transaction outcome. | Mirrors `ina219_aries.c` per-sequence ownership; prevents dead `AIN0` from starving `AIN1`. | If the entire `U9` chip is absent (all channels NACK), it alternates channels at the existing `50 ms` error backoff rate (harmless). | Test disconnecting only `AIN0` while feeding `AIN1`; `git revert 3e7fb59c3` restores controller-wide `i2cBusy`. | 9.5/10 |
| **`ASM-08`** | Batch 4 (Build) | `ARIES_VBAT=ina219` stays restricted to `BENCH`/`BENCH_DUAL_USB`, and `ARIES_CURR=none` leaves `adc_aries.c` linked (macro-only marker today). | `tasks.c` and `aries_probe.c` only gate INA219 polling inside `BENCH`/`BENCH_DUAL_USB`; no `target.h` profile yet removes `USE_ADC` completely. | A user requesting `ARIES_CURR=none` still carries `adc_aries.c` bytes (`~600 B`) and cannot pair `ina219` with `MAVLINK_ONLY` without adding `tasks.c` hooks. | Extend `tasks.c` / `target.h` later if a `MAVLINK_ONLY + INA219` or zero-ADC profile is needed. | 8/10 |
| **`ASM-09`** | Batch 3 (`HD3-08`) | On `ARIES`, GCS discovery requires a `1000 ms` (1 Hz) `HEARTBEAT` floor even if saved `mavlink_extra2_rate == 0`, while keeping `VFR_HUD` disabled. | Prevents silent MAVLink links on warm boots with retained zeroed rate config. | If a user intentionally wanted zero MAVLink traffic while `mavlink_usb` is compiled in, `1` `HEARTBEAT`/s (`~21 B/s`) still emits. | Test warm boot with `extra2_rate=0` against Mission Planner; `git revert 74900bc97` restores silence. | 9/10 |
| **`ASM-10`** | Batch 3 (`HD3-01`) | `ARIES_RX=crsf` and `ARIES_TELEM=mavlink_uart1` are mutually exclusive because physical `UART1` (`J2_13/15`, `PB2/PB3`) is unmuxed. | `ARIESv3 0_Datasheet_14-10-24.pdf` exposes only `UART1` + `UART2` externally (`UART0` is CP2102N USB). | Valid on stock ARIES v3.0; would only relax if an external hardware mux or new UART were introduced. | Verified at Make parse time (`rc=2`). | 10/10 |
| **`ASM-11`** | Batch 3 (Build) | Keeping `USE_SERIALRX` defined with `USE_SERIALRX_CRSF` undefined and `DEFAULT_RX_FEATURE = 0` on `ARIES_RX=none` is preferable to patching `src/main/rx/rx.c`. | Avoids invasive `#ifdef` churn in core `rx.c` while still stripping `rx/crsf.c` (`-3.2 KB` `.bin`). | Leaves small generic `USE_SERIALRX` framework/PG structs compiled even when `ARIES_RX=none`. | Verified compiling & linking cleanly (`128,060 B` `none+none`); revisit only if extreme SRAM savings are needed. | 9/10 |
| **`ASM-12`** | Batch 2 (`HD2-04` SPI & EXTI) | `THEJAS32_SPI_BAUD_DIV_128..2048` (`5..9`) produces `100 MHz / 128 = 781.25 kHz` on physical SPI0 silicon, and Bank 0/1 EXTI stays 1 active pin per bank (Erratum 6). | `lib/vega-sdk/vega-sdk/bsp/include/spi.h:81-90` enumerates `SPI_BAUD_CFD_4..2048 = 0..9`; Erratum 6 lacks per-pin HW pending status registers. | **Unverified on oscilloscope:** actual silicon `CFD=5..9` clock divider waveform hasn't been scoped yet (only `DIV_8` `12.5 MHz` / `DIV_32` were run on live ICM-42688P before). | Scope `PA5` (`SCK0`) during IMU probe when HW returns; `git revert 03f6dab25` restores `DIV_32` clamp. | 8.5/10 |
| **`ASM-13`** | Batch 2 (`HD2-02/05/07`) | Strict fail-fast init (aborting ICM-426xx on reset/`PWR_MGMT0` failure, clearing `SENSOR_GYRO` on `transferFailed`, checking all 5 BMP388 init/trim/OSR/first-conv steps + async `busError`, deferring EOC EXTI claim) never rejects a healthy sensor. | Standard SPI/I²C reliability practice; matches datasheets. | A marginal sensor that briefly NACKs once during power-up won't publish until reboot (rather than publishing garbage). | Verify cold-boot detection reliability on real ICM-42688P & BMP388; individually revert `bce1bf79f`, `7e88e6846`, or `9406053e7`. | 9/10 |
| **`ASM-14`** | Batch 1 (`GNSS-MAG-03`) | `needsBenchReclaim` accurately detects broken/blank bench UART/feature configs while preserving intentionally customized valid user settings (`gps_baud`, `autoConfig=ON`, RC). | Allows saving GPS/RX tweaks across warm boots without losing auto-recovery from conflicting `NONE`/`UART0`/inverted-RX states. | Edge case: an intentional user configuration that trips one `needsBenchReclaim` predicate gets overwritten on warm boot. | Save non-default `gps_baud` / `autoConfig=ON` + `MSP_EEPROM_WRITE` + `MSP_REBOOT` with M10 attached; `ARIES_BENCH_AUTO_RECOVER=1` or `git revert 7741004bc` restores forced overwrite. | 9/10 |
| **`ASM-15`** | Batch 1 (`GNSS-MAG-06`, `B1-NEW-01/02`) | On `ARIES`, `i2cBusBusy()` callers with `asyncSeq == 0` do not own an in-flight async transfer, so masking shared `state.error` never hides their own error; `ist8310Init()` resets all file-scope FSM fields. | Real-seam tests with `bus_i2c_busdev.c` + `bus_i2c_aries.c`. | If a future caller checks `i2cBusBusy(dev, &err)` expecting a *synchronous* prior failure with `asyncSeq == 0`, `*err` would be cleared to `false`. | Audit any new `i2cBusBusy()` caller on `ARIES` to track its own `asyncSeq`; test `IST8310 + INA219` coexistence on live `I2C0`. | 9/10 |
| **`ASM-16`** | Batch 1 (`m10_ubx` vs `ublox_auto`) | Tested Holybro M10 SKU12040 operates cleanly receive-only at `230400` baud with `GPS_FIXED_STREAM_NO_AUTOCONFIG=1` (`autoConfig=OFF`). | Measured in `gnss_testing_m10_2026_12_12.md` & `phase_10_m10_gps_betaflight_bench.md`. | **Temporary bench module:** GNSS RX command wire remains unverified, and competition GNSS selection is still `[PENDING TEAM CONFIRMATION]`. | Use `--gps ublox_auto` when RX command line is verified; confirm final competition GNSS SKU. | 8.5/10 |
| **`ASM-17`** | All Batches (Build) | `scripts/build_aries.py` defaults to the full combined build (`BENCH_DUAL_USB`, `INA219=1`, `M10=1`, `CLI=0`, `PROBE=1`, `DEV_LOGGING=0`), while bare `make TARGET=ARIESV3` keeps legacy defaults (`BENCH`, `PROBE=0`, no M10/INA219). | Obeys both user's Default Full Combined Build Mandate and legacy target-config unit tests (`aries_phase8_bench_unittest.py`, `aries_batch4_decoupling_unittest.py`). | Running bare `make TARGET=ARIESV3` produces a stripped `BENCH` build (`131 KB`), not the full combined build (`176 KB`). | Always use `python3 scripts/build_aries.py` or explicit combined Make flags when shipping flashable binaries. | 9.5/10 |
| **`ASM-18`** | All Batches (Verification) | Bare-board captures (`162639`, `165131`, `170858`, `172548`) verify CPU boot, scheduler, dual-USB mux, `H19` atomics, `CONFIG_IN_RAM`, and bounded `i2c0Err` (`19.41/s`) — **NOT** attached sensors, electrical levels, baud drift, axis alignment, or PWM waveforms. | No external M10, IST8310, INA219, ER8, ICM-42688P, BMP388, ADS1015, or ESCs were attached during these captures. | Electrical bugs, sensor orientation inversions, `DIV_128` clock anomalies, `HD4-05`/`HD4-06` live INA219 behavior, and ESC `400 Hz` acceptance remain invisible until physical hardware returns. | Execute the Week-2 Hardware Verification Delta Checklist in [06_DECOUPLING_AND_NO_HW_REGRESSION_STRATEGY.md](06_DECOUPLING_AND_NO_HW_REGRESSION_STRATEGY.md#week-2-hardware-verification-delta-checklist-populate-per-commit) once peripherals are reconnected. | 10/10 |

---

## 4. Deep-Dive Critique (0–10)

### What Went Wrong Previously (Before Batches 1–4)
1. **Monolithic bench flag (`ARIES_M10_GPS_BENCH`) leaked into shared code**, silently coupling GNSS protocol policy, compass driver (`IST8310` vs. `LIS3MDL`), warm-boot UART reclaim, and probe stats — plus Make `=1` vs. C `>0` drift (`GNSS-MAG-01`).
2. **Latent driver & bus bugs masked by mocked tests**: latched `asyncFailed` wedging `IST8310` (`GNSS-MAG-06`), sibling `I2C0`/`I2C2` error poisoning (`B1-NEW-01`, `HD4-04`), unchecked ICM426xx/BMP388/LIS3MDL init failures (`HD2-02`, `HD2-05`, `GNSS-MAG-07`), silent `UART1` collision (`HD3-01`), `int32_t` mAh overflow + gap integration (`HD4-07`, `B4-NEW-01`), and silent motor pin compaction (`HD4-09`).

### What Could Have Been Done Better
1. **`HD4-05` & `HD4-06` policy sign-off:** Both involve physical INA219 choices (armed fault hold vs. disconnect; explicit `0x399F` write vs. POR) that still deserve explicit team confirmation once the INA219 module is reconnected.
2. **Bare-board test coverage gaps:** `MSP_EEPROM_WRITE`/`MSP_REBOOT` were exercised in Batches 1 and 3, not repeated in Batch 4's capture; `aries_phase10_artifact_unittest.py` still expects archived `tempfiles/phase_10/` deliverables.
3. **`ARIES_CURR=none` & `MAVLINK_ONLY + ina219`:** Currently macro-only / flight-mode restricted (`ASM-08`); full independence requires minor `tasks.c`/`target.h` gating if needed later.

### Good / Brilliant Engineering Parts
1. **Zero-collateral atomic commits (`+500 B` `.bin` across all 4 batches):** Every bug fix is one `git revert` away with `BEHAVIOR_FIX(<ID>)` markers and exact `nm` symbol diffs proving zero unintended growth.
2. **Real-seam host + replay verification (`72/72` C++, `960/960` tests):** Caught real subtleties *before* flashing — including `HD2-05` async `busError` swallowing, `B4-NEW-01`'s `1.8 s` reacquisition window, `common_pre.h` `-Werror` macro redefinition, and `phase6` pacing assumptions tied to pre-`HD4-03`/`HD4-06` bugs.
3. **Honest hardware-limit guardrail (`7ad2213d5`):** Kept THEJAS32 Erratum 6 intact and inverted the Bank-0 test to enforce 1 active pin per bank instead of either silencing the issue or leaving permanent red noise.
4. **Bounded bare-board `HD4-06` retry:** Physical `com9_20261221_172548_proxy.log` measured `i2c0Err = 19.41/s` (down slightly from `~20.8/s` in Batch 1), confirming zero bus hammering on absent hardware.
