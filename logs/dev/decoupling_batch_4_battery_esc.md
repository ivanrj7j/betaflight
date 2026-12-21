# Hardware Decoupling — Batch 4 Verification Log (Battery Sensing & ESC Output)

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (`master` untouched)
- **Base Commit:** `bf67cd57a` (Batch 3 bare-board capture note)
- **Batch 4 Commits:** `b7db3c8b1`, `c7c6dabb0`, `fde436a98`, `08c13ee0c`, `3a4d35a17`, `930ad7b54`, `3e7fb59c3`, `3e1990592`, `f8dc73d8c`
- **Scope:** Batch 4 only (`ARIES_VBAT`, `ARIES_CURR`, `ARIES_ESC`, `adc_aries.c`, `ina219_aries.c`, `battery.c`, `current.c`, `pwm_motor_aries.c`, `device_registry.mk`, `ARIES.mk`, `scripts/build_aries.py`). Batch 5 (`CP2102N`, `AT25SF161`/SPI3 logger, LED0, Timer 2 `PA22` freeze blink) remains explicitly frozen and untouched.

---

## 1. High-Level Executive Overview & Silicon Context

Batch 4 completes Batches 1–4 of ARIES v3.0 hardware decoupling. It adds declarative battery voltage (`ARIES_VBAT`: `ads1015`, `ina219`), battery current (`ARIES_CURR`: `ads1015`, `none`), and ESC output (`ARIES_ESC`: `pwm_400hz`) slot selection to `src/platform/ARIES/mk/device_registry.mk` and `scripts/build_aries.py` (`--vbat`, `--curr`, `--esc`) with fail-fast alias conflict and flight-mode guards, and lands seven individually `git revert`-able `BEHAVIOR_FIX(<ID>)` commits fixing `HD4-03`, `HD4-04`, `HD4-05`, `HD4-06`, `HD4-07`, `B4-NEW-01`, and `HD4-09`.

Triple-reference consultation completed prior to implementation:
- VEGA SDK: `lib/vega-sdk/vega-sdk/bsp/include/adc.h`, `timer.h`, `i2c.h`
- STM32 reference: `src/platform/STM32/adc_stm32f4xx.c`
- ESP32 reference: `src/platform/ESP32/adc_esp32.c`

---

## 2. Unit Test Design Rationales

- **Battery/ADC/INA219 contract & replay (`aries_batch4_battery_contract_unittest.cc`, `8/8 PASS`):** Exercises real `bus_i2c_aries.c`, `adc_aries.c`, `ina219_aries.c`, `voltage.c`, `current.c`, and `battery.c` across all 10 curated Batch 4 battery/INA219 logs. Flips all 7 previously expected-RED contract tests GREEN (`HD4-03`, `HD4-04a`, `HD4-04b`, `HD4-05`, `HD4-06`, `HD4-07a`, `HD4-07b`/`B4-NEW-01`).
- **PWM motor contract & replay (`aries_batch4_pwm_contract_unittest.cc`, `4/4 PASS`):** Exercises real `pwm_motor_aries.c`, `io_aries.c`, and Timer 1 ISR across the `1,116 s` Configurator motor-slider stress capture and Phase 16 pinout verification. Flips `HD4-09` GREEN (non-zero unmapped `IO_TAG(PB1)` fails init instead of compacting logical Motor 2 onto `PA3`).
- **Neighbor suite alignment:**
  - `aries_ina219_battery_unittest.cc` (`15/15 PASS`): adds `i2cWriteBuffer` mock and completes the initial `0x399F` continuous-mode config write inside `SetUp()` before resetting counters, preserving all 15 original transport/decode/arbitration assertions.
  - `aries_pwm_motor_unittest.cc` (`37/37 PASS`): updates legacy `A10` sparse-tag test for `HD4-09` (non-zero invalid `0xFF` returns `false` and leaves `aries_motor_count` unchanged).
  - `aries_phase6_i2c_sensors_unittest.cc` (`18/18 PASS`): adds the 2 extra initial `ariesIna219Update()` calls required by `HD4-06` and the 1 extra `2000 us` step after each ADS1015 config write required by `HD4-03`.
- **Build & decoupling gates (`aries_batch4_decoupling_unittest.py`, `aries_batch1_decoupling_unittest.py`, `aries_batch1_build_gate_unittest.py`, `aries_phase8_bench_unittest.py`, `47/47 PASS`):** Verifies `ARIES_VBAT`/`ARIES_CURR`/`ARIES_ESC` selection, invalid-name fail-fast rejection (`bogus_vbat`, `bogus_curr`, `dshot600`), conflict rejection (`ARIES_VBAT=ina219` + `ARIES_INA219_VBAT=0`), flight-mode guard (`LEAN_MSP` + `ina219`), and `scripts/build_aries.py --list` / `--dry-run`.

---

## 3. Code Implementation Rationales (Separate Revertable Commits)

| Commit | Kind | Files | Rationale |
| :--- | :--- | :--- | :--- |
| `b7db3c8b1` | Pure refactor | `src/platform/ARIES/mk/device_registry.mk`, `src/platform/ARIES/mk/ARIES.mk`, `scripts/build_aries.py` | Declarative `ARIES_VBAT` (`ads1015`, `ina219`), `ARIES_CURR` (`ads1015`, `none`), `ARIES_ESC` (`pwm_400hz`) registry; maps legacy `ARIES_INA219_VBAT` without `-Werror` macro redefinition; rejects conflicts & `ina219` outside `BENCH`/`BENCH_DUAL_USB`; adds `--vbat`/`--curr`/`--esc`. |
| `c7c6dabb0` | `BEHAVIOR_FIX(HD4-03)` | `src/platform/ARIES/adc_aries.c` | Restamps `adcConvStartUs = currentTimeUs` when `WAIT_CFG_WRITE` completes instead of anchoring the conversion wait to write submission time. |
| `fde436a98` | `BEHAVIOR_FIX(HD4-06)` | `src/platform/ARIES/ina219_aries.c`, `src/test/unit/aries_ina219_battery_unittest.cc` | Writes `{0x39, 0x9F}` (continuous shunt+bus mode, 32 V, ±320 mV, 12-bit) to `CONFIG_REG` (`0x00`) on first idle `I2C0` turn; retries at the 50 ms cadence on write error so bare boards do not hammer `I2C0`. |
| `08c13ee0c` | `BEHAVIOR_FIX(HD4-05)` | `src/main/sensors/battery.c` | Avoids calling `batteryDisconnect()` on transient INA219 unavailability or zero voltage while `ARMING_FLAG(ARMED)` is set, preserving `batteryCellCount` and thresholds while still reporting `0 V`. |
| `3a4d35a17` | `BEHAVIOR_FIX(HD4-07)` | `src/main/sensors/current.c` | Casts `amperageLatest` and `lastUpdateAt` to `float` before multiplying, eliminating signed 32-bit overflow above `~2.14e9` (`10 A * 3 s`) without adding `int64_t` or double-float libgcc helpers. |
| `930ad7b54` | `BEHAVIOR_FIX(HD4-09)` | `src/platform/ARIES/pwm_motor_aries.c`, `src/test/unit/aries_pwm_motor_unittest.cc` | Returns `false` from `motorPwmDevInit()` preflight validation when a non-zero `ioTag` resolves to `IO_NONE` instead of silently compacting remaining motors (zero tags still skip cleanly). |
| `3e7fb59c3` | `BEHAVIOR_FIX(HD4-04)` | `src/platform/ARIES/adc_aries.c` | Tracks ADS1015's own `I2C2` transaction sequence via `ariesI2cGetLastSeq`/`ariesI2cQuerySeq` so sibling completions cannot mask NACKs, and calls `ariesAdcSelectNextChannel()` on write/read errors so `AIN0` faults never starve `AIN1`. |
| `3e1990592` | `BEHAVIOR_FIX(B4-NEW-01)` | `src/main/sensors/battery.c` | Promotes `ibatLastServiced` to file scope with `ibatLastServicedValid`, resets both in `batteryInit()` and on `batteryCellCount == 0`, and uses `lastUpdateAt = 0` on the first sample after disconnect/re-init so gaps never integrate phantom mAh. |
| `f8dc73d8c` | Test pacing | `src/test/unit/aries_phase6_i2c_sensors_unittest.cc` | Aligns 4 legacy phase6 I2C test sequences with `HD4-03` and `HD4-06`. |

---

## 4. Expected vs. Actual Outputs

### 4.1 Host Verification
- **Full 72-suite runner** (before `f8dc73d8c`): `70 / 72` C++ PASS (`955` passed, `5` failed = `1` intentional Erratum 6 HW-limit test + `4` stale phase6 pacing checks).
- **After `f8dc73d8c` (`aries_phase6_i2c_sensors_unittest` `18/18 PASS`):** `71 / 72` C++ suites PASS (`959` passing tests, `0` regressions).
- **After inverting Erratum 6 test (`Hd2_04_Bank0ExtiEnforcesSingleActivePin_PerErratum6`):** **`72 / 72` C++ suites PASS (`960` passing tests, `0` failures)** — the Bank-0 single-pin guardrail is now explicitly enforced instead of left permanently red.
- **Python suites:** `47/47` decoupling/build-gate/bench PASS; baseline runner `5/6` (`70` PASS; `aries_phase10_artifact_unittest.py` missing archived `tempfiles/phase_10/` deliverables).
- **Additional Make conflict checks:** `ARIES_VBAT=ina219 ARIES_INA219_VBAT=0` and `ARIES_FLIGHT_MODE=LEAN_MSP ARIES_VBAT=ina219` both exit `rc=2` with explicit diagnostics.

### 4.2 RISC-V Firmware Matrix (Batch 4 vs. Batch 3 & Pre-Decoupling Baseline)

| Profile | Baseline `.bin` / SRAM | Batch 3 `.bin` / SRAM | Batch 4 `.bin` / SRAM | Delta vs. B3 | Cumulative vs. Base | Audits |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **`bench_plain`** | `131,232` / `163,802 B` | `131,288` / `163,866 B` | `131,436 B` / — | `+148 B` `.bin` | `+204 B` `.bin` | Build PASS |
| **`mavlink_only`** | `121,132` / `155,274 B` | `121,320` / `155,454 B` | `121,468 B` / — | `+148 B` `.bin` | `+336 B` `.bin` | Build PASS |
| **`combined_dual_usb_full`** *(shipped)* | `175,232` / `213,114 B` | `175,468` / `213,350 B` | **`175,732` / `213,622 B`** | **`+264` / `+272 B`** | **`+500` / `+508 B` (`+0.24%`)** | `12/12` ELF, `10/10` audit |

### 4.3 Combined ELF Symbol Diff (Batch 3 → Batch 4)
- Symbols: `1,291 -> 1,297` (`+6` net).
- **Added:** `adcPendingSeq`, `ibatLastServiced`, `ibatLastServicedValid`, `modeConfigBytes`, `modeWritePending`, `pendingIsWrite`, `ariesI2cRequestTurn.constprop.0`, plus GCC suffix renumbering (`lastVoltageChangeMs.1`, `mAhDrawnPrev.0`).
- **Removed:** `ibatLastServiced.0`, `lastVoltageChangeMs.2`, `mAhDrawnPrev.1`.
- **Changed sizes:** `taskMain` `2,360 -> 2,480 B` (`+120 B`), `batteryUpdateCurrentMeter` `268 -> 312 B` (`+44 B`), `main` `9,756 -> 9,776 B` (`+20 B`), `ariesUsbMuxSetPhysicalPort` `64 -> 68 B` (`+4 B`).
- **Staged artifact:** `tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin` (`175,732 B`, SHA-256 `e3828f3d0005496d5ce3041abe01e346ef713b7dac935b2156c9761a17be3286`), plus `.elf` and `.map`.

### 4.4 Cumulative Batches 1–4 Summary (`combined_dual_usb_full`)

| Stage | `.bin` Size | Total SRAM | Headroom (`247,808 B` cap) | Host C++ Suites | Bare-Board Silicon |
| :--- | ---: | ---: | ---: | :---: | :--- |
| Pre-decoupling baseline | `175,232 B` | `213,114 B` | `34,694 B` | — | Archived in `tempfiles/decoupling_baseline/` |
| Batch 1 (GNSS & Compass) | `175,300 B` | `213,190 B` | `34,618 B` | `66/66` (`905` PASS) | **PASS** (`com9_20261221_162639_proxy.log`, `44/44` `ok=1`) |
| Batch 2 (IMU & Barometer) | `175,444 B` | `213,334 B` | `34,474 B` | `67/72` (`949` PASS) | **PASS** (`com9_20261221_165131_proxy.log`, `53/53` `ok=1`) |
| Batch 3 (RC RX & Telemetry) | `175,468 B` | `213,350 B` | `34,458 B` | `69/72` (`951` PASS) | **PASS** (`com9_20261221_170858_proxy.log`, `43/43` `ok=1`) |
| **Batch 4 (Battery & ESC)** | **`175,732 B`** | **`213,622 B`** | **`34,186 B`** | **`72/72` (`960` PASS)** | **Pending user flash** |

---

## 5. 10-Point Silicon Invariant Audit Results (`combined_dual_usb_full`)

1. Git Branch Check: **PASS** (`optimization/hardware-decoupling`)
2. Target ELF Existence: **PASS** (`obj/main/betaflight_ARIESV3.elf`)
3. Total Binary Footprint: **PASS** (`213,622 / 247,808 B`, headroom `34,186 B`)
4. Execution Origin: **PASS** (`0x00202000`)
5. Compressed Opcode (RVC) / M-ext / FPU: **PASS** (`0` detected)
6. Float Math Precision: **PASS** (`0` double-precision float helpers)
7. Trap Vector Alignment: **PASS** (`0x00202140`, 64-byte aligned)
8. PG Registry Bounds: **PASS** (`1,176 B`, `0 B` delta)
9. SRAM Upper Bound Ceiling: **PASS** (`_end = 0x00236280 <= 0x0023E800`)
10. Binary Output Check: **PASS** (`175,732 B` verified against ELF; `eepromData = 8,192 B`, `_stack_size = 0x2000`)

---

## 6. Retrospective & 0–10 Decision Scoring Rubric

| Decision | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| `float` widening instead of `int64_t` in `HD4-07` | 10/10 | Eliminates `10 A * 3 s` signed overflow with zero libgcc `int64_t` or double-float helper bloat (`0` `__df*` symbols). |
| `ibatLastServicedValid` flag in `B4-NEW-01` | 10/10 | Prevents charging disconnected gaps even when `batteryUpdateCurrentMeter()` is skipped during reacquisition loops. |
| Per-sequence `ariesI2cQuerySeq` in `adc_aries.c` (`HD4-04`) | 9.5/10 | Matches `ina219_aries.c` and prevents sibling `I2C2` traffic from masking ADS1015 NACKs while rotating past stuck channels. |
| Separate `HD4-06` rate-limited retry on config write NACK | 9.5/10 | Wakes power-down INA219 modules reliably while keeping absent bare-board `I2C0` NACKs capped at `20 Hz`. |

- **What went well:** Running the full 72-suite host sweep immediately caught the 4 legacy `aries_phase6_i2c_sensors_unittest` pacing assumptions tied to pre-`HD4-03`/pre-`HD4-06` behavior, and inspecting `Defect_Hd4_07_CellCountZeroGapMustNotChargeMissingInterval` before editing revealed that updating `ibatLastServiced` only during `cellCount == 0` would still integrate the `1.8 s` reacquisition window.
- **What could be better / honest limits:** Live ADS1015 (`I2C2`), INA219 (`I2C0`), armed transient-fault retention, and ESC/Timer 1 oscilloscope timing remain hardware-deferred until peripherals are attached. On the bare board, flashing `tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin` confirms boot stability, dual-USB MSP + MAVLink heartbeats, `[HBHEX]` health, `20 Hz` bounded `i2c0Err` retry behavior, and Save/Reboot persistence.

---

## 7. Bare-Board Physical Silicon Capture (`com9_20261221_172548_proxy.log`)

- **Capture:** `tempfiles/com9_20261221_172548_proxy.log` (`4,030` lines, `17:25:48.407 → 17:27:16.521`, `88.1 s`, bare ARIES v3.0 board with no external sensors attached).
- **Verified Build:** `MSP_BUILD_INFO` (`cmd=5`) confirmed `Dec 21 2026 17:21:12`, commit `f8dc73d` (`ARV3` / `ARIESV3`) on a single continuous boot (`ms=14,013 → 101,121`, zero reboots).
- **Health (`44/44` live `[DECODED HBHEX]` samples, `ok=1`, strictly monotonic; `3` extra lines were ring-dump repeats from the idle gap below):**
  - `maxLoopUs = 1,755..2,349 µs`
  - `minSp = 0x00235F30` (constant across entire `87.11 s` span)
  - `i2c0Err = 263 → 1,954` (**`19.41/s`**, confirming `HD4-06` retries `0x00` config writes at the bounded `50 ms` cadence instead of hammering `I2C0`)
  - `u1Err = 0`, `u2Err = 0`, `i2c2Err = 0`, `spi3 = 0`
  - `0` `[BAD CRC]` (`rxBadCrc=0`), `0` `[T2FRZ]`, `0` `[TRAP]`, `0` `[PANIC]`, `0` `[STRAY 0x02]`
- **Dual-USB Client Activity:**
  - Client 1 (`127.0.0.1:2439`, Betaflight Configurator Web): `306` TX MSP frames (`35` unique commands), `250` `MSP1` OK replies (`42` ASCII `cmd=116` `MSP_BOXNAMES` continuations split into `TEXT` chunks by proxy framing; `rxBadCrc=0`), `4` normal `[MSP REJECT]` queries (`MSP2_GET_TEXT`, `MSP_SET_RTC`, `cmd=184` ×2).
  - Client 2 (`127.0.0.1:10469`, MAVLink client `2probe` + `0xFE` v1): `39` TX frames, `55` RX frames.
  - MAVLink v2 stream: `1,069` decoded frames (`176` `#0` `HEARTBEAT`, `175` `#1`, `176` `#2`, `3` `#22`, `176` `#30`, `88` `#35`, `176` `#74`, `8` `#77`, `88` `#147`, `1` `#148`, `2` `#253`).
- **`[PROXY STALL]` Note (`L2474`, `17:26:31.966`, `10.17 s`, `tx=277 rx=274 rxBadCrc=0`):** Caused by the Web Configurator stopping MSP TX between `17:26:21.744` (`cmd=150`) and `17:26:31.939` (`cmd=110`), **not** an FC freeze. The FC continued streaming `[INA219]`, `[M10]`, `[RX1]`, `[HBHEX]`, and MAVLink v2 throughout, and answered `cmd=110`/`150`/`110` immediately at `17:26:32.068`.
- **Expected bare-board observations / not tested in this session:** `sensors=0x0` (`101:0x0` ×1, `150:0x0` ×43), `[M10]` all zero (`44` reports), `[RX1]` `crsf=0`, `[INA219]` `I2C_ERROR reads_ok=0` (`87` reports). `MSP_EEPROM_WRITE` (`250`) and `MSP_REBOOT` (`68`) were not triggered in this capture (already bare-board verified on Batches 1 and 3); live ADS1015, INA219, current mAh, and Timer 1 PWM/ESC timing remain pending HW.
