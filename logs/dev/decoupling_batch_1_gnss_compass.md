# Hardware Decoupling — Batch 1 Verification Log (GNSS & Compass)

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (`master` untouched)
- **Base Commit:** `03b404a12` (`write unit tests` — TDD Step 1 complete)
- **Batch 1 Commits:** `03ef5e387`, `0ed2f6422`, `cdb351985`, `73be913e0`, `d6b00b57f`, `7741004bc`, `71a8e5dbd`, `14bae5f0d`, `4418b0868`
- **Scope:** Batch 1 only (GNSS & Compass: `ARIES_GPS`, `ARIES_MAG`, `gps.c`, `pg/gps.c`, `bus_i2c_busdev.c`, `compass_ist8310.c`, `compass_lis3mdl.c`, `config.c`, `device_registry.mk`, `scripts/build_aries.py`). Batches 2–4 production code untouched; Batch 5 (USB bridge, SPI3 logger, LED0, Timer 2 `PA22` freeze blink) frozen.

---

## 1. High-Level Executive Overview & Silicon Context

Batch 1 decouples GNSS (`m10_ubx`, `ublox_auto`, `none`) and compass (`ist8310`, `lis3mdl`, `none`) selection from the monolithic `ARIES_M10_GPS_BENCH` flag into a declarative per-slot registry (`src/platform/ARIES/mk/device_registry.mk`) with a thin CLI wrapper (`scripts/build_aries.py`), while isolating each discovered defect in its own revertable `BEHAVIOR_FIX(<ID>)` commit.

Silicon invariants preserved throughout:
- RV32IM only (`0` compressed RVC opcodes, `0` M-ext, `0` HW-FP, `0` double-precision float helpers).
- In-SRAM execution at `0x00202000` within `247,808 B` (`_end <= 0x0023E800`).
- `CONFIG_IN_RAM` with `eepromData == 8,192 B` inside `.noinit` and `_stack_size == 8,192 B`.
- `H19` MMIO `INTR_CTRL.INTR_EN` atomics intact (`0` runtime CSR toggling).
- Single-driver compass linking retained so unselected drivers never bloat SRAM.

Triple-reference consultation completed prior to implementation:
- VEGA SDK: `lib/vega-sdk/vega-sdk/bsp/include/i2c.h`
- STM32 reference: `src/platform/STM32/bus_i2c_stm32f4xx.c`
- ESP32 reference: `src/platform/ESP32/bus_i2c_esp32.c`

---

## 2. Unit Test Design Rationales

- **Pure decoupling & CLI registry (`aries_batch1_decoupling_unittest.py`, `7/7 PASS`; `aries_batch1_build_gate_unittest.py`, `4/4 PASS`):** Verifies independent slot pairings (`m10_ubx`+`lis3mdl`, `none`+`ist8310`, `ublox_auto`+`ist8310`), fail-fast rejection of invalid slot names and non-boolean `ARIES_M10_GPS_BENCH=2` (`GNSS-MAG-01`), zero `ARIES_M10_GPS_BENCH` leakage in `src/main/io/gps.c` and `src/main/pg/gps.c`, and `scripts/build_aries.py --list`/`--dry-run`.
- **Real-seam IST8310 + `bus_i2c_busdev.c` + `bus_i2c_aries.c` (`aries_batch1_ist8310_contract_unittest.cc`, `9/9 PASS`):** Exercises real `asyncSeq`/`asyncFailed` state lifetimes without an always-idle `busBusy()` mock. Covers `GNSS-MAG-04` (explicit `0x1E` blocks `0x0E`), `GNSS-MAG-05` (X×3, -Y×3, Z×3), `GNSS-MAG-06` (single `STAT1` or `DATA` NACK recovers cleanly), `B1-NEW-01` (idle `asyncSeq == 0` isolated from sibling `I2C0` NACK), and `B1-NEW-02` (re-init mid-`STATE_READ_DATA` resets FSM so `DRDY=0` emits no stale sample — decoupled from `GNSS-MAG-06` in `14bae5f0d` so both fixes remain independently guarded).
- **LIS3MDL write-failure contract (`aries_batch1_lis3mdl_contract_unittest.cc`, `6/6 PASS`):** Injects NACK on each of the 5 init register writes (`GNSS-MAG-07`) and verifies immediate `false` return without `delay(100)` or false `SENSOR_MAG`.
- **Warm-boot config preservation (`aries_batch1_config_coupling_unittest.cc`, `5/5 PASS`; `aries_dual_usb_boot_unittest.cc`, `5/5 PASS`; `aries_m10_mavlink_boot_unittest.cc`, `9/9 PASS`):** Verifies valid user `gps_baud`/`autoConfig`/RC settings survive warm boot (`GNSS-MAG-03`) while conflicting `UART0`/`NONE`/disabled-feature/inverted-RX profiles still auto-recover cleanly.
- **Real GNSS log replay (`aries_batch1_gps_replay_unittest.cc`, `12/12 PASS`; `aries_m10_gps_startup_unittest.cc`, `3/3 PASS`):** Replays all 10 curated Batch 1 logs (5 binary `HEX` MSP captures + 5 `TEXT` `[NAV-PVT]` captures) plus 200-frame fuzz, `millis()` 32-bit wraparound, negative hemispheres, and duplicate `iTOW`. `4418b0868` passes `GPS_FIXED_STREAM_NO_AUTOCONFIG=1` to both `unit/target.h` host suites because `unit/target.h` does not derive it from `ARIES_M10_GPS_BENCH=1`.

---

## 3. Code Implementation Rationales (Separate Revertable Commits)

| Commit | Kind | Files | Rationale |
| :--- | :--- | :--- | :--- |
| `03ef5e387` | Pure refactor | `src/platform/ARIES/mk/device_registry.mk`, `ARIES.mk`, `target.mk`, `ARIESV3/target.h`, `aries_probe.{h,c}`, `src/main/io/gps.c`, `src/main/pg/gps.c`, `src/main/target/common_post.h`, `src/main/config/config.c`, `scripts/build_aries.py` | Declarative `ARIES_GPS` (`none`, `m10_ubx`, `ublox_auto`) and `ARIES_MAG` (`none`, `lis3mdl`, `ist8310`) registry with legacy `ARIES_M10_GPS_BENCH` alias, generic capability macros (`GPS_FIXED_STREAM_NO_AUTOCONFIG`, `ARIES_GPS_PROBE_STATS`, `ARIES_GPS_BENCH_RECOVERY`, `GPS_MINIMAL_UBLOX_ONLY`), and CLI wrapper reading choices directly from `device_registry.mk`. Zero Batch 5 edits. |
| `0ed2f6422` | `BEHAVIOR_FIX(GNSS-MAG-01)` | `src/platform/ARIES/mk/ARIES.mk` | Reject non-boolean `ARIES_M10_GPS_BENCH` values outside `{0,1}` with `$(error ...)` to eliminate Make/C disagreement. |
| `cdb351985` | `BEHAVIOR_FIX(GNSS-MAG-06)` | `src/main/drivers/bus_i2c_busdev.c` | Clear `asyncSeq = 0U` and `asyncFailed = false` once `!busStillBusy` delivers the completion result, eliminating permanent `ist8310Read()` lockup after one transient NACK. |
| `73be913e0` | `BEHAVIOR_FIX(B1-NEW-02)` | `src/main/drivers/compass/compass_ist8310.c` | Promote static `buf/status/retries/pendingSample/state` to file scope (`ist8310*`) and reset FSM fields in `ist8310Init()`. |
| `d6b00b57f` | `BEHAVIOR_FIX(GNSS-MAG-07)` | `src/main/drivers/compass/compass_lis3mdl.c` | Check all 5 `busWriteRegister()` return values during init; return `false` immediately without `delay(100)` on failure. |
| `7741004bc` | `BEHAVIOR_FIX(GNSS-MAG-03)` | `src/main/config/config.c` | Guard bench GPS/RX reclaim with `needsBenchReclaim` (`ARIES_BENCH_AUTO_RECOVER > 0`, `!isSerialConfigValid()`, disabled `FEATURE_GPS`/`FEATURE_RX_SERIAL`, `NONE`/USB-port conflict, `serialrx_inverted`, `halfDuplex`) so valid saved user settings survive warm boots. |
| `71a8e5dbd` | `BEHAVIOR_FIX(B1-NEW-01)` | `src/main/drivers/bus_i2c_busdev.c` | On `ARIES`, when `error != NULL && asyncSeq == 0U`, clear `*error = false` and return `i2cBusy(busDev, NULL)` so idle devices are never poisoned by sibling `I2C0` NACKs. |
| `14bae5f0d` | Test update | `src/test/unit/aries_batch1_ist8310_contract_unittest.cc` | Stop mid-`STATE_READ_DATA` rather than relying on `GNSS-MAG-06` lockup so `B1-NEW-02` remains independently regression-guarded. |
| `4418b0868` | Test build | `src/test/Makefile` | Supply `GPS_FIXED_STREAM_NO_AUTOCONFIG=1` to `aries_m10_gps_startup_unittest` and `aries_batch1_gps_replay_unittest` (which include `src/test/unit/target.h`). |

---

## 4. Expected vs. Actual Outputs

### 4.1 Host Verification
- **Batch 1 C++ & boot suites:** `aries_batch1_gps_replay_unittest` (`12/12`), `aries_m10_gps_startup_unittest` (`3/3`), `aries_batch1_ist8310_contract_unittest` (`9/9`), `aries_batch1_lis3mdl_contract_unittest` (`6/6`), `aries_batch1_config_coupling_unittest` (`5/5`), `aries_dual_usb_boot_unittest` (`5/5`), `aries_m10_mavlink_boot_unittest` (`9/9`), `aries_phase6_i2c_sensors_unittest` (`18/18`) — **all PASS**.
- **Batch 1 & proxy Python suites:** `aries_batch1_build_gate_unittest.py` (`4/4`), `aries_batch1_decoupling_unittest.py` (`7/7`), `aries_build_verify_script_unittest.py` (`6/6`), `aries_phase8_bench_unittest.py` (`31/31`), `aries_com_proxy_unittest.py` (`14/14`) — **`62/62` PASS**.
- **Full 72-suite C++ sweep (`run_host_baseline.py --batch all --cov --shuffle --jobs 6`):**
  - `63` C++ suites PASS under `--gtest_shuffle` (`866` tests).
  - `3` pre-existing order-sensitive suites PASS in normal order (`39` tests): `compass_ist8310_unittest` (`12/12`), `aries_rx_no_gyro_scheduler_unittest` (`7/7`), `scheduler_unittest` (`20/20`).
  - **Combined non-Batch-2/3/4-RED total:** **`66 / 66` suites (`905 / 905` tests PASS, `0` regressions vs. `869` baseline + `36` new passing tests)**.
  - `6` untouched Batch 2/3/4 TDD Step 1 suites retain their expected-RED defect contracts (`38` PASS / `17` expected-RED: `baro` 4/4, `imu` 5/3, `mavlink` 24/1, `sbus` 1/1, `battery` 1/7, `pwm` 3/1).
  - Python baseline set: `5 / 6` PASS (`70` tests; `aries_phase10_artifact_unittest.py` `16` expected missing archived `phase_10` deliverables).
- **Note:** Initial non-`--cov` `run_host_baseline.py` run failed to link against cached `--coverage` objects in `/tmp/aries-host-obj`; re-running with `--cov` resolved all build errors (`make_rc: 0`).

### 4.2 RISC-V Firmware Matrix (Baseline vs. Post-Batch-1)

| Profile | Baseline `.bin` / SRAM | Post-B1 `.bin` / SRAM | Delta (`.bin` / SRAM) | `.pg_registry` | `_end` | Object Check | Audits |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| **`bench_plain`** | `131,232` / `163,802 B` | `131,264` / `163,834 B` | `+32` / `+32 B` | `1,120 B` (`0`) | `0x0022a000` | `compass_lis3mdl.c` only | `11/11` ELF, `10/10` audit |
| **`mavlink_only`** | `121,132` / `155,274 B` | `121,164` / `155,306 B` | `+32` / `+32 B` | `1,148 B` (`0`) | `0x00227eb0` | `compass_lis3mdl.c` only | `11/11` ELF, `10/10` audit |
| **Swap `m10_ubx+lis3mdl`** | *(new)* | `145,348` / `178,922 B` | — | — | `0x0022daf0` | `io/gps.o` + `compass_lis3mdl.o`; no `ist8310` | `10/10` audit |
| **Swap `none+ist8310`** | *(new)* | `131,452` / `164,038 B` | — | `1,120 B` | `0x0022a0d0` | `compass_ist8310.o`; no `io/gps.o`/`lis3mdl` | `10/10` audit |
| **Swap `ublox_auto+ist8310`** | *(new)* | `145,504` / `179,086 B` | — | — | `0x0022db90` | `io/gps.o` + `compass_ist8310.o`; no `lis3mdl` | `10/10` audit |
| **`combined_dual_usb_full`** *(shipped)* | `175,232` / `213,114 B` | **`175,300` / `213,190 B`** | **`+68` / `+76 B`** | `1,176 B` (`0`) | `0x002360d0` | `io/gps.o` + `compass_ist8310.o`; no `lis3mdl` | `12/12` ELF, `10/10` audit |

### 4.3 Combined ELF Symbol Diff vs. Baseline
- Defined symbols (`nm -S --defined-only`): **`1,293 -> 1,293`** (zero unexpected symbols).
- Renamed statics (`B1-NEW-02`): `buf.1`/`pendingSample.0`/`retries.2`/`state.4`/`status.3` -> `ist8310Buf`/`ist8310PendingSample`/`ist8310Retries`/`ist8310State`/`ist8310Status` (plus `CSWTCH.89 -> CSWTCH.90`).
- Only 3 changed function sizes: `busBusy` (`256 -> 236 B`, `-20 B`), `ensureUsbBenchTelemetryConfig` (`128 -> 200 B`, `+72 B`), `ist8310Init` (`124 -> 140 B`, `+16 B`). Net: `+68 B` — exact match to `.bin` delta!
- Staged artifact: `tempfiles/phase_decoupling_b1/betaflight_ARIESV3.bin` (`175,300 B`, SHA-256 `89e51513628be0229dcac98f596379554edb2a358a7bcfebbc48d454cbad1f03`).

---

## 5. 10-Point Silicon Invariant Audit Results (`combined_dual_usb_full`)

1. Git Branch Check: **PASS** (`optimization/hardware-decoupling`)
2. Target ELF Existence: **PASS** (`obj/main/betaflight_ARIESV3.elf`)
3. Total Binary Footprint: **PASS** (`213,190 / 247,808 B`, headroom `34,618 B`)
4. Execution Origin: **PASS** (`0x00202000`)
5. Compressed Opcode (RVC) / M-ext / FPU: **PASS** (`0` detected)
6. Float Math Precision: **PASS** (`0` double-precision float helpers)
7. Trap Vector Alignment: **PASS** (`0x00202140`, 64-byte aligned)
8. PG Registry Bounds: **PASS** (`1,176 B`, `0 B` delta)
9. SRAM Upper Bound Ceiling: **PASS** (`_end = 0x002360d0 <= 0x0023E800`)
10. Binary Output Check: **PASS** (`175,300 B` verified against ELF; `eepromData = 8,192 B`, `_stack_size = 0x2000`)

---

## 6. Retrospective & 0–10 Decision Scoring Rubric

| Decision | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| Declarative `device_registry.mk` + `build_aries.py` | 9.5/10 | Single source of truth for choices, strict allowlist rejection, independent GPS/MAG pairing, zero vendor leakage in `src/main/`. |
| Separate `BEHAVIOR_FIX(<ID>)` commits (`GNSS-MAG-01/03/06/07`, `B1-NEW-01/02`) | 9.5/10 | Every behavioral change is individually `git revert`-able and proven by a real-seam test; `nm` diff shows zero collateral changes. |
| Exact `+68 B` symbol-level audit against baseline | 10/10 | `1,293 -> 1,293` symbols, only the 3 intended functions changed size (`-20 + 72 + 16 = +68 B`). |
| Full host sweep with `--gtest_shuffle` | 9/10 | Caught zero Batch 1 regressions and surfaced 3 pre-existing order-sensitive legacy test suites honestly. |

- **What went well:** Clean separation of refactor vs. 6 isolated bug fixes; every build matrix permutation (including cross-driver swaps) passed `build_verify.sh` with `0` RVC and minimal `+68 B` combined delta.
- **What could be better:** Full peripheral silicon checks (live `[M10]` `NAV-PVT`, `IST8310`/`INA219` `I2C0` disturbance recovery, `ER8` CRSF, and `GNSS-MAG-03` GPS-tab Save/Reboot) remain pending until peripherals are reconnected. The 3 legacy order-sensitive host suites should eventually clean up their shared mock globals.
- **Key lesson:** `src/test/unit/target.h` diverges from `ARIESV3/target.h` for derived capability macros like `GPS_FIXED_STREAM_NO_AUTOCONFIG`, and fixing `GNSS-MAG-06` exposed how `B1-NEW-02`'s original test setup depended on the old lockup.

---

## 7. Bare-Board Physical Silicon Capture (`com9_20261221_162639_proxy.log`)

- **Capture:** `tempfiles/com9_20261221_162639_proxy.log` (`5,830` lines, `16:26:39.377 → 16:28:21.552`, `102.2 s`, bare ARIES v3.0 board with no external M10/IST8310/INA219/ER8/IMU/baro attached).
- **Verified Build:** `MSP_BUILD_INFO` confirmed `Dec 21 2026 16:12:40`, commit `4418b08` (`ARV3` / `ARIESV3`) across both boots.
- **Health (`44/44` `[DECODED HBHEX]` samples, `ok=1`):**
  - Boot 1 (`ms 2013..66993`, `33` samples): `maxLoopUs = 2,638 µs`, `minSp = 0x00235D50`, `i2c0Err = 32..1,381`.
  - Boot 2 (`ms 2008..28605`, `11` samples): `maxLoopUs = 2,327 µs`, `minSp = 0x00235DA0`, `i2c0Err = 32..584`.
  - `0` `[BAD CRC]`, `0` `[T2FRZ]`, `0` `[TRAP]`, `0` `[PANIC]`, `0` `[STALL]`, `0` `[STRAY 0x02]`, `u1Err=0`, `u2Err=0`, `i2c2Err=0`, `spi3=0`.
- **Dual-USB & Save/Reboot:** `617` WS TX MSP commands + `~1,162` MAVLink v2 frames (`#0`, `#1`, `#2`, `#22`, `#30`, `#35`, `#74`, `#77`, `#147`, `#148`, `#253`). Aircraft Name (`"jghjghjghj"`), Pilot Name (`"gfgf"`), `FEATURE` (`88044010`), `RX_CONFIG`, and `ADVANCED_CONFIG` saved via `MSP_EEPROM_WRITE` (`250`) + `MSP_REBOOT` (`68`) and persisted identically after reboot (`~1 s`).
- **Expected bare-board observations:** `[M10]` stayed `rx=0 nav=0 fix=0 sats=0` (`sensors=0x0`); `[INA219]` reported `I2C_ERROR reads_ok=0` with `~20.8/s` `i2c0Err` NACKs from unbacked `50 ms` polling (candidate backoff in Batch 4); `[RX1]` showed floating-pin noise (`rx=527 crsf=0`) and `task=573` from `20 Hz` `rx.c:1129` loss/failsafe ticks; `9` normal `[MSP REJECT]` replies for compiled-out features (`MSP2_GET_TEXT`, `MSP_SET_RTC`, `MSP_BEEPER_CONFIG`/`SET_BEEPER_CONFIG`, `MSP2_CLI_SETTING`). `MSP_SET_GPS_CONFIG` (`223`) was not exercised in this capture.
