# Optimization Audit 06: 10-Phase Optimization & NIDAR Autonomous Implementation Plan

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Prerequisite Audits:** [`01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md), [`02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md), [`03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md), [`04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md), [`05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md`](05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md)
- **Competition Spec & Target Baseline:** [`NIDAR-26-27-Rulebook-Ver_2_2.pdf`](../NIDAR-26-27-Rulebook-Ver_2_2.pdf) (`§8.32–8.46`, `PDF pp. 18–19, 26–28, 38–43, 49–50`), `ARIESV3` clean release baseline = **`229,500 B`** (`18,308 B` free below `247,808 B` / `242.0 KB`, [`phase_19h_uart_i2c_accuracy_remediation.md#L75`](../../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75)), `ARIES_PROBE_DEBUG=1` baseline = **`242,400 B`** (`5,408 B` free, [`betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf)).
- **Protocol Constraint:** Follow strict 4-step TDD (`unit test -> user approval -> implement -> verify`), `0` RVC / `0` `__df*` / `<= 242 KB` ELF audits (`build_verify.sh`, `aries_elf_invariants_unittest.py`), VM no-auto-flash workflow (`cp` `.bin` to `tempfiles/` + build briefing), and per-phase [`logs/dev/`](../../logs/dev) reports.

---

## 2. 10-Phase Roadmap Overview

* **Phases 1–2 (Setup & Tooling):** Resolve external hardware/BOM prerequisites (`RF-05`, `RF-07`, `YF-01..08`), fix `SPI3` address definitions, upgrade [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py) (`0 B` FC SRAM), and shrink `ARIES_PROBE_DEBUG=1` to a thin `~1.2–2.2 KB` proxy-backed probe (`0 B` impact on clean builds; `-10.7..11.7 KB` saved in probe builds).
* **Phases 3–5 (Non-Overlapping SRAM Recovery):** Reclaim **`89.5–117.0 KB`** (`Lean-MSP` Bench+Flight) or **`94.7–122.2 KB`** (`MAVLink-Only` Flight) via compiler/macro/math cuts, 1-profile PG + `EEPROM_SIZE 4096` + Quad-X `mixTable`, and CLI/MSP/stack build splitting.
* **Phases 6–10 (NIDAR Ver 2.2 Autonomous Bringup):** Add non-blocking `I2C`/sensors/battery (`+2.5–4.5 KB`), `PPM` RC + `ESC` alignment + `10 Hz UBX-NAV-PVT` (`+2.5–4.5 KB`), lean single-float MAVLink + 5-WP GCS (`+3.0–6.0 KB`), `25–50 Hz` `AltHold`/`PosHold`/`5-WP`/`RTL`/failsafes (`+7.0–11.0 KB`), and async `SPI3` `AT25SF161` §8.39 logging + `4C`/`4D` flight validation (`+1.5–3.5 KB`).

---

## 3. Detailed Phase Specifications & Targets

### Phase 1 — Setup: Whitelisted BOM Bench Verification, Pin Matrix Lock & Build Guards
- **Target:** Close [`[PENDING CONFIRMATION 1..5]`](03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md#L4) before changing `src/`, lock wiring, and fix header/audit prerequisites:
  1. Bench-test **`RD S-Series ESC 25A`** (`PWM` `1100–1900 us` `50 Hz` vs `400 Hz`, external `5V` BEC + cap, `RF-07`), confirm `REC BT-101` **`PPM`** (`RF-01`/`RF-02`) vs `TARANG-RC` pinout, verify chosen PDB `<= 3.3V` sense divider (`J10_2/4`, `YF-06`), select non-Chinese `3.3V` Barometer (`YF-05`) + BOM country-of-origin log (`§8.42–8.43`), and confirm `§8.30` prop guards.
  2. Define explicit `THEJAS32_SPI3_BASE 0x10200200UL` alongside `0x10200100UL` in [`bsp_thejas32.h#L36`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L36) (`RF-05`, matching [`platform.h#L26`](../../lib/vega-bsp/thejas32/include/platform.h#L26)).
  3. Permit the active optimization branch in [`build_verify.sh#L20`](../../src/test/unit/aries/build_verify.sh#L20) and record baseline host (`32/32`) + ELF (`10/10`) pass.
- **Measurable Delta:** **`0 B`** (`Clean = 229,500 B`, `PROBE=1 = 242,400 B`).
- **Exit Criteria:** All `[PENDING CONFIRMATION]` items signed off; `0x10200200UL` constant verified by unit test; `10/10` build audit passes on branch.

### Phase 2 — Setup: Smart Host-Proxy Offload & Thin Silicon Debug Probe (`05` Recipe)
- **Target:** Implement [`05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md`](05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md):
  1. Upgrade [`scripts/com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py#L132-L153) (`0 B` FC SRAM) with MSPv1/v2 CRC checking, `$M!`/`$X!` rejection alerts, `> 2.2 s` stall auto-dump with host `deque(maxlen=64)` wire history, and decoder for [`MSP_DEBUG`](../../src/main/msp/msp.c#L855) (`debug[0..7]`) / `[HBHEX]` / `[T2FRZ]`.
  2. Delete closed `Erratum 15`/PWM/`UART0`-ISR/`SiliconLab` tracers and `ariesProbeDumpReport()` (`4,268 B`) from [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) and inline hook sites; add `mtval` + `ra` into always-on [`handle_trap_panic()`](../../src/platform/ARIES/system.c#L276-L296) (`< 80 B`); keep only `~1.2–2.2 KB` thin core (`Timer 2` Deadman, `debug[0..7]` / off-USB error counters, `0xA5A5A5A5U` stack watermark) behind `ARIES_PROBE_DEBUG ?= 0`.
- **Measurable Delta:** **`0 B` clean (`PROBE=0 = 229,500 B`)**; **`-10.7 .. -11.7 KB` on `PROBE=1`** (`242,400 B -> ~229.5–231.7 KB`).
- **Exit Criteria:** `aries_target_config_unittest`, `aries_elf_invariants_unittest`, `32+` suites pass; proxy captures simulated MSP stall + `[HBHEX]` on bench.

### Phase 3 — Compiler/Linker Flags, `common_pre.h` `#undef`s & Dead Code/Math Elimination
- **Target:** Apply [`04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md) zero-feature-loss optimizations without dropping CLI/MSP yet:
  1. Enable `-msave-restore -fno-jump-tables` (with `-mno-save-restore` on ISR `system.c`/`pwm_motor_aries.c`) + `-flto-partition=one` in [`ARIES.mk#L93-L95,L244-L254`](../../src/platform/ARIES/mk/ARIES.mk#L93-L95).
  2. Add `#undef`s in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) for forgotten [`common_pre.h#L355-L441`](../../src/main/target/common_pre.h#L355-L441) racing/info macros (`USE_D_MAX`, `USE_ITERM_RELAX`, `USE_THROTTLE_BOOST`, `USE_THRUST_LINEARIZATION`, `USE_RC_SMOOTHING_FILTER`, `USE_DYN_LPF`, `USE_GYRO_LPF2`, `USE_BOARD_INFO`, `USE_CRAFTNAME_MSGS`, etc.) + keep `1` RC rate curve (`rc.c#L176-L250`; guard `pid_init.c#L297` & `rc.c#L617` if disabling `USE_FEEDFORWARD`).
  3. Convert [`millis()`](../../src/platform/ARIES/system.c#L169) to pure 32-bit math (eliminates `__udivdi3` `1,476 B`), prune unused `__atomic_*_4` shims (`stub_drivers.c#L43-L129` `1,320 B`, align `test_06`), shrink `UART1/2` TX rings (`1024 -> 128 B`, `1,792 B`), prune `simplified_tuning`/`accgyro_mpu`/`chirp`/`vtx_table`/`dshot` in [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk).
- **Measurable Gain (Non-Overlapping on Kept Code):** **`-17,300 .. -20,300 .. -23,300 B`** (`Clean -> 206.2..212.2 KB`; plus `~6.4 KB` extra temporary bench saving on still-present CLI/MSP).
- **Exit Criteria:** Disassembly confirms **`0` RVC**, **`0` M-ext** in `save-restore.o`/ELF, **0 `__udivdi3` in `system.o`**, Configurator connects cleanly, 1 kHz gyro/motor tests pass on silicon.

### Phase 4 — Parameter Group (`1` Profile, `EEPROM_SIZE 4096`) & Quad-X Mixer Rewrite
- **Target:** Reclaim static `.noinit`/`.bss`/mixer bloat:
  1. Override `PID_PROFILE_COUNT 1`, `CONTROL_RATE_PROFILE_COUNT 1`, `BATTERY_PROFILE_COUNT 1`, reduce `MAX_MODE_ACTIVATION_CONDITION_COUNT` ([`rc_modes.h#L99`](../../src/main/fc/rc_modes.h#L99)), and exclude [`rc_adjustments.c`](../../src/main/fc/rc_adjustments.c) (`~3.3 KB` + PG `.bss`).
  2. Verify serialized PG size `< 1,600 B` and lower [`target.h#L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L183) & [`config.h#L49`](../../src/platform/ARIES/target/ARIESV3/config.h#L49) `EEPROM_SIZE` from `8192 -> 4096 B` (`Lean-MSP`, `+4,096 B` `.noinit`) or `2048 B`/flat packed struct (`MAVLink-only`).
  3. Rewrite [`mixTable()`](../../src/main/flight/mixer.c#L707) (`6,368 B`) + [`initEscEndpoints()`](../../src/main/flight/mixer.c#L452) into a dedicated Quad-X mixer (`~600–1,000 B`).
- **Measurable Gain:** **`-12,900 .. -14,100 .. -15,300 B`** (`Lean-MSP`) / **`-15,400 .. -16,600 .. -17,800 B`** (`MAVLink-only`).
- **Exit Criteria:** `CONFIG` save/restore & reboot CRC host + silicon tests pass; Quad-X mixer outputs verified identical to `mixTable` on unit test grid (`M1..M4` motor slider check).

### Phase 5 — Bench/Flight Build Split (`CLI` / `MSP` Pruning) & `.stack` Sizing
- **Target:** Separate **`ARIES_FLIGHT_MODE`** profiles in [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk) & [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h):
  1. **Bench Mode:** Keeps `CLI` + `MSP` (`~184–195 KB` w/ Phases 3–4) for PID/CLI tuning.
  2. **Flight Mode (`LEAN_MSP` vs `MAVLINK_ONLY`):** `#undef USE_CLI` (`-40–50 KB` incl. `__umoddi3` `1,232 B`, `strtoll`, `valueTable`, `thejas32_reent` `240 B`), trim `MSP` to essential Configurator handshake (`~3–4 KB`, saving `19–22 KB`) or drop `USE_MSP` (`22–25 KB`), and optionally trim `.stack` (`8 KB -> 4–5 KB` or boot-exit relocation to `0x0023E800` [`aries_v3.ld#L138`](../../src/platform/ARIES/link/aries_v3.ld#L138), `0..6,144 B`).
- **Measurable Gain:** **`-59,300 .. -68,872 .. -78,444 B`** (`Lean-MSP`) / **`-62,000 .. -71,572 .. -81,144 B`** (`MAVLink-only`).
- **Running Core Floor After Phase 5 (`Clean PROBE=0`):** **`112.5 .. 126.2 .. 140.0 KB`** (`Lean-MSP`, `+107.8..135.4 KB` free) or **`107.3 .. 121.0 .. 134.8 KB`** (`MAVLink-only`, `+113.0..140.6 KB` free).
- **Exit Criteria:** Both `LEAN_MSP` and `MAVLINK_ONLY` binaries pass `0` RVC, `0` `__df*`, and verified stack watermark check (`USE_STACK_CHECK`).

### Phase 6 — Non-Blocking `I2C` (`_REG8`), `ADS1015` Battery Telemetry (`U9`), Baro & Compass
- **Target:** Bring up `I2C0` & `I2C2` sensors without blocking loops (`YF-04`, `YF-05`, `YF-06`):
  1. Implement bounded-timeout non-blocking `_REG8` I2C state-machine driver on [`THEJAS32_I2C(0)`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L37) (`J10_10/12`) & [`THEJAS32_I2C(2)`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L43) (`0x10001000`).
  2. Add split-tick [`ADS1015`](../../lib/vega-bsp/cores/arduino/wiring_analog.h#L24-L47) (`0x48` on `I2C2`) battery `V`/`I` driver (`10–50 Hz`), resolving `ARMING_DISABLED_BATTERY` with scaled PDB divider (`<= 3.3V`).
  3. Add non-Chinese `3.3V` Barometer (`BMP280`/`BMP388`/`DPS310`) + built-in GNSS Compass (`LIS3MDLTR` / `IST8310`) on `I2C0`, staggered across scheduler ticks.
- **Measurable Addition:** **`+2,500 .. +3,500 .. +4,500 B`**.
- **Exit Criteria:** Silicon capture proves `0x48` `ADS1015` ACK (`V_BAT` matches multimeter `±0.1V`), live Baro altitude noise `< ±0.3 m` static, 3-axis Compass tilt-compensated yaw stable, `I2C` fault timeout never hangs `1 kHz` loop.

### Phase 7 — `PPM` RC Input (or Combined `TARANG`), ESC PWM Alignment & `10 Hz UBX-NAV-PVT` GNSS
- **Target:** Resolve `RF-01`, `RF-02`, `RF-07`, and `YF-03` on hardware headers:
  1. Implement Bank 1 `EXTI` edge-capture **`PPM`** RC driver (`PA16..21` / `PA25..31`, keeping Bank 0 `PA0` isolated per `Erratum 6`) for `REC BT-101` (or single-UART `TARANG` RC+MAVLink if confirmed).
  2. Align [`target.h#L246`](../../src/platform/ARIES/target/ARIESV3/target.h#L246) / [`pwm_motor_aries.c#L380`](../../src/platform/ARIES/pwm_motor_aries.c#L380) PWM rate & endpoints (`1100–1900 us` / `50–400 Hz`) with Phase 1 bench findings for `RD S-Series ESC 25A`.
  3. Implement lean UBX parser on [`UART2`](../../src/platform/ARIES/target/ARIESV3/target.h#L238-L240) (`J5_1/2` @ `38400/57600`) sending CFG commands to disable NMEA and stream only **`10 Hz UBX-NAV-PVT`** (`100 B`/frame, [`gps.c#L2194-L2228`](../../src/main/io/gps.c#L2194-L2228), zero 64-bit `__divdi3`).
- **Measurable Addition:** **`+2,500 .. +3,500 .. +4,500 B`**.
- **Exit Criteria:** `0` UART2 `OE`/`FE` errors over 10-min `UBX-NAV-PVT` soak; live RC sticks & arm switch respond cleanly via `PPM`; motors spin smoothly on prop-off ESC calibration test.

### Phase 8 — Lean `MAVLink` v2 Telemetry, `MISSION_ITEM_INT` 5-WP Upload & GCS Integration
- **Target:** Achieve full Phase 4D Criterion #5 (`100/600` marks) via [`TARANG TELE 86520`](https://enercomp.in/tarang-tele-86520) on [`UART1`](../../src/platform/ARIES/target/ARIESV3/target.h#L232-L235) (`J2_13/15`, `57600` baud) without `mavlink.c#L412` double-float leaks (`RF-04`, `RF-06`):
  1. Implement single-precision lean MAVLink v2 framing (`HEARTBEAT`, `SYS_STATUS` battery, `ATTITUDE`, `GPS_RAW_INT`, `GLOBAL_POSITION_INT`, `MISSION_CURRENT`, `COMMAND_LONG` Arm/Mode/RTL/Abort).
  2. Implement `MISSION_COUNT` / `MISSION_ITEM_INT` / `MISSION_REQUEST_LIST` / `MISSION_ACK` for `5–10` waypoints stored cleanly in SRAM/PG.
- **Measurable Addition:** **`+3,000 .. +4,500 .. +6,000 B`**.
- **Exit Criteria:** `0` `__df*` helpers verified (`build_verify.sh` Audit 6); **Mission Planner / QGroundControl** connects over `TARANG` wireless link, displays attitude/GPS/mode/battery, and uploads/verifies a `5`-waypoint mission cleanly.

### Phase 9 — `25–50 Hz` Assisted Modes, Autonomous `5-WP` Mission, `RTL` & Failsafes
- **Target:** Close the `420/600`-mark navigation gap (`§8.35`, `§8.41`, `§8.44`, `Rulebook p. 22 / PDF p. 27`):
  1. Implement compact single-float state estimator (IMU + Baro Z + GNSS NED position/velocity) at `25–50 Hz` using `sin_approx` / `cos_approx` / `atan2_approx` (`0` double float).
  2. Implement **`AltHold` (`±1 m`, `30 s`)**, **`PosHold` (`±3 m`, `30 s`)**, **`5`-Waypoint sequencer** (`>= 5 s` hold per WP, zero manual intervention), **`RTL` + autonomous descent/land**, and failsafes (`low battery`, `RC/GCS loss`, `GNSS loss`, `excess angle`, `abort`).
- **Measurable Addition:** **`+7,000 .. +9,000 .. +11,000 B`**.
- **Exit Criteria:** Host SITL/unit verification across wind/dropouts + tethered indoor `AltHold` + outdoor open-field `PosHold`, `5-WP`, and `RTL` rehearsal with measured peak loop WCET `< 600–650 us` (`> 35%` idle CPU headroom).

### Phase 10 — Async `SPI3` (`0x10200200`) §8.39 Flight Logger, Production Soak & `4C`/`4D` Signoff
- **Target:** Satisfy `§8.39` / `§8.46` (`PDF p. 19`) and finalize flight candidate:
  1. Implement bounded non-blocking `SPI3` (`0x10200200UL`) driver for spare upper sectors (`>= 512 KB` offset, protecting `0x000000..250KB` firmware region!) of onboard `U5` [`AT25SF161`](../../tempfiles/com6_proxy_20261204_214642.txt#L65) (`1f:86:01`) + proxy/MAVLink post-flight extractor.
  2. Lock clean `ARIES_PROBE_DEBUG=0` flight binary (`~123.8–169.5 KB`), verify non-Chinese BOM dossier (`§8.42–8.43`), pass all `32+` host tests + `10/10` ELF invariants + full simulated `4C` pre-flight & `4D` 5-WP + RTL rehearsal.
- **Measurable Addition:** **`+1,500 .. +2,500 .. +3,500 B`**.
- **Exit Criteria:** Flash sectors verify intact after reboot (`0` erase stalls in flight loop), final `.bin` within ceiling with **`+78–124 KB` free SRAM**, ready for NIDAR `4C`/`4D`.

---

## 4. Cumulative Worst / Average / Best Running Estimates (vs. `247,808 B` / `242.0 KB`)

### A. Lean Custom Stack + Lean MSP (`Bench+Flight`, Clean `PROBE=0`)

| Phase | Phase Delta (`Best / Avg / Worst`) | Worst Case *(vs `247,808 B`)* | Average Case *(vs `247,808 B`)* | Best Case *(vs `247,808 B`)* |
| :---: | :---: | :---: | :---: | :---: |
| **P1 (Setup)** | `0 B` | `229,500 B` (`+18.3 KB`) | `229,500 B` (`+18.3 KB`) | `229,500 B` (`+18.3 KB`) |
| **P2 (Thin Probe/Proxy)** | `0 B` *(`PROBE=1` `-10.7..-11.7 KB`)* | `229,500 B` (`+18.3 KB`) | `229,500 B` (`+18.3 KB`) | `229,500 B` (`+18.3 KB`) |
| **P3 (Flags/Macro/Math)** | `-23.3 / -20.3 / -17.3 KB` | `212,200 B` (`+35.6 KB`) | `209,200 B` (`+38.6 KB`) | `206,200 B` (`+41.6 KB`) |
| **P4 (PG/EEPROM/Mix)** | `-15.3 / -14.1 / -12.9 KB` | `199,300 B` (`+48.5 KB`) | `195,100 B` (`+52.7 KB`) | `190,900 B` (`+56.9 KB`) |
| **P5 (CLI/MSP Split + `.stack`)** | `-78.4 / -68.9 / -59.3 KB` | `140,000 B` (`+107.8 KB`) | `126,228 B` (`+121.6 KB`) | `112,456 B` (`+135.4 KB`) |
| **P6 (`I2C`/`ADS1015`/Baro/Mag)** | `+2.5 / +3.5 / +4.5 KB` | `144,500 B` (`+103.3 KB`) | `129,728 B` (`+118.1 KB`) | `114,956 B` (`+132.9 KB`) |
| **P7 (`PPM`/ESC/`UBX-NAV-PVT`)** | `+2.5 / +3.5 / +4.5 KB` | `149,000 B` (`+98.8 KB`) | `133,228 B` (`+114.6 KB`) | `117,456 B` (`+130.4 KB`) |
| **P8 (MAVLink + 5-WP GCS)** | `+3.0 / +4.5 / +6.0 KB` | `155,000 B` (`+92.8 KB`) | `137,728 B` (`+110.1 KB`) | `120,456 B` (`+127.4 KB`) |
| **P9 (Holds/5-WP/RTL/Failsafe)** | `+7.0 / +9.0 / +11.0 KB` | `166,000 B` (`+81.8 KB`) | `146,728 B` (`+101.1 KB`) | `127,456 B` (`+120.4 KB`) |
| **P10 (`SPI3` Logger + `4C`/`4D`)** | `+1.5 / +2.5 / +3.5 KB` | **`169,500 B` (`+78.3 KB`) ✅** | **`149,228 B` (`+98.6 KB`) ✅** | **`128,956 B` (`+118.9 KB`) ✅** |

### B. Final Phase 10 Envelope Across All Build Modes

| Final Build Variant (`After Phase 10`) | Worst Case *(Margin)* | Average Case *(Margin)* | Best Case *(Margin)* |
| :--- | :---: | :---: | :---: |
| **Lean-MSP Flight (`PROBE=0`)** | `169,500 B` (`+78,308 B`) ✅ | `149,228 B` (`+98,580 B`) ✅ | `128,956 B` (`+118,852 B`) ✅ |
| **Lean-MSP + Thin Probe (`PROBE=1`, `+1.2..2.2 KB`)** | `171,700 B` (`+76,108 B`) ✅ | `150,928 B` (`+96,880 B`) ✅ | `130,156 B` (`+117,652 B`) ✅ |
| **MAVLink-Only Flight (`PROBE=0`)** *(Drop `MSP`, `EEPROM 2048`)* | `164,300 B` (`+83,508 B`) ✅ | `144,028 B` (`+103,780 B`) ✅ | `123,756 B` (`+124,052 B`) ✅ |
| **MAVLink-Only + Thin Probe (`PROBE=1`, `+1.2..2.2 KB`)** | `166,500 B` (`+81,308 B`) ✅ | `145,728 B` (`+102,080 B`) ✅ | `124,956 B` (`+122,852 B`) ✅ |

---

## 5. Decision Scoring & Deep-Dive Critique (0 to 10)

| Planning Decision | Score (0–10) | Rationale |
| :--- | :---: | :--- |
| **Gating BOM/Proxy/Thin-Probe in Phases 1–2 Before Pruning** | **9.5/10** | Unlocks bench diagnostics (`-11 KB` in `PROBE=1`) and prevents writing drivers for unconfirmed ESC PWM, `TARANG`/`REC BT-101` wiring, or PDB divider voltages. |
| **Separating Non-Destructive Cuts (Phases 3–4) from CLI/MSP Split (Phase 5)** | **9.5/10** | Keeps full CLI + MSP functional during Phases 3–4 while freeing `~30–39 KB` (`+48–57 KB` total margin) before touching Configurator usability. |
| **Bringing Up I2C/Battery $\rightarrow$ RC/GNSS $\rightarrow$ MAVLink $\rightarrow$ Controls $\rightarrow$ `SPI3` Sequentially** | **9.5/10** | Isolates single-float/IRQ risk (`16550 FCR=0x00`, RV32I `100 MHz` WCET) one peripheral at a time under `10/10` ELF invariants and proxy captures. |

### Deep-Dive Critique
- **What Could Go Wrong if Misordered:** Enabling `position`/`GPS`/`MAVLink` before Phase 3–5 pruning immediately overflows `242 KB` SRAM, and skipping Phase 1 ESC/PDB/RC confirmation risks damaged ADCs (`> 3.3V`) or incompatible ESC PWM signaling.
- **Strongest Advantage of This Sequence:** Every single phase after Phase 2 stays at least `~35–120 KB` inside the `242 KB` SRAM ceiling — even with thin hardware probes enabled (`<= 171.7 KB` worst case at Phase 10).
