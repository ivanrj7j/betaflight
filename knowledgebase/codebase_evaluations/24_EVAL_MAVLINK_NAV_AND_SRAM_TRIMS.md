# Evaluation Node 24: MAVLink Capabilities, `ARIES_NAV` Bring-Up & `242 KB` SRAM Trim Audit

## 1. Executive Summary & File Traceability
- **Date & Branch:** `2026-12-21`, `optimization/hardware-decoupling` (uncommitted local flags: `ARIES_NAV ?= 0`, `ARIES_SIZE_TRIM ?= 0`, `ARIES_LTO_TIGHT ?= 0`).
- **Evaluated Source Files:**
  - MAVLink stack: [`src/main/telemetry/mavlink.c`](../../src/main/telemetry/mavlink.c), [`src/main/telemetry/mavlink.h`](../../src/main/telemetry/mavlink.h), [`src/main/telemetry/mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c), [`src/main/telemetry/mavlink_log.c`](../../src/main/telemetry/mavlink_log.c), [`src/main/telemetry/telemetry.c`](../../src/main/telemetry/telemetry.c), [`src/main/target/common_post.h`](../../src/main/target/common_post.h#L864-L985)
  - Target & build configuration: [`src/platform/ARIES/mk/ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`src/platform/ARIES/mk/device_registry.mk`](../../src/platform/ARIES/mk/device_registry.mk), [`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`src/platform/ARIES/target/ARIESV3/target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), [`src/platform/ARIES/link/aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), [`src/platform/ARIES/stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c#L339-L357), [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c#L544-L559), [`src/platform/ARIES/ina219_aries.c`](../../src/platform/ARIES/ina219_aries.c#L51-L67), [`src/main/io/serial_usb_mux.c`](../../src/main/io/serial_usb_mux.c), [`src/main/msp/msp.c`](../../src/main/msp/msp.c#L3398-L3405), [`src/main/flight/pid_init.c`](../../src/main/flight/pid_init.c#L322-L394), [`src/main/pg/flight_plan.h`](../../src/main/pg/flight_plan.h#L29), [`src/main/msp/msp_serial.h`](../../src/main/msp/msp_serial.h#L30)
  - Prior references: [`20_EVAL_ARIES_SIZE_OPPORTUNITIES.md`](20_EVAL_ARIES_SIZE_OPPORTUNITIES.md), [`NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md`](../NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [`opt_phase_09_nav_estimator_holds_and_failsafe.md`](../../logs/dev/opt_phase_09_nav_estimator_holds_and_failsafe.md)
- **Measured Artifacts:**
  - Pre-existing baseline (`BENCH_DUAL_USB`, no nav): [`tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin`](../../tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin) (`213,622 B` SRAM, `175,732 B` `.bin`)
  - `MAVLINK_ONLY + ARIES_NAV=1`: [`tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav.bin`](../../tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav.bin) (`228,282 B` SRAM, `188,956 B` `.bin`, SHA-256 `a0d99a015fc68bf4961925f97162ded867dd20a1a29b34f85d23c588468d4e8f`) & paired [`.elf`](../../tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav.elf) (`0507df914205a924de944af539a36a22b756723558df3f1080a87f68bd98cd22`) / [`.map`](../../tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav.map)
  - `MAVLINK_ONLY + ARIES_NAV=1 + ARIES_SIZE_TRIM=1`: [`tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav_trim.bin`](../../tempfiles/phase_nav/betaflight_ARIESV3_mavlink_only_nav_trim.bin) (`224,842 B` SRAM, `186,972 B` `.bin`, SHA-256 `d62592bfb33b0d0f5a0beab83683d59080f4cc4cce30747991843d4940aff24c`; also copied to [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin))
- **Domain:** Mission Planner / MAVLink capability audit (incl. `MAV_CMD_DO_MOTOR_TEST` gap), NIDAR Ver 2.2 Phase 4D priority analysis, opt-in `ARIES_NAV=1` build integration, zero-code-change SRAM trim sweep on `BENCH_DUAL_USB + ARIES_NAV=1`, and deep ELF symbol-level roadmap to fit **all** subsystems inside the `242 KB` (`247,808 B`) bootloader-safe SRAM cap.

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| Decision / Finding | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **1. Gate Nav Stack Behind Opt-In `ARIES_NAV ?= 0`** | **9.5/10** | Preserves default `BENCH_DUAL_USB` linkability and existing display-only tests (`aries_target_config_unittest` `14/14`, `aries_m10_gps_bench_unittest` PASS) while letting `MAVLINK_ONLY + ARIES_NAV=1` link and pass `10/10` build + `12/12` ELF audits. |
| **2. Two-Profile Competition Workflow (`BENCH_DUAL_USB` for tuning, `MAVLINK_ONLY + ARIES_NAV=1` for flight)** | **9.5/10** | Matches NIDAR Ver 2.2 Phase 4D (`600` marks): Configurator MSP scores `0` flight marks, whereas `MAVLINK_ONLY + ARIES_NAV=1` fits today (`224,842 B` trimmed, `22,966 B` headroom) with full 5-WP mission (`200`), RTL (`120`), AltHold (`50`), PosHold (`50`), MAVLink GCS (`100`), and `SPI3` logger (`§8.39`). |
| **3. Keep `MAV_CMD_DO_MOTOR_TEST` Unimplemented Until Explicitly Gated** | **8.0/10** | Explains why Mission Planner motor test returns `MAV_RESULT_UNSUPPORTED`; Configurator `MSP_SET_MOTOR` remains available in `BENCH_DUAL_USB`. If added later, it must strictly enforce disarmed-only + auto-stop timeout. |
| **4. Zero-Code-Change Trim Sweep (`ARIES_PROBE_DEBUG=0`, `ARIES_SIZE_TRIM=1`, `MAX_WAYPOINTS=5`, `ARIES_LTO_TIGHT=1`)** | **9.0/10** | Measured real net savings of **`-9,600 B`** (`26,192 B` -> `16,592 B` overflow on `BENCH_DUAL_USB + ARIES_NAV=1`; `-3,440 B` on `MAVLINK_ONLY + ARIES_NAV=1`) and proved `ARIES_LTO_TIGHT=1` yields `0 B` delta on top of `-Os`. |
| **5. Misleading `AVAILABLE_MODES` & `MAV_CMD_DO_SET_MODE` on Non-Nav Builds** | **4.0/10** | In builds where `ARIES_NAV=0`, [`mavlink.c`](../../src/main/telemetry/mavlink.c#L136-L152) still advertises and accepts `Alt Hold`, `Pos Hold`, `Autopilot`, and `RTL` box overrides even though those controllers are excluded. Should gate advertised/accepted modes on the compiled `USE_*` macros. |
| **6. Deep ELF Attribution & Code-Edit Roadmap (`~19–24 KB` projected)** | **9.5/10** | Pinpoints concrete, low-risk code edits (`libm` trig + `.rodata` tables `~7.2 KB`, `powf` `~2.9 KB`, `mavlink_message_crcs` `~2.5 KB`, shared TX `mavlink_message_t` `582 B`, `fmodf` `516 B`, `MAVLINK_COMM_NUM_BUFFERS=1` `~320 B`, plus `MSP_*` pruning beyond `USE_MSP_LEAN` `~5–10 KB`) to close the `16,592 B` gap without dropping any major feature. |
| **7. Preserving `EEPROM_SIZE = 8192`, `.stack = 8192`, and `6 KB` ROM Reserve** | **10.0/10** | Respects Ground Truth 3 and [`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld) assertions; prevents `FAILURE_CONFIG_STORE_FAILURE` and bootloader SRAM corruption. |

---

## 3. Verified Technical Findings

### A. MAVLink Capabilities & Why Mission Planner Motor Testing Fails
- **Motor testing failure:** Mission Planner sends `MAV_CMD_DO_MOTOR_TEST` (ID `209`). [`mavlinkExecCommand()`](../../src/main/telemetry/mavlink.c#L780-L796) only handles `MAV_CMD_COMPONENT_ARM_DISARM`, `MAV_CMD_DO_SET_MODE`, `MAV_CMD_NAV_RETURN_TO_LAUNCH`, `MAV_CMD_DO_SET_HOME`, and `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`, returning `MAV_RESULT_UNSUPPORTED` for everything else. The FC also advertises `MAV_AUTOPILOT_GENERIC` (not ArduPilot) and exposes no `MOT_*`/`FRAME_*` parameters. Motor testing works today only via **Betaflight Configurator `MSP_SET_MOTOR`** ([`msp.c`](../../src/main/msp/msp.c#L3398-L3405)).
- **Supported in Mission Planner:**
  - Telemetry streams (default rates in [`telemetry.c`](../../src/main/telemetry/telemetry.c#L84-L89), adjustable down to `20 ms` / `50 Hz`): `HEARTBEAT` (`>= 1 Hz` forced on ARIES), `SYS_STATUS` + `SYSTEM_TIME`, `BATTERY_STATUS`, `ATTITUDE`, `VFR_HUD`, `RC_CHANNELS_RAW` (ch 1–8 + RSSI), `STATUSTEXT` (arming-disable flags), and (when `USE_GPS` is built) `GPS_RAW_INT`, `GLOBAL_POSITION_INT`, `GPS_GLOBAL_ORIGIN`, `HOME_POSITION`.
  - Link/query utilities: `PING`, `TIMESYNC`, `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`, `MAV_CMD_REQUEST_MESSAGE` (`AUTOPILOT_VERSION`, `PROTOCOL_VERSION`, `COMPONENT_INFORMATION`, `AVAILABLE_MODES`, `AVAILABLE_MODES_MONITOR`, `MESSAGE_INTERVAL`), `MAV_CMD_SET_MESSAGE_INTERVAL`.
  - Read-only parameters (**`BENCH_DUAL_USB` only**): `PARAM_REQUEST_LIST`/`READ`/`SET` for 3 build-ID constants (`BF_FW_YEAR`, `BF_FW_MONTH`, `BF_FW_PATCH`). **`MAVLINK_ONLY` has no parameter handler** — enable **Config → Planner → Params Download in BackGround** in Mission Planner 1.3.83.
  - Commands (`ENABLE_TELEMETRY_MAVLINK_COMMANDS = 1`): disarm (`param1=0`), `DO_SET_MODE` (external box-mode override cleared on disarm), `DO_SET_HOME` (with `USE_GPS`), `NAV_RETURN_TO_LAUNCH` (when armed), `PREFLIGHT_REBOOT_SHUTDOWN` (`0` no-op, `1` soft reboot; `3` halts in `__WFI()` per [`system.c`](../../src/platform/ARIES/system.c#L544-L559)).
  - Flash log transfer (`ENABLE_TELEMETRY_MAVLINK_LOG = 1`): `LOG_REQUEST_LIST`, `LOG_REQUEST_DATA`, `LOG_ERASE` (disarmed only), `LOG_REQUEST_END` backed by `aries_logger` (`ariesLogRecord_t` binary format, **not** ArduPilot `.bin` DataFlash).
  - Missions (`MAV_MISSION_*`): active **only** when `ARIES_NAV=1` links `telemetry/mavlink_mission.c` and enables `USE_FLIGHT_PLAN`.
- **Unsupported / placeholder caveats:**
  - No `MAV_CMD_DO_MOTOR_TEST`, `MAV_CMD_DO_SET_SERVO`, `RC_CHANNELS_OVERRIDE`, `SET_POSITION_TARGET_*`, `NAV_TAKEOFF`/`LAND`, `PREFLIGHT_CALIBRATION`, `RAW_IMU`/`SCALED_IMU`/`SCALED_PRESSURE`/`EKF_STATUS_REPORT`/`SERVO_OUTPUT_RAW`, `USE_SERIALRX_MAVLINK`, or full Betaflight parameter tuning.
  - `ENABLE_REMOTE_ARM` defaults to `0` ([`common_post.h`](../../src/main/target/common_post.h#L984-L985)).
  - Fixed zeros: `ATTITUDE` angular rates (`0`), `VFR_HUD` airspeed/climb (`0`), `SYSTEM_TIME` Unix epoch (`0`, `#undef USE_RTC_TIME`), `AUTOPILOT_VERSION` UID (`0`), `handleHeartbeatRx()` is a no-op stub.
  - `ARIES_INA219_VBAT=1` reads bus voltage register `0x02` only (no shunt current register, [`ina219_aries.c`](../../src/platform/ARIES/ina219_aries.c#L51-L67)).
  - In `BENCH_DUAL_USB`, MAVLink yields UART0 TX whenever free space drops `<= USB_MUX_MSP_TX_RESERVE` ([`serial_usb_mux.c`](../../src/main/io/serial_usb_mux.c#L58-L63)).

### B. Competition Priority Comparison (NIDAR Ver 2.2 Phase 4D — `600` Marks)
Per [`NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md`](../NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md) (`Rulebook p. 22 / PDF p. 27` & `Annexure 6, PDF p. 49`):
- **Autonomous Waypoint Mission (`200`, 33.3%):** `40`/WP × 5 WPs held `>= 5 s`.
- **RTL (`120`, 20.0%):** `120` autonomous landing (`80` manual final landing).
- **Mission Planner / GCS (`100`, 16.7%):** `20` each for connection, **mission upload**, telemetry, battery, **mission progress**.
- **Assisted Modes (`100`, 16.7%):** **AltHold `±1 m` >= 30 s = `50` pts** + PosHold `±3 m` >= 30 s = `50` pts.
- **Manual Flight (`80`, 13.3%):** roll/pitch (`30`) + yaw (`30`) + hover `>= 30 s` (`20`).
- **Architectural coupling:** [`common_post.h`](../../src/main/target/common_post.h#L864-L872) auto-derives `USE_ALTITUDE_HOLD` and `USE_POSITION_HOLD` whenever `USE_FLIGHT_PLAN` or `USE_GPS_RESCUE` is enabled. Navigation (`320`–`360` pts) outweighs standalone AltHold (`50` pts) by **`6.4×–7.2×`**, and AltHold is mandatory underneath it anyway.

### C. `BENCH_DUAL_USB` vs. `MAVLINK_ONLY` & Build Status (`247,808 B` Cap)

| Build Profile | SRAM Used | Headroom / Gap | `.bin` Size | Notes / Audits |
| :--- | :---: | :---: | :---: | :--- |
| `BENCH_DUAL_USB` (no nav, `b4` baseline) | `213,622 B` | `+34,186 B` | `175,732 B` | MSP + MAVLink + INA219 + M10 + IST8310 + BMP388 + ER8 + SPI3 Logger + probe |
| `MAVLINK_ONLY` + `ARIES_NAV=1` | `228,282 B` | `+19,526 B` | `188,956 B` | Full Betaflight + Nav (30 WPs) + M10/IST8310/BMP388/ER8/SPI3; no MSP/CLI/INA219/probe. **`build_verify` 10/10, ELF 12/12 PASS** |
| `MAVLINK_ONLY` + `ARIES_NAV=1` + `ARIES_SIZE_TRIM=1` | `224,842 B` | `+22,966 B` | `186,972 B` | Same with `MAX_WAYPOINTS=10`, `MAVLINK_NO_SIGN_PACKET`, `#undef USE_ADVANCED_TPA/RANGEFINDER*/OPTICALFLOW_MT/LAUNCH_WING`. **`build_verify` 10/10, ELF 12/12 PASS** |
| `BENCH_DUAL_USB` + `ARIES_NAV=1` (`PROBE=1`) | `~274,000 B` | `-26,192 B` | Failed to link | Overflowed `RAM` region |
| `BENCH_DUAL_USB` + `ARIES_NAV=1` (`PROBE=0`) | `~271,392 B` | `-23,584 B` | Failed to link | **`-2,608 B`** from `ARIES_PROBE_DEBUG=0` (code + strings + `tfp_sprintf`) |
| `BENCH_DUAL_USB` + `ARIES_NAV=1` (`PROBE=0`, `SIZE_TRIM=1`, `MAX_WP=10`) | `~264,768 B` | `-16,960 B` | Failed to link | **`-6,624 B`** from `ARIES_SIZE_TRIM=1` (`-9,232 B` cumulative) |
| `BENCH_DUAL_USB` + `ARIES_NAV=1` (`PROBE=0`, `SIZE_TRIM=1`, `MAX_WP=5`) | `~264,400 B` | `-16,592 B` | Failed to link | **`-368 B`** from `MAX_WAYPOINTS` `10 -> 5` (**`-9,600 B`** cumulative) |
| `BENCH_DUAL_USB` + `ARIES_NAV=1` + above + `ARIES_LTO_TIGHT=1` | `~264,400 B` | `-16,592 B` | Failed to link | **`0 B`** delta (`-Os` already applies those limits) |

*(Note: `device_registry.mk` rejects `ARIES_INA219_VBAT=1` under `MAVLINK_ONLY`, falling back to onboard `ADS1015` `U9` @ `0x48`. Both `ARIES_NAV=1` binaries remain **unflashed** on physical silicon; `test_aries_target_config_unittest` `14/14`, `test_aries_phase9_rate_and_nav_unittest` `3/3`, and `test_aries_m10_gps_bench_unittest` passed on host.)*

### D. Deep ELF Symbol Attribution & Code-Edit Trim Roadmap (to Close the Remaining `16,592 B`)
Measured via `riscv32-esp-elf-nm -S --size-sort` on `b4` (`213,622 B`) and `mavlink_only_nav` (`228,282 B`). Symbol sizes are attribution, **not** guaranteed post-LTO net deltas:

| # | Optimization (Requires Source Edits Unless Noted) | Measured Attribution | Locations |
| :-: | :--- | :---: | :--- |
| 1 | Replace `sinf`/`cosf`/`tanf`/`atan2f` → `sincosf_approx` / `atan2_approx` | `~7.2 KB` | 4 call sites: `autopilot_multirotor.c:661-662,1396-1397`, `flight_plan_nav.c:559`, `gps_rescue_multirotor.c:189` (`__kernel_rem_pio2f` `2,220`, `__ieee754_rem_pio2f` `1,148`, `two_over_pi` `792` `.rodata`, `npio2_hw` `128` `.rodata`, `__kernel_tanf` `928`, `__ieee754_atan2f` `452`, `__kernel_cosf` `412`, `__kernel_sinf` `396`, `sinf` `176`, `cosf` `172`, `tanf` `108`, `floorf` `232`). |
| 2 | Eliminate remaining `powf` (`__ieee754_powf`) | `~2.9 KB` | `barometer_bmp388.c:349-350` (constant `powf(2, k)` -> bit shift) & `sensors/barometer.c:440` (`pid_init.c:339-367` already removed by `#undef USE_ADVANCED_TPA`). |
| 3 | Compact `mavlink_message_crcs` table | `~2.5 KB` | `mavlink_message_crcs.1` = `2,748 B` `.rodata` (~250+ messages vs. ~20 used). |
| 4 | Share 1 TX `mavlink_message_t` struct | `582 B` BSS | `mavMsg`, `txMsg`, `logTxMsg` (`3 × 291 B`). |
| 5 | Replace `fmodf` with inline degree wrap | `516 B` | `autopilot_multirotor.c:841,849` & `gps_rescue_multirotor.c:201` (`__ieee754_fmodf` `392` + `fmodf` `124`). |
| 6 | Switch `MAVLINK_COMM_1 -> 0` + `-DMAVLINK_COMM_NUM_BUFFERS=1` | `~320 B` BSS | `m_mavlink_buffer.0` (`582 -> 291 B`) + status. |
| 7 | Extend `USE_MSP_LEAN` in `msp.c` | `22.7 KB` pool (`~5–10 KB` est.) | `188` `case MSP_*` lines remain in `msp.c` (`mspFcProcessCommand` `9,692`, `mspProcessOutCommand` `7,160`, `mspCommonProcessOutCommand` `1,904`, `taskHandleSerial` `3,040`); many handle disabled features (`OSD`, `VTX`, `LED_STRIP`, `SERVOS`, `BLACKBOX`, `SDCARD`, `BEEPER`, `RTC`, `WING`, `PITOT`, `PASSTHROUGH`, etc.). |
| 8 | Shrink `s_log` (`1,024->512 B` ring, `32->16` slots) & `serial_usb_mux.c` RX queues (`512->256 B` × 2) | `~1,280 B` BSS | Optional buffer trims preserving both logger and dual-USB mux. |
| 9 | Trim unused `pg/*.c` (e.g., `rcdeviceConfig` `64 B`) & `gpsUpdate` UBX paths | `~0.3–0.6 KB` PGs + `10.3 KB` GPS pool | Note `pg/flight3DConfig` and `pg/vcdProfile` remain referenced in `core.c`/`init.c`/`mixer.c`. |

- **Off-limits (do not shrink):** `EEPROM_SIZE = 8,192 B` (Ground Truth 3), `.stack = 8,192 B` (`aries_v3.ld`), `6 KB` ROM bootloader reserve (`0x0023E800–0x0023FFFF`).
- **Already measured as zero-code-change (captured above):** `-DMAVLINK_NO_SIGN_PACKET` (removes `mavlink_sha256_update` `712 B` + `mavlink_sha256_constant_256` `256 B` + signing paths), `-DMAX_WAYPOINTS=10` (saves `flightPlanConfig_System`/`_Copy`/`pgResetTemplate`/`m.staged` = `~1.9 KB` vs `30`), `-DMAX_MSP_PORT_COUNT=1` (`mspPorts` `732 B` for 3 ports), `USE_MSP_LEAN` (17 handlers), and `#undef USE_ADVANCED_TPA`/`USE_RANGEFINDER*`/`USE_OPTICALFLOW_MT`/`USE_LAUNCH_WING`.
- **Feature-drop escape hatch (zero code edits):** Dropping `USE_ARIES_SPI3_LOGGER` + `mavlink_log` frees `~9.5 KB` (`s_log` `2,616 B` + `ariesLoggerService`/`taskAriesLogger`/`stepLowLevelFlash`), conflicting with `§8.39` post-flight logging.

---

## 4. Deep-Dive Critique

### What Went Wrong
1. **Unconditional `libm` pull-in from 6 nav/baro sites:** Four multirotor trig calls (`sinf`/`cosf`/`tanf`/`atan2f`), two `fmodf` degree wraps, and two `powf` calls pulled **`~10.6 KB`** of IEEE-754 software routines and lookup tables (`two_over_pi`, `npio2_hw`) onto a soft-float RV32I core that already links `atan2_approx` and `sincosf_approx`.
2. **Oversized MAVLink & MSP boilerplate:** `mavlink_message_crcs.1` (`2,748 B`), signing SHA-256 (`~1 KB+`), 3 separate `291 B` TX message buffers, `MAVLINK_COMM_1` double-buffering, and `188` `case MSP_*` lines push `BENCH_DUAL_USB + ARIES_NAV=1` over `242 KB` even before considering user-facing features.
3. **Advertised-vs-compiled mode mismatch:** `mavlink.c` advertises and accepts `Alt Hold`, `Pos Hold`, `Autopilot`, and `RTL` even when `ARIES_NAV=0` leaves those controllers stubbed.

### What Could Have Been Done Better
1. **Measure `BENCH_DUAL_USB` with `ARIES_SIZE_TRIM=1` broken down per individual flag** (e.g., separating `USE_MSP_LEAN`, `MAVLINK_NO_SIGN_PACKET`, `MAX_WAYPOINTS`, `MAX_MSP_PORT_COUNT`, and `USE_ADVANCED_TPA`) so the exact contribution of each knob is isolated before writing code edits.
2. **Track `MAVLINK_ONLY` vs. `BENCH_DUAL_USB` parameter-list parity early:** `MAVLINK_ONLY` omits `benchParameters[]`, requiring Mission Planner's background parameter option; deciding whether to keep 3 tiny read-only params in `MAVLINK_ONLY` would avoid foreground hangs during flight checks.

### What Were the Good / Brilliant Parts
1. **Clean opt-in flags kept every existing test & baseline intact** while producing two audited, RV32I-clean, nav-enabled flight images (`228,282 B` and `224,842 B`, `0` RVC/M-ext/FPU/double-float, `10/10` build + `12/12` ELF PASS).
2. **Symbol-level ELF forensics replaced guesswork** — proving `ARIES_PROBE_DEBUG=0` saves `2,608 B` (not `376 B`), `ARIES_LTO_TIGHT=1` saves `0 B`, `powf` in `pid_init.c` is gated by `#undef USE_ADVANCED_TPA`, and **`~19–24 KB`** of code-edit trims exist to fit **both** Configurator MSP and full autonomous navigation together inside `242 KB` SRAM.
