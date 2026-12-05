# Optimization Audit 01: Codebase Footprint, Pruning, Compaction & Rewrite Analysis

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Evaluated ELF, Map & Build Logs:** [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf), [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map), [`logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75-L88`](../../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75-L88), [`logs/dev/temp_debug_probe_restore_log.md#L73-L84`](../../logs/dev/temp_debug_probe_restore_log.md#L73-L84), [`tempfiles/com6_proxy_20261204_214642.txt#L69`](../../tempfiles/com6_proxy_20261204_214642.txt#L69)
- **Evaluated Config, Linker & Audit Files:** [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`config.h`](../../src/platform/ARIES/target/ARIESV3/config.h), [`aries_v3.ld`](../../src/platform/ARIES/link/aries_v3.ld), [`mk/source.mk`](../../mk/source.mk), [`common_pre.h`](../../src/main/target/common_pre.h), [`common_post.h`](../../src/main/target/common_post.h), [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh), [`aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py)
- **Domain:** Quantitative SRAM/code/RAM breakdown verified from `.elf` sections and `nm -S` symbol sizes, `-Os` compilations of excluded upstream navigation/sensor/telemetry/blackbox modules, hidden codebase traps, and Worst/Average/Best size models against the `242 KB` (`247,808 B`) SRAM ceiling.

---

## 2. Current `ARIESV3` Footprint & Verified Section Breakdown

### A. Linker Memory Ceiling ([`aries_v3.ld#L24-L28,L162-L164`](../../src/platform/ARIES/link/aries_v3.ld#L24-L28))
- **Physical SRAM:** `256 KB` (`0x00200000..0x0023FFFF`; [`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) PDF p. 4/17).
- **Bootloader Copy Behavior:** ROM bootloader logs `[INFO] Copying 250KB from address: 0x000000` ([`tempfiles/com6_proxy_20261204_214642.txt#L69`](../../tempfiles/com6_proxy_20261204_214642.txt#L69)) and reserves `0x00200000..0x00201FFF` (`8 KB` low) + `0x0023E800..0x0023FFFF` (`6 KB` high) ([`aries_v3.ld#L24-L28,L160`](../../src/platform/ARIES/link/aries_v3.ld#L24-L28)).
- **Usable Firmware Ceiling:** **`242 KB` (`247,808 B`, `0x00202000..0x0023E7FF`)**, enforced by [`aries_v3.ld#L164`](../../src/platform/ARIES/link/aries_v3.ld#L164) and [`build_verify.sh#L10,L129-L137`](../../src/test/unit/aries/build_verify.sh#L10).
- **Clean Release Build (`ARIES_PROBE_DEBUG=0`):** **`229,500 B`** total SRAM (`195,108 B` `.bin`, `_end = 0x0023a080`, **`18,308 B` free** — [`phase_19h_uart_i2c_accuracy_remediation.md#L75-L77`](../../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75-L77), [`temp_debug_probe_restore_log.md#L73`](../../logs/dev/temp_debug_probe_restore_log.md#L73)).

### B. Exact ELF Section Map (`ARIES_PROBE_DEBUG=1` Artifact @ `242,058 B`)
Verified via `riscv32-esp-elf-readelf -S -W` on [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) and cross-checked with [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map) and [`temp_debug_probe_restore_log.md#L74`](../../logs/dev/temp_debug_probe_restore_log.md#L74):

| Output Section | Exact Hex Size | Exact Bytes | Contents & Source Anchor |
| :--- | :---: | :---: | :--- |
| `.text` | `0x02a3f0` | `173,040 B` | Executable RV32I code from `0x00202000` (includes `ariesProbeDumpReport` `4,268 B` when `ARIES_PROBE_DEBUG=1`) |
| `.rodata` | `0x007a00` | `31,232 B` | String literals (`.rodata.str1.4`), CLI `valueTable` (`3,906 B`), CLI `cmdTable` (`608 B`), `boxes` (`408 B`) |
| `.pg_registry` | `0x000444` | `1,092 B` | `39` Parameter Group descriptors (`28 B` each — [`pg.h#L46-L58`](../../src/main/pg/pg.h#L46-L58)) |
| `.pg_resetdata` | `0x00013a` | `314 B` | Default PG initialization values ([`pg.h#L80-L82`](../../src/main/pg/pg.h#L80-L82)) |
| `.data` | `0x000240` | `576 B` | Initialized mutable globals |
| `.bss` | `0x004ccc` | `19,660 B` | UART TX/RX rings (`3,840 B`), `pidProfiles_*` (`1,872 B`), `gProbe` (`1,704 B`), `mspPorts` (`720 B`), `gyro` (`688 B`), etc. |
| `.noinit` | `0x002040` | `8,256 B` | `eepromData` (`8,192 B` — [`target.h#L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L183)) + `persistentObjects` (`64 B` — [`stub_drivers.c#L137`](../../src/platform/ARIES/stub_drivers.c#L137)) |
| `.stack` | `0x002020` | `8,224 B` | `32 B` guard band + `8,192 B` (`0x2000`) execution stack ([`aries_v3.ld#L138-L146`](../../src/platform/ARIES/link/aries_v3.ld#L138-L146)) |

### C. Largest Linked Symbols (`riscv32-esp-elf-nm -S --size-sort -r` on `betaflight_ARIESV3.elf`)

| Subsystem / Exact Symbol Sizes (`nm -S`) | Source References | Optimization Action |
| :--- | :--- | :--- |
| **`USE_CLI`** *(strings + `valueTable` `3,906 B`, `printConfig` `2,352 B`, `cliSet` `1,320 B`, `cliResource` `1,264 B`, `cliEnv` `1,156 B`, `cliSerial` `968 B`, `cliMotorMix` `904 B`, `cliStatus` `880 B`, `cliAdjustmentRange` `748 B`, `cmdTable` `608 B`, `strtoll`/`strtoull` `1,196 B`, `__umoddi3` `1,232 B`, etc. $\approx$ **`~45–50 KB`** total)* | [`target.h#L167`](../../src/platform/ARIES/target/ARIESV3/target.h#L167), [`common_pre.h#L98`](../../src/main/target/common_pre.h#L98), [`cli.c`](../../src/main/cli/cli.c), [`settings.c`](../../src/main/cli/settings.c) | **Prune (`#undef USE_CLI`)** on flight build (keep on bench build) or replace with `~1–2 KB` minimal serial console. |
| **`MSP`** *(`mspFcProcessCommand` `7,860 B`, `mspProcessOutCommand` `7,004 B`, `mspFcProcessOutCommandWithArg` `5,088 B`, `mspCommonProcessOutCommand` `2,104 B`, `mspPorts` `720 B`, `mspSerialOutBuf` `512 B`, `boxes` `408 B` = **`23,696 B+`** + helper calcs)* | [`msp.c#L5053`](../../src/main/msp/msp.c#L5053), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`target.h#L229`](../../src/platform/ARIES/target/ARIESV3/target.h#L229) | **Compact** to `~3–4 KB` subset or **Drop** in MAVLink-only flight builds (`~20–25 KB` saved). |
| **PG & Config Storage** *(`eepromData` `8,192 B`, `pidProfiles` `936×2 B`, `validateAndFixConfig` `1,548 B`, `readEEPROM` `976 B`, `writeUnmodifiedConfigToEEPROM` `868 B`, `modeActivationConditions` `320×2 B`, `adjustmentRanges` `300×2 B`, `.pg_*` `1,406 B`)* | [`target.h#L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L183), [`config.c#L215,L771,L789`](../../src/main/config/config.c#L215), [`pg.h#L46-L85`](../../src/main/pg/pg.h#L46-L85), [`rc_adjustments.c#L69`](../../src/main/fc/rc_adjustments.c#L69) | **Compact** to `1` profile + `EEPROM_SIZE 4096` (see [`04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md`](04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md)), or **Rewrite** as flat packed struct (`~10–12 KB` saved). |
| **`RC` & `rx` Pipeline** *(`taskUpdateRxMain` `8,776 B` [`0x2248`], `updateRcCommands` `2,284 B`, `subTaskRcCommand` `1,676 B` = **`12,736 B`**; incl. `quadraticBezier` `624 B`, `applyQuickRates` `672 B`, `applyBetaflightRates` `436 B`, `applyKissRates` `416 B`, `applyActualRates` `284 B`, `applyRaceFlightRates` `276 B`)* | [`rc.c#L176-L250,L757-L855`](../../src/main/fc/rc.c#L176-L250), [`rx.c`](../../src/main/rx/rx.c) | **Compact** to 1 rate curve (`~2.2 KB`) and prune unused RC/adjustment branches. |
| **`main` (`fc/init.c`)** *(`8,152 B` [`0x1fd8`])* | [`init.c`](../../src/main/fc/init.c) | Shrinks automatically as CLI, MSP, and profile tables are disabled. |
| **`Mixer`** *(`mixTable` `6,368 B`, `initEscEndpoints` `452 B`, `applyMixerAdjustment` `332 B` = **`7,152 B`**)* | [`mixer.c#L587-L707`](../../src/main/flight/mixer.c#L587-L707) | **Rewrite** into fixed Quad-X mixer (`~600–1,000 B`, saves **`~5.4–5.8 KB`**). |
| **`ariesProbeDumpReport` (`4,268 B`) + `gProbe` (`1,704 B`) + hooks** | [`ARIES.mk#L60,L109-L111`](../../src/platform/ARIES/mk/ARIES.mk#L60), [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) | **`12,558 B` delta**; already `0 B` in default `ARIES_PROBE_DEBUG=0` builds ([`temp_debug_probe_restore_log.md#L73-L74`](../../logs/dev/temp_debug_probe_restore_log.md#L73-L74)). |
| **UART TX/RX Rings** *(`uart0/1/2TxBuffer` `3 × 1024 B`, `uart0/1/2RxBuffer` `3 × 256 B` = **`3,840 B`**)* | [`target.h#L223`](../../src/platform/ARIES/target/ARIESV3/target.h#L223), [`serial_uart_aries.c#L60-L95`](../../src/platform/ARIES/serial_uart_aries.c#L60-L95) | Shrink TX rings on `UART1`/`UART2` (`1024 -> 128 B` saves `1,792 B`). |
| **`libgcc.a` 64-bit Div/Mod** *(`__udivdi3` `1,476 B`, `__umoddi3` `1,232 B` = **`2,708 B`**)* | [`system.c#L169`](../../src/platform/ARIES/system.c#L169) (`0x205634`), `_strtoll_l` (`0x229aa0`) & `_strtoull_l` (`0x229d44`) | Eliminate via 32-bit `millis()` arithmetic + dropping CLI `strtoll`/`strtoull`. |
| **Unneeded Linked Objects** *(`accgyro_mpu.o` / `mpuDetect`, `simplified_tuning.o`, `chirp.o`, `vtx_table.o`, `dshot.o`)* | [`mk/source.mk#L57,L65,L92,L95,L266,L323`](../../mk/source.mk#L57), [`target.h#L43-L92,L161`](../../src/platform/ARIES/target/ARIESV3/target.h#L43-L92) | Exclude via [`target.mk#L17-L137`](../../src/platform/ARIES/target/ARIESV3/target.mk#L17-L137) (`applySimplifiedTuningPids` `800 B` alone). |
| **Core Flight Loop** *(`subTaskPidController` `3,396 B`, `imuUpdateAttitude` `2,536 B`, `pidInitConfig` `1,860 B`, `pidInitFilters` `1,564 B`, `icm426xxGyroInit` `1,348 B`, `taskFiltering` `932 B`, `failsafeUpdateState` `852 B`, `mpuGyroReadSPI` `564 B`, `mpuAccReadSPI` `300 B`)* | [`pid.c`](../../src/main/flight/pid.c), [`imu.c#L910`](../../src/main/flight/imu.c#L910), [`pid_init.c`](../../src/main/flight/pid_init.c), [`failsafe.c#L301`](../../src/main/flight/failsafe.c#L301), [`accgyro_spi_icm426xx.c`](../../src/main/drivers/accgyro/accgyro_spi_icm426xx.c) | **KEEP INTACT** — battle-tested flight physics & small footprint. |

---

## 3. Measured `-Os` Object Sizes & Traps of Excluded Upstream Modules

All measurements below compile each upstream module twice with `riscv32-esp-elf-gcc` (`-march=rv32i_zicsr -mabi=ilp32 -ffunction-sections -fdata-sections -ffast-math`) wrapping [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) (pre-LTO `.o` `text+data+bss` totals via `riscv32-esp-elf-size`):

| Module Group | Source Files | `-Os` Total `.o` | `-Os -msave-restore -fno-jump-tables` | Verified Traps (`nm -u` / Source Inspection) |
| :--- | :--- | :---: | :---: | :--- |
| **GNSS (Dual)** | [`gps.c`](../../src/main/io/gps.c) (`UBLOX+NMEA`) | `16,077 B` | **`15,253 B`** (`-824 B`) | Pulls `__divdi3` & `__moddi3`; **`NMEA_ONLY` fails to compile** (`gpsData.platformVersion` undeclared at [`gps.c#L421`](../../src/main/io/gps.c#L421)); [`common_post.h#L848-L849`](../../src/main/target/common_post.h#L848-L849) silently re-enables `USE_GPS_NMEA`. |
| **GNSS (UBLOX-only)** | [`gps.c`](../../src/main/io/gps.c) (`-UUSE_GPS_NMEA`) | `13,495 B` | **`12,715 B`** (`-780 B`) | Saves `2,538 B` over dual `UBLOX+NMEA` under `-msave-restore -fno-jump-tables`. |
| **Position & Holds** | [`position.c`](../../src/main/flight/position.c), [`position_estimator.c`](../../src/main/flight/position_estimator.c), [`position_filter.c`](../../src/main/flight/position_filter.c), [`position_nav.c`](../../src/main/flight/position_nav.c), [`alt_hold_multirotor.c`](../../src/main/flight/alt_hold_multirotor.c), [`pos_hold_multirotor.c`](../../src/main/flight/pos_hold_multirotor.c), [`autopilot_multirotor.c`](../../src/main/flight/autopilot_multirotor.c), [`gps_rescue_multirotor.c`](../../src/main/flight/gps_rescue_multirotor.c) *(w/ `USE_POSITION_FILTER` + `USE_GPS_UBLOX`)* | `35,044 B` | **`32,780 B`** (`-2,264 B`) | `autopilot_multirotor.c` invokes `cosf`/`sinf`/`sqrtf` ([`#L661-L743`](../../src/main/flight/autopilot_multirotor.c#L661-L743)); `gps_rescue_multirotor.c` invokes `atan2f` ([`#L189`](../../src/main/flight/gps_rescue_multirotor.c#L189)); [`TASK_POSITION_RATE_HZ = 100`](../../src/main/flight/position.h#L25) schedules `100 Hz` soft-float math ([`tasks.c#L487`](../../src/main/fc/tasks.c#L487)). |
| **5-WP Flight Plan** | [`flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c), [`flight_plan_capture.c`](../../src/main/flight/flight_plan_capture.c) | `23,021 B` | **`21,301 B`** (`-1,720 B`) | Heavy state machine; [`pg/flight_plan.h#L30`](../../src/main/pg/flight_plan.h#L30) allocates `MAX_WAYPOINTS 30`; invokes `sqrtf`/`sin_approx`/`cos_approx`/`atan2_approx` ([`flight_plan_nav.c#L1018-L1890`](../../src/main/flight/flight_plan_nav.c#L1018-L1890)). |
| **Baro + Mag + I2C** | [`barometer.c`](../../src/main/sensors/barometer.c), [`barometer_bmp280.c`](../../src/main/drivers/barometer/barometer_bmp280.c), [`compass.c`](../../src/main/sensors/compass.c), [`compass_qmc5883.c`](../../src/main/drivers/compass/compass_qmc5883.c), [`bus_i2c_busdev.c`](../../src/main/drivers/bus_i2c_busdev.c), [`bus_i2c_utils.c`](../../src/main/drivers/bus_i2c_utils.c) | `10,467 B` | **`9,795 B`** (`-672 B`) | Requires additional ARIES `I2C` (`_REG8`) + `U9` `ADS1015` driver (`~2–4 KB` est.; see [`02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md)). |
| **MAVLink & Missions** | [`telemetry.c`](../../src/main/telemetry/telemetry.c), [`mavlink.c`](../../src/main/telemetry/mavlink.c), [`mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c) | `29,044 B` | **`27,368 B`** (`-1,676 B`) | **RED FLAG:** [`mavlink.c#L412`](../../src/main/telemetry/mavlink.c#L412) (`(double)f > (double)maxValue`) pulls **`__extendsfdf2` & `__gtdf2`**, breaking Audit 6 / soft-float invariants ([`build_verify.sh#L91-L99`](../../src/test/unit/aries/build_verify.sh#L91-L99), [`aries_elf_invariants_unittest.py#L187-L188`](../../src/test/unit/aries_elf_invariants_unittest.py#L187-L188)). [`mavlink_mission.c#L792-L795`](../../src/main/telemetry/mavlink_mission.c#L792-L795) is the only GCS waypoint uploader. |
| **Blackbox** | [`blackbox.c`](../../src/main/blackbox/blackbox.c), [`blackbox_encoding.c`](../../src/main/blackbox/blackbox_encoding.c), [`blackbox_io.c`](../../src/main/blackbox/blackbox_io.c) *(w/ `USE_FLASHFS`)* | `23,942 B` | **`23,258 B`** (`-684 B`) | Excludes [`flashfs.c`](../../src/main/io/flashfs.c) + [`SPI3`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L36) sector logger backend (`~2.5–5.0 KB` est.). Clean single-precision float. |

---

## 4. Verified Hidden Codebase Traps

1. **Unimplemented `MSP_WP` (`118`) / `MSP_SET_WP` (`209`):** Constants exist in [`msp_protocol.h#L186,L246`](../../src/main/msp/msp_protocol.h#L186), but `grep -n MSP_WP src/main/msp/msp.c` returns **0 matches** in [`msp.c`](../../src/main/msp/msp.c). Waypoint upload works only via [`mavlink_mission.c#L792-L795`](../../src/main/telemetry/mavlink_mission.c#L792-L795) or CLI.
2. **`double`-Precision Leakage in [`mavlink.c#L412`](../../src/main/telemetry/mavlink.c#L412):** `if ((double)f > (double)maxValue)` inside `cmdParamToUint32()` ([`mavlink.c#L407-L412`](../../src/main/telemetry/mavlink.c#L407-L412)) pulls soft-float double-precision comparison/conversion helpers.
3. **64-Bit Division Linked (`__udivdi3` `1,476 B` + `__umoddi3` `1,232 B`):** `objdump -d` on [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) confirms `3` call sites for `__udivdi3` (`0x205634` in `millis()` at [`system.c#L169`](../../src/platform/ARIES/system.c#L169), plus `0x229bc4` and `0x229e3c` inside `_strtoll_l`/`_strtoull_l`) and `2` call sites for `__umoddi3` (`0x229bac` and `0x229e58` in CLI `strtoll`/`strtoull`).
4. **Unused Modules Still Compiled in `ARIESV3`:** [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map) shows `LOAD` entries and symbols from `common/chirp.o` (`L292`), `drivers/dshot.o` (`L316`, `validateAndfixMotorOutputReordering` `L5813`), `drivers/vtx_table.o` (`L5899-L5910`), `drivers/accgyro/accgyro_mpu.o` (`mpuDetect` `L4253`), and `config/simplified_tuning.c` (`applySimplifiedTuningPids` `800 B` in `nm -S`), plus **`56` `pg/*.c` files** listed unconditionally in [`mk/source.mk#L2-L57`](../../mk/source.mk#L2-L57).
5. **`common_post.h` Silent Overrides & `gps.c:421` Bug:** `#undef USE_GPS_NMEA` in `target.h` is overridden by [`common_post.h#L848-L849`](../../src/main/target/common_post.h#L848-L849) (`#if !defined(USE_GPS_NMEA) #define USE_GPS_NMEA`), whereas undefining `USE_GPS_UBLOX` leaves `gpsData.platformVersion` undeclared at [`gps.c#L421`](../../src/main/io/gps.c#L421).

---

## 5. Updated Non-Overlapping Worst / Average / Best Size Models (vs. `247,808 B` / `242.0 KB` Ceiling)

Formula: `Worst = 229,500 - min(Savings) + max(New) [+ max(Probe)]`, `Avg = 229,500 - mid(Savings) + mid(New) [+ mid(Probe)]`, `Best = 229,500 - max(Savings) + min(New) [+ min(Probe)]`. Every lever below was cross-checked so no file or optimization is double-counted across buckets (`cli.c`, `msp.c`, `msp_serial.c`, and `mixer.c` were excluded before measuring `-msave-restore -fno-jump-tables` + `target.h` `#undef`s on the remaining `18` kept core `.c` files: `-10,896 B` combined non-overlapping).

### A. Non-Overlapping Savings Ledger (From `229,500 B` Clean Baseline)
- **Flight Cuts (`94,700 .. 108,472 .. 122,244 B` saved):** `S1` Drop `USE_CLI` (`40,000–50,000 B`) + `S2` Drop `USE_MSP` (`22,000–25,000 B`) + `S3` PG flat-struct/`EEPROM_SIZE 2048`/drop `rc_adjustments` (`10,000–12,000 B`) + `S4` Quad-X `mixTable` rewrite (`5,400–5,800 B`) + `S5` `target.h` `common_pre` `#undef`s & `1` RC rate curve (`7,000–9,000 B`) + `S6` `-msave-restore -fno-jump-tables` + `-flto-partition=one` on remaining C code (`5,500–8,500 B`) + `S7` `millis()` `__udivdi3` / dead `__atomic_*_4` / `reent` / `UART1/2` TX / unused `.o` (`4,800–5,800 B`) + `S8` `.stack` shrink/relocation (`0..6,144 B`).
- **Lean-MSP Cuts (`89,500 .. 103,272 .. 117,044 B` saved):** Same except keeping `~3–4 KB` Configurator MSP (`19,000–22,000 B` saved), `EEPROM_SIZE 4096` (`7,500–9,500 B` saved), and `+300 B` `-msave-restore` on kept MSP code (`5,800–8,800 B`).
- **Bench Bringup Cuts (`27,300 .. 34,673 .. 42,046 B` saved — Full `CLI` + Full `MSP` Kept):** Non-destructive [`04`](04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md) cuts only (`common_pre` `#undef`s `5,300–8,750 B` + `-msave-restore -fno-jt` across all files `11,000–15,000 B` + `EEPROM_SIZE 4096` / `1` profile / `rc_adjustments` `7,000–9,000 B` + `millis`/atomics/`UART` TX `4,000–5,200 B` + `.stack` `0..4,096 B`).
- **Debug Probe Delta (`ARIES_PROBE_DEBUG=1, ARIES_DEV_LOGGING=1`):** Current ELF (`_stext=0x00202000`, `_end=0x0023d2e0`) adds **`+12,900 B`** (`242,400 - 229,500 B`, `.bin = 206,256 B`; [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) itself compiles to `12,936 B` `-Os` / **`12,188 B`** `-msave-restore -fno-jt`, `-748 B`). With stripped CLI/MSP strings in flight builds, net probe cost is **`10,500 .. 11,700 .. 12,900 B`** (`11,800 .. 12,350 .. 12,900 B` in Bench mode with CLI active).
- **Lean Custom Stack Estimate (`16,500 .. 23,000 .. 29,500 B` new):** `UBX-NAV-PVT` parser (`~2.5–3.5 KB`) + `25–50 Hz` AltHold/PosHold/5-WP/RTL (`~7–12 KB`) + non-blocking Baro/Compass/`ADS1015` I2C (`~2.5–4.5 KB`) + lean single-float MAVLink (`~3–6 KB`) + §8.39 `SPI3` sector logger (`~1.5–3.5 KB`).

### B. Clean Release Scenarios (`ARIES_PROBE_DEBUG=0`)

| Architecture Strategy | Worst Case | Average Case | Best Case | Verdict |
| :--- | :---: | :---: | :---: | :--- |
| **1. Upstream Full Stack + Upstream Blackbox** *(Flight Cuts, `+131.7..138.8 KB` new w/ `-msave-restore`)* | `273,555 B` (`-25.7 KB`) ❌ | `256,264 B` (`-8.5 KB`) ❌ | `238,973 B` (`+8.8 KB`) ✅ | **Non-viable** |
| **2. Upstream Nav + 5-WP + MAVLink (No Blackbox)** *(Flight Cuts, `+106.0..110.5 KB` new w/ `-msave-restore`)* | `245,297 B` (`+2.5 KB`) ✅ | `229,256 B` (`+18.6 KB`) ✅ | `213,215 B` (`+34.6 KB`) ✅ | **Fits Clean (Tight Worst Case, No CLI/MSP)** |
| **3. Lean Custom Stack + Lean MSP** *(Lean-MSP Cuts, `+16.5..29.5 KB` new)* | **`169,500 B` (`+78.3 KB`) ✅** | **`149,228 B` (`+98.6 KB`) ✅** | **`128,956 B` (`+118.9 KB`) ✅** | **Recommended (Bench+Flight)** |
| **4. Lean Custom Stack (MAVLink-Only)** *(Flight Cuts, `+16.5..29.5 KB` new)* | **`164,300 B` (`+83.5 KB`) ✅** | **`144,028 B` (`+103.8 KB`) ✅** | **`123,756 B` (`+124.1 KB`) ✅** | **Max Margin** |

### C. Debug Probe Scenarios (`ARIES_PROBE_DEBUG=1, ARIES_DEV_LOGGING=1`)

| Architecture Strategy (`PROBE=1`) | Worst Case | Average Case | Best Case | Verdict |
| :--- | :---: | :---: | :---: | :--- |
| **1P. Upstream Full Stack + Blackbox + `PROBE=1`** | `286,455 B` (`-38.6 KB`) ❌ | `267,964 B` (`-20.2 KB`) ❌ | `249,473 B` (`-1.7 KB`) ❌ | **Impossible in all cases** |
| **2P. Upstream Nav + MAVLink (No Blackbox) + `PROBE=1`** | `258,197 B` (`-10.4 KB`) ❌ | `240,956 B` (`+6.9 KB`) ✅ | `223,715 B` (`+24.1 KB`) ✅ | **Fails Worst Case (`-10.4 KB`)** |
| **3P. Lean Custom Stack + Lean MSP + `PROBE=1`** | **`182,400 B` (`+65.4 KB`) ✅** | **`160,928 B` (`+86.9 KB`) ✅** | **`139,456 B` (`+108.4 KB`) ✅** | **Full Autonomy + Live Silicon Probes** |
| **4P. Lean Custom Stack (MAVLink-Only) + `PROBE=1`** | **`177,200 B` (`+70.6 KB`) ✅** | **`155,728 B` (`+92.1 KB`) ✅** | **`134,256 B` (`+113.6 KB`) ✅** | **Max Headroom + Silicon Probes** |
| **5P. Full Bench (`CLI + MSP + GNSS + Baro/Mag/ADC + PROBE=1`)** *(Bench Cuts, `+24.5..29.0 KB` sensors)* | **`244,148 B` (`+3.7 KB`) ✅** | **`233,956 B` (`+13.9 KB`) ✅** | **`223,764 B` (`+24.0 KB`) ✅** | **Enables full CLI/MSP/Probe bringup!** |

> **Thin Proxy-Backed Probe Option ([`05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md`](05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md)):** Trimming `aries_probe.c` from `+12,900 B` down to a `~1.2–2.2 KB` off-USB bus/trap/WCET core and offloading MSP wire rings/ASCII banners to [`com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py) recovers **`~10.7–11.7 KB`** in `PROBE=1` builds (`3P-thin`: **`130.2–171.7 KB`**, `+76.1–117.6 KB` free; `5P-thin`: **`213.2–233.4 KB`**, `+14.4–34.6 KB` free).

---

## 6. Decision Scoring & Deep-Dive Critique (0 to 10)

| Decision / Finding | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **Replace `USE_CLI` + `mixTable` + `millis()` `__udivdi3`** | **10/10** | Directly verified in [`betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) `nm -S` and [`system.c#L169`](../../src/platform/ARIES/system.c#L169); removes `~48–60 KB` with zero flight-physics loss. |
| **Lean Custom Nav/MAVLink/Logger vs. Upstream Stack** | **9.5/10** | Turns `-39.2 KB` Worst-Case overflow / `-8.9 KB` borderline fit into `+69.7–111.1 KB` free SRAM inside [`aries_v3.ld#L28`](../../src/platform/ARIES/link/aries_v3.ld#L28). |
| **Fix [`mavlink.c#L412`](../../src/main/telemetry/mavlink.c#L412) `(double)` Cast & [`gps.c#L421`](../../src/main/io/gps.c#L421) Trap** | **9.5/10** | Prevents Audit 6 / ELF invariant failures ([`aries_elf_invariants_unittest.py#L187`](../../src/test/unit/aries_elf_invariants_unittest.py#L187)) and compile errors before coding starts. |

### Deep-Dive Critique
- **What Went Wrong:** `229,500 B` looked minimal until symbol sorting showed `CLI + MSP + generic mixTable + duplicated PG arrays` account for `~75 KB+` of the binary.
- **What Could Have Been Done Better:** Running `nm -S` and checking [`common_post.h#L848`](../../src/main/target/common_post.h#L848) + [`mavlink.c#L412`](../../src/main/telemetry/mavlink.c#L412) earlier prevents mistaking unimplemented [`msp_protocol.h#L186`](../../src/main/msp/msp_protocol.h#L186) (`MSP_WP`) constants for active handlers.
- **What Were the Good Parts:** Keeping Betaflight's proven `~15–20 KB` flight loop (`IMU + PID + Filters + HAL`) preserves bench/Configurator compatibility while leaving `> 100 KB` for autonomy.
