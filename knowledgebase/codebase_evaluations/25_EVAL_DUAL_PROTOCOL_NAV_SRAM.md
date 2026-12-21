# Evaluation 25 — SRAM audit for Configurator, MAVLink, and navigation

## 1. Scope and evidence

The required image keeps Betaflight Configurator and MAVLink alongside waypoint navigation, Position Hold, Altitude Hold, RTL, and flight logging. The target is the `247,808 B` bootloader-safe SRAM limit. This is an audit of the working tree on `optimization/navigation` at `4aa2c407d`, including its existing local changes. Firmware sources and build files remain untouched during the audit. [Prior sizing measurements](24_EVAL_MAVLINK_NAV_AND_SRAM_TRIMS.md) · [Rulebook and component requirements](../NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md) · [Verification record](../../logs/dev/phase_10_dual_protocol_nav_sram_audit.md)

## 2. Opportunity ledger

| ID | Opportunity and initial evidence |
| --- | --- |
| 01 | Keep the interactive CLI out of the combined image. `BENCH_DUAL_USB` already defaults to `ARIES_BENCH_CLI=0`. Inspect MSP's settings and fallback paths separately before attributing further savings to CLI removal. |
| 02 | Turn off the thin probe in a release profile. The prior build measured `2,608 B` recovered for combined navigation. Keep a separate diagnostic configuration for troubleshooting when it fits. |
| 03 | Specialize MSP for the Configurator contract. `USE_MSP_LEAN` exists. Preserve discovery, live sensor and battery views, receiver and modes, configuration reads/writes, tuning, Save/Reboot, and existing bench motor access. Audit Configurator requests before deleting no-feature responses. |
| 04 | Reduce waypoint capacity and MSP port allocation with build flags. The prior sweep recovered `368 B` going from ten to five waypoints. Check planned versus synthesized mission entries and serial port claim semantics before freezing the values. |
| 05 | Audit navigation and barometer math by caller. Prior ELF evidence attributes roughly `10.6 KB` to trig, wrapping, and `powf` support. Validate the error and timing budget of any substitutions before implementation. |
| 06 | Right-size MAVLink message metadata and buffers, one item at a time. Check the full RX/TX mission, telemetry, logging, and extension contract, including simultaneous protocol traffic. |
| 07 | Inventory GPS recovery, logger and USB mux queues, and battery backends. Keep mission logging and battery status. Treat alternate battery input as conditional on the selected PDB and confirmed electrical limits. |
| 08 | Keep only the final hardware drivers. The registry already selects single IMU, compass, and barometer drivers. Audit how the competition receiver and MAVLink radio will share UARTs before assigning savings. |
| 09 | A dedicated MAVLink radio can eliminate the two USB RX queues and the USB classifier if the competition receiver frees UART1. The current registry rejects UART1 MAVLink with CRSF or `BENCH_DUAL_USB`. The existing `BENCH` plus UART1 combination compiles the telemetry modules and needs a boot-routing and receiver integration check. |
| 10 | MSP's `MSP2_CLI_SETTING` and `MSP2_CLI_SETTING_INFO` disappear with `USE_CLI`. Treat these as a compatibility question for the installed Configurator if it uses them. Measure `.rodata` before assigning any saving to a settings table. |
| 11 | The USB mux queues complete frames before dispatch. A 256-byte queue has 255 usable bytes, so it can reject a frame the current implementation accepts. Verify maximum frames and concurrent bursts before sizing a replacement. |
| 12 | Audit flight-plan command families and optional patterns. The competition needs five dwell waypoints and RTL with landing. The multirotor executor also carries guided behaviors, patterns, capture, and extra mission command handling. Gate optional families at both upload and execution boundaries and verify that the organiser's actual mission files and the internal RTL plan still work. |
| 13 | Distinguish the three read-only MAVLink build-ID parameters from capabilities used by Mission Planner during connection. Compare a lean implementation with the currently working handshake before removing the parameter response or optional telemetry. |
| 14 | Compare GCC `-Oz` against `-Os` with the existing ABI and linker cap. Accept a compiler-wide change only if it yields a repeatable linked reduction and retains interrupt and 1 kHz loop timing. |
| 15 | `wrapDeg180f()` itself calls `fmodf`. Changing three explicit call sites will leave the helper linked if this inline function is still used. Review normalized and unbounded angle inputs separately. |
| 16 | `processRxModes` is `10,892 B` in the combined ELF. Determine what LTO inlined before pruning. Preserve ARM, manual/stabilized operation, both holds, mission, rescue/RTL, disarm and failsafe. Focus first on unreachable modes and disabled Configurator box exposure. |
| 17 | The combined ELF holds three `291 B` MAVLink TX scratch objects, a `280 B` serializer, a `512 B` TX queue, and a `582 B` channel buffer. Scratch sharing has a gross `582 B` ceiling for the three TX objects. Check buffer ownership across nested replies, backpressure and logger traffic before changing capacity. |
| 18 | Test a six-slot mission build alongside five. The upload cap counts MAVLink items and accepts non-waypoint commands. One extra slot may avoid incompatibility if the judge's GCS adds an item to five scoring waypoints. The runtime RTL plan has a separate four-entry limit. |
| 19 | Measure the selectable GNSS startup, compass, and current-meter paths against the same combined profile. Keep voltage and low-battery behavior in every build. A smaller driver only counts if it drives the selected competition hardware and provides the required measurements. |
| 20 | Compare the two battery-selection paths with the current-meter feature held constant. `ARIES_CURR=none` yields no change with INA219 selected. An ADS1015-plus-current-meter split can have different reachability. |

## 3. Measurement and source audit

Two isolated cross-links reproduced the blocker. The full combined navigation configuration overflows by **26,192 B**. The probe-off build with one MSP port, five mission waypoints, existing unrelated feature gates and lean MSP overflows by **18,096 B**, a measured **8,096 B** reduction with both protocols kept. Both links used the stock SRAM region and generated a map. The linker rejected both images.

Single-variable links show that probe removal saves `2,608 B`. Five waypoints and one MSP port together save `3,232 B` beyond probe removal. Lean MSP alone saves `2,304 B` against the probe-off reference. The isolated `ARIES_SIZE_TRIM` target macro saves `0 B` with the other trim influences held out. The combined lean changes recover `5,488 B` after probe removal, `48 B` below the sum of the two individual runs. Replacing the INA219 setting with the existing ADS1015 setting saves another `800 B`, with `17,296 B` still to recover. That is an electrical and battery-failsafe decision as well as a software choice.

The combined navigation symbol inspection used an attribution-only ELF retained by the linker after overflow. Its sections sum to `265,902 B`, plus `2 B` of inter-section alignment for `265,904 B` placement. Large anchors include `mspFcProcessCommand` (`9,796 B`), `mspProcessInCommand` (`7,644 B`), `taskHandleSerial` (`3,080 B`), `taskTelemetry` (`11,532 B`), `gpsUpdate` (`6,924 B`), `updatePosHold` (`7,224 B`), `taskPositionUpdate` (`3,564 B`), `updateAltHold` (`1,984 B`), `dispatchWaypoint` (`2,592 B`), `ariesLoggerService` (`3,148 B`), and logger state (`2,616 B`). LTO folds related work into these symbols. Their sizes locate the work and cannot be summed as probable savings.

The one-MSP-port variant alone saves `784 B`. Six waypoints with the lean flags linked `16 B` smaller than five because layout and LTO vary. Since six has a tiny size difference and accommodates an extra mission item, a replay of the judge's real mission file should select the cap.

The UART1 radio experiment gives a `7,584 B` reduction with `10,512 B` still over. The main Makefile reads `target.mk` before `ARIES.mk`, so the registry's UART1 selection removes the exclusions before the source manifest is constructed. The build log and map show MAVLink, its mission and log modules, and the telemetry task as link inputs. The variant sets `ARIES_RX=none` to release UART1, so the delta includes losing the active receiver and cannot be budgeted as a deployable saving. A separate Configurator UART and telemetry radio remains a candidate after an approved RC path is selected and measured.

The largest saved mixed USB capture includes `1,719` Configurator requests and `58` distinct command IDs. It requests `MSP_DATAFLASH_SUMMARY`, `MSP_SDCARD_SUMMARY`, and `MSP_BLACKBOX_CONFIG` even on the stripped target. Preserve cheap compatible absent-feature replies until the installed Configurator has been replayed. The three saved captures include `11,296` requests in total and are examples of exercised tabs, with configuration write coverage supplied separately. [Capture](../../src/test/unit/replay_logs/batch_3_rc_telemetry/b3_dual_usb_msp_mavlink_post_fix_20261218.log)

The same capture includes command `0x3010`, `MSP2_CLI_SETTING`. The board rejected the observed `dronecan_device` query while other requests continued. Replay the settings relevant to ARIES separately from this disabled-feature query before deciding what needs a dedicated lean handler. [Request and response](../../src/test/unit/replay_logs/batch_3_rc_telemetry/b3_dual_usb_msp_mavlink_post_fix_20261218.log#L6194)

Changing to LIS3MDL saved `224 B` and enabling the `ublox_auto` profile saved `192 B` against the same candidate. Neither changes the implementation priorities, and each needs to follow the actual GNSS/compass choice, startup traffic and fix-recovery requirements. `ARIES_CURR=none`, `ARIES_LTO_TIGHT=1`, and the GCC `-Oz` compile-and-link comparison each changed the overflow by `0 B`.

### Build matrix

The numbers use `_end - 0x00202000` as reported by the stock linker, including static storage, alignment and stack. Positive excess means the image failed the fit check. The reference is the working-tree full USB dual-protocol configuration with INA219, M10 UBX, IST8310, ICM-42688P, BMP388, CRSF, logger, CLI disabled, developer logging disabled, and navigation enabled. Isolated runs targeted the ELF to avoid packaging a firmware image. The attribution-only ELF retained normal link diagnostics and used the GNU linker flag `--noinhibit-exec` solely to expose local symbol sizes. The stock script and SRAM assertions stayed in use.

| Variant | Placement (B) | Excess (B) | Comparison |
| --- | ---: | ---: | --- |
| Full bench configuration, thin probe on | 274,000 | 26,192 | Reference |
| Probe off | 271,392 | 23,584 | 2,608 B saved |
| Probe off, target trim macro alone | 271,392 | 23,584 | 0 B versus probe off |
| Probe off, one MSP port only | 270,608 | 22,800 | 784 B versus probe off |
| Probe off, one MSP port and five waypoints | 268,160 | 20,352 | 3,232 B versus probe off |
| Probe off, lean MSP only | 269,088 | 21,280 | 2,304 B versus probe off |
| Combined lean flags, five waypoints and INA219 | 265,904 | 18,096 | 8,096 B saved from full bench |
| Combined lean flags, six waypoints and INA219 | 265,888 | 18,080 | 16 B versus five |
| Combined lean flags and ADS1015 battery voltage | 265,104 | 17,296 | 800 B versus INA219 |
| Five-waypoint candidate and LIS3MDL | 265,680 | 17,872 | 224 B versus IST8310 |
| Five-waypoint candidate and `ublox_auto` | 265,712 | 17,904 | 192 B versus fixed M10 |
| Five-waypoint candidate and no current-meter selection | 265,904 | 18,096 | 0 B with INA219 |
| Five-waypoint candidate and `ARIES_LTO_TIGHT=1` | 265,904 | 18,096 | 0 B |
| Five-waypoint candidate and GCC `-Oz` | 265,904 | 18,096 | 0 B |
| Five-waypoint ADS1015 candidate with no current-meter selection | 265,104 | 17,296 | 0 B versus ADS1015 candidate |
| ADS1015, LIS3MDL, `ublox_auto`, six waypoints and lean MSP | 264,688 | 16,880 | 9,312 B saved from full bench. Hardware/configuration comparison |
| `BENCH`, Configurator on UART0 and MAVLink on UART1, RC driver omitted | 258,320 | 10,512 | Transport experiment only |

### Component and protocol audit

| Area | Keep in the competition image | Size work and dependencies |
| --- | --- | --- |
| Board, startup, scheduler, PWM | ARIES v3 startup and timer-driven four-motor Quad-X. Keep the 8 KiB stack, 8 KiB `CONFIG_IN_RAM`, and ROM reserve. | Existing one-profile, Quad-X, UART buffer, and compiler work is already present. Linker placement begins at `0x00202000`. Preserve RC and failsafe timing while trimming unreachable modes. [Target](../../src/platform/ARIES/target/ARIESV3/target.h) · [Link script](../../src/platform/ARIES/link/aries_v3.ld) |
| IMU and state estimator | ICM-42688P gyro and accelerometer, attitude, and navigation estimator. | The registry already selects one IMU. Avoid removing estimator inputs or changing task rates for a size claim. Audit shared math and compile-only paths first. [Registry](../../src/platform/ARIES/mk/device_registry.mk) · [Estimator](../../src/main/flight/position_estimator.c) |
| GNSS, compass and vertical sensing | One approved M10/compass combination and one validated altitude-sensing path. | Prefer a single GNSS startup/recovery path only after checking the selected module, complete fix recovery, and Configurator GPS config. Barometer choice is subject to organiser approval. Preserve BMP388 setup/health if selected. [GPS](../../src/main/io/gps.c) · [Barometer](../../src/main/sensors/barometer.c) · [BOM](../optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md) |
| RC, radio and power | One approved RC protocol, one working MAVLink link, voltage telemetry and low-battery failsafe. | Current registry offers CRSF but the Annexure 7 receiver choice needs its own validated path. UART1 cannot carry the existing CRSF receiver and dedicated MAVLink simultaneously. Keep hardware and software voltage limits pending PDB selection. Bench INA219 and approved ADS1015-backed sensing are different evidence cases. [Registry](../../src/platform/ARIES/mk/device_registry.mk) · [BOM](../optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md) |
| Configurator | API/board identity, status/arming guards, modes, receiver, sensors and calibration, battery/GPS/motor displays, PID/rates/filters, save and reboot, and required read/write flows. | Audit query and reply pairs by Configurator version and tab. Preserve lightweight absent-feature replies for storage, OSD, LED, VTX and other disabled options if the GUI requests them. Keep multi-packet and MSP2 semantics wherever the traffic or UI requires them. The CLI tab and text settings are separate features with separate review. [MSP handlers](../../src/main/msp/msp.c) · [MSP transport](../../src/main/msp/msp_serial.c) |
| MAVLink | Connection, GCS config required by the rules, mission transfer and progress, telemetry, battery display, mode/home/RTL control and download if the logger uses it. | Audit `2,748 B` of generic message metadata versus a documented supported message set. Use interoperability fixtures for mission, ACKs, routing, rejected/unknown messages, and Mission Planner parameter startup. Preserve link security behavior and framing. [MAVLink endpoint](../../src/main/telemetry/mavlink.c) · [Mission transfer](../../src/main/telemetry/mavlink_mission.c) |
| Flight plan and holds | Position/Altitude Hold, five scoring dwell points, mission abort, RTL with safe landing, and fallback states. | Optional patterns and guided command families are better targets than the estimator or safety code. Replay both the uploaded mission and the separately injected RTL plan. Small cap values change the retained configuration layout and need save/reboot and old-config verification. [Mission executor](../../src/main/flight/flight_plan_nav.c) · [Flight-plan config](../../src/main/pg/flight_plan.h) |
| SPI3 logger and optional peripherals | Flight-data record and retrieval. Keep actuator and sensor paths that are in the final BOM. | Logger state includes a `1,024 B` ring, 32 log entries, and a frame buffer. Reduce them only against record rate, erase stalls, cold scan/reboot, and sustained log download. OSD, VTX, SD card, Blackbox and several alternate drivers are already disabled or excluded. Their full upstream module sizes are unavailable as repeat savings. [Logger](../../src/main/flight/aries_logger.c) · [Target exclusions](../../src/platform/ARIES/target/ARIESV3/target.mk) |

### Math attribution and safety checks

- The combined ELF has **7,948 B of trig and argument-reduction symbols** in the audited group, including `atanf` and `floorf`. This is an upper attribution total because other callers can retain individual symbols. The first experiment should use the existing sine/cosine pair and `atan2_approx` only at verified heading call sites. Evaluate braking tangent over its actual angle range and verify acceleration limits across the full envelope. [Existing approximations](../../src/main/common/maths.c) · [Autopilot](../../src/main/flight/autopilot_multirotor.c) · [RTL](../../src/main/flight/gps_rescue_multirotor.c)
- `powf` and its core total **2,948 B**. The two BMP388 timing calls pass constant powers of two. Check the corresponding GNU call sites because they may already fold, and expect the variable pressure-to-altitude calculation to retain the library until it is isolated or replaced. Any replacement needs pressure/altitude, reference-pressure, startup and fault-range error checks against the existing conversion. [BMP388 timing](../../src/main/drivers/barometer/barometer_bmp388.c) · [Pressure conversion](../../src/main/sensors/barometer.c)
- The `fmodf` path is **516 B**. Reuse or specialize wrapping only after defining finite input ranges and comparing negative headings, wrap boundaries, course crossing, and invalid input. The shared helper affects both the autopilot and mission navigation. [Angle helpers](../../src/main/common/maths.h)

## 4. Priorities, verification, and decision scores

The following scores rank the audit's proposed implementation order. A score reflects likely impact and how cleanly feature behavior can be preserved. The symbolic figures are ceilings or attribution totals. Measure each resulting link and then the complete image because LTO can share, duplicate, or eliminate code across the changes.

| Order | Decision | Score | Completion check |
| --- | --- | ---: | --- |
| 1 | Profile flags and a narrowly scoped Configurator compatibility audit | 10/10 | Capture supported reads, writes, settings, Save/Reboot, sensor/receiver views, and simultaneous MSP and MAVLink before removing handlers. Reclaim actual code behind disabled features while keeping compatible replies where needed. |
| 2 | Remove unnecessary libm dependencies | 9/10 | Land behavior-preserving changes first and measure each library group. Match angle and altitude behavior, run hold and mission regressions, compare worst loop time and hardware tracking. |
| 3 | Specialize optional mission command and navigation families | 8/10 | Use organiser plan fixture, exercise upload/download and mission progress, verify dwell, RTL/autonomous landing and abort semantics. Size upside is open. |
| 4 | Compact MAVLink metadata and share TX scratch storage | 8/10 | Contract tests for all supported messages, launch against Mission Planner, stress combined MSP responses, mission traffic, log download and link backpressure. |
| 5 | Release telemetry topology and tested single-hardware selection | 8/10 | Confirm approved RC and telemetry hardware, measure supported combinations and a complete dual-protocol image, then validate simultaneous reception and failsafes. |
| 6 | Reduce GPS recovery, logger and mux buffers after measurement | 6/10 | Prove complete frames, bounded bursts, stall margin, startup/recovery, committed log retrieval after reboot and no regressions under saturation. |
| 7 | Shrink the retained store, stack, or safety paths | 0/10 | Preserve the current validated memory contract and failsafe behavior. |

On the INA219 combined candidate, break-even is **18,096 B** of further net savings. An **8,192 B** headroom target requires **26,288 B** of further net savings. The smallest USB candidate kept both protocols and an RC driver and reduced those figures to **16,880 B** and **25,072 B** by substituting battery, compass and GNSS configurations that need hardware validation. The net savings from source work remain open until A/B links and Configurator contract checks run.

### Verification record

- Cross-link reference: `TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_DEV_LOGGING=0 ARIES_NAV=1 ARIES_PROBE_DEBUG=1`. For the combined lean measurement, set `ARIES_PROBE_DEBUG=0 ARIES_SIZE_TRIM=1` and override `TRIM_FLAGS` to `-DARIES_SIZE_TRIM=1 -DMAX_WAYPOINTS=5 -DMAX_MSP_PORT_COUNT=1 -DUSE_MSP_LEAN`. Use a fresh object directory for each variant, build the ELF target, and use `ld` overflow and the map's `_end` to compare. An upstream code gate and the build macro were held distinct for single-variable builds.
- Target source and build settings remained at the user's working-tree versions. Seven existing host suites passed **109 tests**: Phase 5 profile and lean MSP (6), dual USB boot (5), dual USB MAVLink (20), Phase 9 navigation rate (3), SPI3 logger (29), target configuration (14), and MAVLink mission (32). These were existing host fixtures, with no bench run of a dual-protocol navigation image.
- The cap check failed for every stock-link dual-protocol navigation run. The attribution artifact is unsuitable for silicon and there is no flash package. Entry, opcode, configuration and complete-build audit results are not release results for this image. The current [build verifier](../../src/test/unit/aries/build_verify.sh) also omits `optimization/navigation` from its allowed branches.

### Retrospective

The production build already excludes the interactive CLI and many upstream features. Repeating those cuts would hide the real gap. Isolating one flag at a time exposed zero-byte choices and LTO interaction, and inspecting real Configurator captures uncovered requests for disabled features and a text setting. The highest-value follow-up combines measured footprint changes with protocol and navigation fixtures so the small binary retains the actual user workflow.
