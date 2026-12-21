# Evaluation 26 — Three navigation profiles with Configurator and MAVLink

## 1. Scope

The comparison keeps Configurator MSP, MAVLink telemetry, RC, battery monitoring, the logger, and the same hardware selection within each pair of builds. The ARIES v3 limit is `247,808 B` of linked SRAM. [Combined footprint audit](25_EVAL_DUAL_PROTOCOL_NAV_SRAM.md)

## 2. Availability and measurements

- **Holds without waypoint navigation:** A flags-only experiment can set `ENABLE_FLIGHT_PLAN=0` while retaining `ARIES_NAV=1`. That compiles both holds and retains legacy GPS Rescue. Disabling GPS Rescue as well requires a separate source gate, so the experiment sizes the closest supported variant rather than exact holds-only.
- **Autonomous navigation without pilot-selectable holds:** The existing autonomous executor calls the horizontal and vertical hold controllers. Removing those controllers prevents a working mission. Hiding the two pilot mode entries would leave the estimator, controllers, and tasks linked, so there is currently no independent lightweight waypoint profile.
- **Autonomous navigation and both pilot-selectable holds:** This is the existing `ARIES_NAV=1` profile. The prior combined links measured `265,904 B` with the current bench hardware choices and `264,688 B` with alternate device settings.

Three new isolated links used the stock SRAM limit. The paired measurements in the prior audit used the same hardware settings and release flags. Placement is linker `_end - 0x00202000`, including alignment and stack.

| Scenario | Current bench hardware | Alternate hardware settings | Relation to the full feature set |
| --- | ---: | ---: | --- |
| **1. Altitude Hold + Position Hold**, no waypoint mission, legacy GPS Rescue retained | **242,128 B** · **5,680 B free** | **240,944 B** · **6,864 B free** | Reclaims `23,776 B` or `23,744 B`, respectively. These are whole-image deltas across both the mission gate and its rescue fallback. |
| **2. Autonomous navigation**, no selectable hold modes | No separate measurement | No separate measurement | The autonomy code requires both hold controllers. The full profile remains the planning baseline until a mode-exposure-only change is measured. |
| **3. Autonomous navigation + selectable holds** | **265,904 B** · **18,096 B over** | **264,688 B** · **16,880 B over** | Full feature baseline from the prior audit. |

The control build with neither feature group used **206,944 B** and had **40,864 B free** on the current bench hardware. Moving from that control to scenario 1 added **35,184 B**. That delta includes both holds, the estimator/control paths they activate, and legacy GPS Rescue. It is not an isolated measurement of either hold. [ARIES target gates](../../src/platform/ARIES/target/ARIESV3/target.h#L128) · [Shared controller dependencies](../../src/main/target/common_post.h#L861) · [Rescue fallback](../../src/main/target/common_post.h#L923)

## 3. Component and scoring impact

| Scenario | Controllers and components | Direct Phase 4D impact |
| --- | --- | --- |
| Holds without waypoint missions | Keep GNSS, heading, IMU, altitude sensing, state estimation, RC, failsafe, and both hold loops. Drop stored waypoint plans, the mission executor, and MAVLink mission upload/progress. The measured variant keeps the separate legacy GPS Rescue controller. | Up to 100 points for the two holds. Gives up the 200 waypoint points and the two 20-point GCS mission items. Any RTL score depends on demonstrating the actual retained return and landing behavior. |
| Waypoint missions without selectable holds | Same estimator, sensors, horizontal and vertical controllers, and scheduled tasks as the full build. Only the mode exposure and pilot activation paths can be candidates for removal. | Retains the waypoint, mission-GCS, and RTL scoring paths. Omitting the standalone hold demonstration loses 100 points and leaves the hold requirement of §8.35 unmet. |
| Waypoint missions and selectable holds | Keep both controller tasks, waypoint storage and transfer, mission progression, shared plan-based RTL, and both pilot modes. | Preserves all navigation and assisted-mode scoring paths. This says what the profile supports in code. A passing flight demonstration determines actual marks. |

In the waypoint executor, mission legs submit horizontal targets and vertical profiles through `positionNav`. The existing Altitude Hold and Position Hold tasks drive those outputs. Removing Configurator's mode entries alone would change the user interface while leaving that control path reachable. Both Configurator and MAVLink mode advertisement and acceptance need to agree with any future mode-exposure change. [Mission target dispatch](../../src/main/flight/flight_plan_nav.c#L893) · [Scheduled hold controllers](../../src/main/fc/tasks.c#L497) · [Configurator mode exposure](../../src/main/msp/msp_box.c#L229) · [MAVLink mode exposure](../../src/main/telemetry/mavlink.c#L136) · [Rulebook analysis](../NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md)

## 4. Verification and decision

- The bench comparison used `BENCH_DUAL_USB`, INA219, fixed M10/IST8310, `ARIES_BENCH_CLI=0`, `ARIES_PROBE_DEBUG=0`, `ARIES_DEV_LOGGING=0`, one MSP port, five waypoint slots and lean MSP. The alternate comparison used ADS1015, `ublox_auto`, LIS3MDL and six slots. Both retained RC, the IMU, BMP388 and the SPI3 recorder. These match the previous full-build pairs.
- The two new hold links passed the stock SRAM cap with `ARIES_NAV=1 EXTRA_FLAGS=-DENABLE_FLIGHT_PLAN=0`. The map shows `_end` at `0x0023D1D0` and `0x0023CD30`, respectively, and the original `8,192 B` stack. Linked symbols include both hold controllers, the legacy GPS Rescue task, MSP handlers, telemetry and the logger. The control uses `ARIES_NAV=0`. Disassembly of all three successful ELFs showed zero compressed instructions.
- The audit stopped at ELF inspection. A Configurator/GCS session, silicon timing, rescue and hold accuracy remain unverified for these variants. Existing firmware sources, build files, and packaged flash images were left as supplied.

| Decision | Score | Rationale |
| --- | ---: | --- |
| Use the holds-with-legacy-rescue profile as a bench milestone | 9/10 | It fits the existing component set while retaining both ground applications and enough margin for bench verification. It drops waypoint upload and execution. |
| Hide the two hold modes to reduce autonomous footprint | 2/10 | The shared controller code remains linked. Any small interface saving comes with reduced pilot access and loss of the standalone hold demonstration. |
| Keep the full feature set for the competition firmware | 10/10 | This is the only compared profile covering all three required capabilities. It requires verified linked savings of `18,096 B` with the current components, or `16,880 B` with the tested alternate configuration. |

## 5. Strict feature-selection follow-up with CLI and Blackbox off

The reference again keeps `BENCH_DUAL_USB`, INA219, fixed M10/IST8310, ICM-42688P, BMP388, CRSF, MSP, MAVLink, and the SPI3 recorder. Both sets explicitly use `ARIES_BENCH_CLI=0` and the stock target's `USE_BLACKBOX` exclusion. The full bench settings match the [CLI and Blackbox build check](../../logs/dev/phase_10_cli_blackbox_build_verification.md). The lean comparison keeps the same devices with the thin probe disabled, lean MSP, one MSP port, and five waypoint entries.

Temporary preprocessor configuration allowed the holds-only trial to drop both the waypoint executor and GPS Rescue, unlike the legacy-rescue experiment above. The source files and normal build profiles were unchanged. Placements include the 8 KiB stack and alignment, with a `247,808 B` cap.

| Selection | Full bench settings | Lean settings |
| --- | ---: | ---: |
| **Altitude Hold + Position Hold only**, with waypoint navigation and GPS Rescue disabled | **241,600 B**, `6,208 B` free, `202,748 B` BIN | **235,040 B**, `12,768 B` free, `196,756 B` BIN |
| **Waypoints enabled, GPS Rescue and RTL excluded**, with shared hold controllers still present | **267,168 B** linker map, `19,360 B` over, unresolved stick-abort helper | **259,072 B** linker map, `11,264 B` over, unresolved stick-abort helper |
| **Both holds + waypoint navigation + plan-based RTL** | **274,000 B**, `26,192 B` over | **265,904 B**, `18,096 B` over |

The two strict holds ELFs link both hold controllers, Configurator MSP, MAVLink telemetry and the recorder, with no GPS Rescue task or waypoint executor. Both disassemble to zero compressed instructions. The full bench holds-only artifact passed all 12 M10 ELF invariants. The holds-only checks are isolated sizing results and have no physical-flight or competition signoff.

The forced waypoint-only trial still derives both hold controllers because the waypoint executor needs them. In addition to the SRAM overflow, its linker reports `undefined reference to areSticksActive`: the waypoint failsafe calls the helper, while `core.c` compiles it only for GPS Rescue or runaway-takeoff protection. The map gives placement for the attempted configuration, with no valid ELF or BIN. No stub was supplied. A supported full waypoint build still has both hold controllers, even if a pilot never assigns the individual hold switches. [Waypoint controller dependency](../../src/main/target/common_post.h#L861) · [Failsafe caller](../../src/main/flight/failsafe.c#L497) · [Stick detection guard](../../src/main/fc/core.c#L843)

A waypoint follow-up retained legacy GPS Rescue and disabled only plan-based RTL with `ENABLE_RESCUE_PLAN=0`. That resolves the stick-helper dependency but needs **274,272 B** with the full bench settings or **266,176 B** with the lean settings. Each is **272 B larger** than the corresponding plan-based RTL build. The linker rejected both for SRAM size.
