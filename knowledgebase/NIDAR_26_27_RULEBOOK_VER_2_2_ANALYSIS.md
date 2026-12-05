# NIDAR 2026-27 Rulebook (Ver 2.2) Compliance, Hardware Rules & Gap Analysis

## 1. Executive Summary & Source Traceability
- **Source Rulebook:** [`knowledgebase/NIDAR-26-27-Rulebook-Ver_2_2.pdf`](NIDAR-26-27-Rulebook-Ver_2_2.pdf) (`25` numbered pages + Annexures 1–7, `52` PDF pages total; Track 2 – Component Innovation, Problem Statement 3 `PS 3`: **NIDAR VEGAPilot**)
- **Compared Target & Nav Files:** [`src/platform/ARIES/target/ARIESV3/target.h#L35-L265`](../src/platform/ARIES/target/ARIESV3/target.h#L35-L265), [`src/platform/ARIES/target/ARIESV3/target.mk#L17-L137`](../src/platform/ARIES/target/ARIESV3/target.mk#L17-L137), [`src/main/target/common_post.h#L917-L965`](../src/main/target/common_post.h#L917-L965), [`src/main/flight/flight_plan_nav.c`](../src/main/flight/flight_plan_nav.c), [`src/main/telemetry/mavlink.c#L407-L412`](../src/main/telemetry/mavlink.c#L407-L412), [`src/main/telemetry/mavlink_mission.c#L792-L795`](../src/main/telemetry/mavlink_mission.c#L792-L795), [`src/main/msp/msp_protocol.h#L186,L246`](../src/main/msp/msp_protocol.h#L186)
- **Compared Knowledgebase & Build Logs:** [`optimization/README.md`](optimization/README.md), [`optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [`logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75`](../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75), [`logs/dev/temp_debug_probe_restore_log.md#L73`](../logs/dev/temp_debug_probe_restore_log.md#L73)
- **Domain:** Competition hardware mandates, `Annexure 7` whitelisted BOM (`PDF p. 50`), scoring structure (`1,000` points total / `600` Final Mission), and architectural discrepancies between Rulebook Ver 2.2 and current `ARIESV3` (`rebuild-after` @ `6dca1e477`).

---

## 2. Decision & Gap Scoring Rubric (0 to 10)

| Rulebook Requirement / Gap Area | Score (0–10) | Source-Backed Evaluation Rationale |
| :--- | :---: | :--- |
| **1. Core Silicon & Motor/ESC Actuation (`ARIES v3` Sole Processor)** | **9.5/10** | `ARIESV3` runs solely on C-DAC ARIES v3 (VEGA ET1031) with verified [`Timer 1` soft-PWM (`PA1`–`PA4`)](optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md#L4); `RD S-Series ESC 25A` `400 Hz` vs `50 Hz` (`RF-07`) awaits bench verification. |
| **2. Assisted & Autonomous Navigation (`AltHold`, `PosHold`, `5-WP`, `RTL` — `420/600` Marks)** | **1.5/10** | [`target.h#L95-L99,L156-L157`](../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) and [`target.mk#L54-L86`](../src/platform/ARIES/target/ARIESV3/target.mk#L54-L86) strip `GPS`, `AltHold`, `PosHold`, `GPS_RESCUE`, `BARO`, `MAG`, and `flight_plan_nav.c`, leaving only `18,308 B` free SRAM (`229,500 / 247,808 B`, [`phase_19h...md#L75`](../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75)). |
| **3. Mission Planner / GCS Telemetry & Battery Display (`100/600` Marks)** | **3.0/10** | Configurator MSP works, but [`target.h#L100-L120,L153`](../src/platform/ARIES/target/ARIESV3/target.h#L100-L120) disables `USE_TELEMETRY`, `USE_SERIALRX_MAVLINK`, `USE_ADC`, and [`msp.c`](../src/main/msp/msp.c) has zero handlers for `MSP_WP`/`MSP_SET_WP`. |
| **4. Flight-Data Recording for Post-Flight Review (`§8.39`, `§8.46`, `PDF p. 19`)** | **0.0/10** | `USE_BLACKBOX`, `USE_FLASH`, `USE_FLASHFS`, `USE_SDCARD` are disabled in [`target.h#L37-L79`](../src/platform/ARIES/target/ARIESV3/target.h#L37-L79) & [`ARIES.mk#L120-L129`](../src/platform/ARIES/mk/ARIES.mk#L120-L129). |
| **5. Whitelisted BOM & Non-Chinese Supply Chain (`§8.42–8.43`, `Annexure 7`)** | **2.0/10** | Resolved in [`03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md) against vendor specs; replaces prior `CRSF`/generic ESC assumptions. |

---

## 3. Hardware Rules & Whitelisted BOM (`NIDAR VEGAPilot`)

### A. Sole Processor & No-Coprocessor Mandate (`§8.32`, `§8.34` on Rulebook p. 13 / PDF p. 18; `PS 3 Brief` `§1, §3, §5, §7` on PDF pp. 38–43)
- **Sole Processing Platform:** `ARIES v3` (`2` boards issued to top `100` shortlisted teams, `PDF p. 39 §2`) must execute all autopilot functions alone (`PDF p. 41 §5`).
- **No Helper MCUs or Companion Computers (`PDF pp. 40–41 §3, §5`, `p. 43 §7`):** Zero additional processors, microcontrollers, companion computers, flight controllers, or unlisted processing components may perform, supplement, accelerate, bypass, or provide redundancy for stabilisation, sensor processing, state estimation, navigation, control calculations, motor outputs, communication, or failsafes.
- **Custom Integration PCBs (`PDF p. 40 §3`):** Allowed strictly for passive/power/mounting integration (harnesses, connectors, integration circuits conforming to prescribed components) with zero unlisted active processing/flight-control capability.
- *(Propeller Guards Note: `§8.30` requiring full propeller covers/guards appears on Rulebook p. 13 / `PDF p. 18` immediately above `"Rules for PS3 - NIDAR VEGAPilot"` [`§8.32`]; treat guards as likely safety baseline and confirm applicability for `PS 3` `4C` with organisers.)*

### B. Zero Chinese-Origin Components & BOM Audit (`§8.42–8.43` on Rulebook p. 14 / PDF p. 19; `PS 3 Brief §3` on PDF p. 40; `Annexure 7 Note 2` on PDF p. 50)
- **100% Non-Chinese Autopilot BOM:** Explicitly covers resistors, capacitors, inductors, diodes, transistors, voltage regulators, PMICs, memory/comm/sensor ICs, connectors, PCB assemblies, and any supporting electronic/electromechanical component. Non-compliance results in **immediate disqualification** (`PDF p. 40`).
- **Audit Package:** Must record make, model, manufacturer, supplier, and country of origin (`§8.43`), with datasheets, declarations, or invoices ready on request (`PDF p. 40`).
- **Unlisted Components Rule (`Annexure 7 Note 2`, `PDF p. 50`):** *"Components not specifically listed may be sourced from any manufacturer or supplier, provided they are not of Chinese origin."*

### C. Annexure 7 — Whitelisted BOM for `PS 3` (`PDF p. 50`; see [`03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md) for verified vendor specs & links)
| No. | Component | Whitelisted Make / Model / Spec | Manufacturer / Origin (`PDF p. 50`) |
| :-: | :--- | :--- | :--- |
| **1** | **Flight Controller** | ARIES v3 (VEGA) | CDAC (India) |
| **2** | **Airframe** | As per shared CAD File | Self Printed (India) |
| **3** | **Motors** | `3110 900kv` | Reflex Drive (India) |
| **4** | **ESCs** | `RD S-Series ESC 25A` | Reflex Drive (India) |
| **5** | **Propellers** | `10-inch` diameter, `2-blade` propeller, `5mm` shaft bore | Any (Non-Chinese) |
| **6** | **GNSS Module** | `BotNavigator GNSS V1 Module` or `Orbit Sam` | Botlabs Dynamics / AeroAtoms (Vyomastra) (India) |
| **7** | **Receiver (RC)** | `TARANG - RC` or `REC BT-101` | Enercomp / Recnaile (India) |
| **8** | **Battery** | `3S/4S` battery, min `2200`–max `4200mAh`, `35–40C` discharge | Any (Non-Chinese) |
| **9** | **Power System** | `RD PDB 150A Advanced`, `SVMFG - PDB`, or `REC - PDB` | Reflex Drive / SVMFG / Recnaile (India) |
| **10** | **Communication Module** | `TARANG TELE 86520` or `FxMesh V1.2` | Enercomp / FxUAV (India) |

### D. Competition Structure & Scoring (`1,000` Total / `600` Flight — `§3.12` PDF p. 10, `§4.33` PDF p. 13, `§9` PDF pp. 20, 26–28, `Annexure 6` PDF p. 49)
- **Team & Field Deployment (`Rulebook p. 5/PDF p. 10 §3.12`; `PDF p. 43 §9`):** `2–6` student members (+ faculty mentor); `max 2` setup members, `1` GCS operator in field.
- **Phases (`PDF pp. 20, 26–28`):** `4A` Design Review (`200` marks) $\rightarrow$ `4B` Business Strategy (`200` marks) $\rightarrow$ `4C` Pre-Flight Inspection (`Pass/Fail`, `1` retry) $\rightarrow$ `4D` Final Mission (`600` marks, `30 min` max, `5 min` setup, penalties capped at `150` marks).
- **Phase 4D Breakdown (`Rulebook p. 22 / PDF p. 27` & `Annexure 6 PDF p. 49`):**
  1. Manual Flight & Stabilisation (**`80`**): `30` roll/pitch + `30` yaw + `20` hover `>= 30 s`.
  2. Assisted Flight Modes (**`100`**): PosHold (`±3 m` for `>= 30 s` = `50`) + AltHold (`±1 m` for `>= 30 s` = `50`).
  3. Autonomous Waypoint Mission (**`200`**): `40`/WP across `5` waypoints held `>= 5 s` each with zero manual intervention.
  4. Return-to-Launch (**`120`**): `120` autonomous landing / `80` manual final landing only.
  5. Mission Planner / GCS Integration (**`100`**): `20` each for (i) connection, (ii) mission upload, (iii) live telemetry, (iv) battery status, (v) mission progress.

---

## 4. Deep-Dive Critique

### What Went Wrong (Verified Discrepancies vs. Rulebook)
1. **Autonomy & Sensors Disabled in Target (`420/600` Marks):** [`target.h#L95-L99,L156-L157`](../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) and [`target.mk#L54-L86`](../src/platform/ARIES/target/ARIESV3/target.mk#L54-L86) exclude `GPS`, `AltHold`, `PosHold`, `flight_plan_nav.c`, `BARO`, `MAG`, while clean headroom is `18,308 B` (`229,500 / 247,808 B`).
2. **GCS Telemetry, Waypoint Upload & Flight Logging (`100` Marks + `§8.39`):** [`msp_protocol.h#L186,L246`](../src/main/msp/msp_protocol.h#L186) (`MSP_WP`) has zero cases in [`msp.c`](../src/main/msp/msp.c), [`mavlink.c#L412`](../src/main/telemetry/mavlink.c#L412) leaks double float (`(double)f`), and [`target.h#L37-L79,L153`](../src/platform/ARIES/target/ARIESV3/target.h#L37-L79) disables `USE_BLACKBOX`/`USE_FLASHFS`/`USE_ADC`.
3. **Prior BOM/Protocol Blindspots:** Prior notes assumed `CRSF` (`target.h#L264`), generic `400 Hz` PWM, and 3 free UARTs rather than `REC BT-101` (`SBUS/PPM/PWM`), `RD S-Series ESC 25A` (`50 Hz` PWM / `DShot300`, no BEC), `BotNavigator`/`Orbit Sam` (`u-blox M10`), and `UART0` (`CP2102N`-only).

### What Could Have Been Done Better
1. Auditing the complete BOM and mission rules before pinning `target.h` peripherals would have exposed the 3-UART pinch (`RF-01`) and `MSP_WP` gap (`RF-04`) immediately.

### What Were the Good / Brilliant Parts
1. Modular feature gating in [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h) / [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk) plus strict [`aries_v3.ld#L164`](../src/platform/ARIES/link/aries_v3.ld#L164) and [`build_verify.sh`](../src/test/unit/aries/build_verify.sh) invariants let us quantify the `~101–128 KB` optimization budget accurately before writing flight navigation code.
