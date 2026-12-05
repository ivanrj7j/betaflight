# Optimization Audit 03: NIDAR Ver 2.2 Whitelisted BOM & Subsystem Compatibility Dossier

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Authoritative Rulebook:** [`NIDAR-26-27-Rulebook-Ver_2_2.pdf`](../NIDAR-26-27-Rulebook-Ver_2_2.pdf) — `PS 3 Rules` `§8.32–8.46` (`Rulebook pp. 13–14` / `PDF pp. 18–19`), `PS 3 Problem Statement Brief` (`PDF pp. 38–43`), `Annexure 6` (`PDF p. 49`), **`Annexure 7 Whitelisted BOM` (`PDF p. 50`)**
- **Target Firmware & Hardware References:** [`target.h#L245-L265`](../../src/platform/ARIES/target/ARIESV3/target.h#L245-L265), [`pwm_motor_aries.c#L380-L381`](../../src/platform/ARIES/pwm_motor_aries.c#L380-L381), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L54-L165), [`02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md)
- **Verified Manufacturer & Product Sources (Retrieved `2026-12-05`):**
  - Reflex Drive (`araikwar@refelexdrive.in` per Annexure 7): [`RD S-Series ESC 25A`](https://reflexdrive.in/product/rd-s-series-esc-25a/), [`RD PDB 150A`](https://reflexdrive.in/product/rd-pdb-150a/), [`reflexdrive.in`](https://reflexdrive.in) (`RD3110 900KV` combo charts)
  - Botlabs Dynamics (`pranav.virmani@botlabdynamics.com`): [`BotNavigator GNSS V1 Module`](https://www.botlabdynamics.store/products/botnavigator-gnss-v1-module), [`Manual GPS`](https://www.botlabdynamics.store/pages/manual-gps)
  - AeroAtoms / Vyomastra (`aneesh.dn@vyomastra.in`): [`Orbit SAM`](https://aeroatoms.com/products/orbit-sam), [`docs.aeroatoms.com`](https://docs.aeroatoms.com/)
  - Enercomp (`jatin@enercomp.in`): [`TARANG TELE 86520`](https://enercomp.in/tarang-tele-86520), [`enercomp.in`](https://enercomp.in) (`Tarang Transmitter / GCS`, `Sarathi V1`)
  - Recnaile (`sales@recnaile.com`): [`REC BT-101`](https://recnaile.com/product/bt-101-remote-controller), [`REC CS-200A`](https://recnaile.com/product/rec-cs-200a-current-sensor), [`REC PDB-XT30`](https://recnaile.com/product/rec-pdb-xt30-power-distribution-board)
  - SVMFG (`kartikshah@shahputra.com`): [`svmfg.in`](https://svmfg.in) (`MPDB500A`, `CSB100A`/`200A`, `Hybrid BEC`)
  - FxUAV (`director@fxuav.com`): [`fxuav.com`](https://www.fxuav.com) (`FxMesh V1.2`)
- **Domain:** Verified vendor electrical/protocol specs for every Annexure 7 whitelisted component, ARIES v3.0 compatibility flags, and remaining `[PENDING CONFIRMATION]` items.

---

## 2. Annexure 7 Whitelisted BOM (`PDF p. 50`) vs. ARIES v3.0 Compatibility Matrix

| # | Component | Whitelisted Options (`Annexure 7`, `PDF p. 50`) | Verified Vendor Specs & Primary Source | ARIES v3.0 Integration & Risk Flag |
| :-: | :--- | :--- | :--- | :--- |
| **1** | **Flight Controller** | **ARIES v3 (VEGA)** — C-DAC | THEJAS32 / VEGA ET1031 @ `100 MHz`, `256 KB` SRAM (`242 KB` usable in [`aries_v3.ld#L28`](../../src/platform/ARIES/link/aries_v3.ld#L28)), `2 MB` `AT25SF161` (`SPI3`), `ADS1015` (`I2C2`), `3.3V` I/O (`12 mA` max/pin), `7–12V` VIN or `5V` USB ([`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) pp. 2, 4, 11–16/17). | **🟢 GF-01/GF-05:** Sole processing platform (`§8.32`, `PDF p. 41 §5`). Power from external `5V` BEC + low-ESR cap. |
| **2** | **Airframe** | Shared CAD File (Self-Printed, India) | Custom CAD airframe (`Annexure 7` row 2); note `§8.30` (`Rulebook p. 13`/`PDF p. 18`) mandates propeller guards in the preceding block (confirm PS3 applicability at `4A`/`4C`). | **🟡 YF-08:** Verify IMU vibration isolation (`ICM-42688P` on `SPI0`) and ARIES v3 (`69 × 53 mm`, DS p. 2/17) clearance. |
| **3** | **Motors** | **`3110 900kv`** — Reflex Drive | `RD3110 900KV` outrunner for `3S–6S` multirotors, tested by Reflex Drive with `RD S-Series ESC 25A` + `1045` 2-blade props ([`reflexdrive.in`](https://reflexdrive.in)). | **🟢 Standard:** Driven via `RD S-Series ESC 25A` from [`PA1`–`PA4`](../../src/platform/ARIES/target/ARIESV3/target.h#L247-L250). |
| **4** | **ESCs** | **`RD S-Series ESC 25A`** — Reflex Drive | `2S–6S` LiPo, `20A` continuous (`12.5 m/s` airflow @ `30°C`), **`PWM` (`1100–1900 us`, `50 Hz` recommended)** and **`DShot300`**, **NO built-in BEC** ([`reflexdrive.in/product/rd-s-series-esc-25a/`](https://reflexdrive.in/product/rd-s-series-esc-25a/)). | **🔴 RF-07:** Current [`target.h#L245-L246`](../../src/platform/ARIES/target/ARIESV3/target.h#L245-L246) & [`pwm_motor_aries.c#L380`](../../src/platform/ARIES/pwm_motor_aries.c#L380) output `400 Hz` `1000–2000 us` PWM (no `DShot300`). Must bench-test `400 Hz` vs `50 Hz` & supply external `5V` BEC. |
| **5** | **Propellers** | `10"` diameter, `2-blade`, `5 mm` bore | Any **non-Chinese** source (`Annexure 7` row 5, `PDF p. 50`; `§8.42–8.43`). | **🟡 YF-08:** Archive vendor invoice & country of origin for BOM audit. |
| **6A** | **GNSS Option 1** | **`BotNavigator GNSS V1`** — Botlabs Dynamics | **u-blox M10 (`UBX-M10050`)** + **`LIS3MDLTR`** compass, `3.3V–5V` supply, UART (`115200 bps`, `UBX` protocol; M10 supports `NMEA`) + I2C (compass), SAW filter, `25×25 mm`, `9 g` ([`botlabdynamics.store`](https://www.botlabdynamics.store/products/botnavigator-gnss-v1-module), [Manual](https://www.botlabdynamics.store/pages/manual-gps)). | **🟢 GF-02:** Best electrical match (`3.3V–5V`, `UBX` + `LIS3MDL` driver exists in [`compass_lis3mdl.c`](../../src/main/drivers/compass/compass_lis3mdl.c)). |
| **6B** | **GNSS Option 2** | **`Orbit Sam`** — AeroAtoms (Vyomastra) | **u-blox `SAM-M10Q`** (`UBX` & `NMEA`, up to `18 Hz`) + **`IST8310`** compass, **`5V` supply** (`< 40 mA`), UART (`38400` default) + I2C, `20×20 mm`, `9.1 g` ([`aeroatoms.com/products/orbit-sam`](https://aeroatoms.com/products/orbit-sam), [`docs.aeroatoms.com`](https://docs.aeroatoms.com/)). | **🟡 YF-05:** Needs `5V` power (`[PENDING VENDOR CONFIRMATION]` that UART/I2C TX/SDA are `3.3V` safe, not `5V`); [`compass_ist8310.c`](../../src/main/drivers/compass/compass_ist8310.c) exists in repo. |
| **7A** | **RC Option 1** | **`TARANG - RC`** — Enercomp | Enercomp `Tarang Transmitter / GCS` combines `8–18 ch` RC + `MAVLink` telemetry (`865–867 MHz` / `2.4 GHz`); Enercomp FCs use `SBUS` ([`enercomp.in`](https://enercomp.in)). | **🔴 RF-01 / RF-02:** Exact air-side `TARANG - RC` receiver output (`SBUS` vs `PPM` vs combined `MAVLink RC+Telemetry`) is `[PENDING VENDOR/TEAM CONFIRMATION]`; no CRSF listed. |
| **7B** | **RC Option 2** | **`REC BT-101`** — Recnaile | `867.5 MHz` LoRa, up to `2 km` LOS, `8 ch` (`12-bit`), outputs **`SBUS`, `PPM`, or `PWM`** (compatible w/ Betaflight/INAV/PX4/ArduPilot; **no CRSF**) ([`recnaile.com/product/bt-101-remote-controller`](https://recnaile.com/product/bt-101-remote-controller)). | **🔴 RF-01 / RF-02:** [`target.h#L112,L264`](../../src/platform/ARIES/target/ARIESV3/target.h#L112) only enables `CRSF`. Using `PPM` on a free `EXTI` GPIO avoids both `RF-01` (3-UART pinch) and `RF-02` (uninverted 16550 vs `SBUS`). |
| **8** | **Battery** | `3S/4S`, `2200–4200 mAh`, `35–40C` | Any **non-Chinese** pack (`Annexure 7` row 8, `PDF p. 50`; matches `3110 900KV` `3S–6S` and `RD PDB` `3S`/`4S`). | **🟡 YF-06 / YF-08:** On `3S`, `RD PDB 150A` runs only `5V` output (`12V` rail requires `4S–12S`). Verify pack country of origin. |
| **9A** | **PDB Option 1** | **`RD PDB 150A Advanced`** — Reflex Drive | `4S–12S` (`3S`: power dist + `5V` only), `100A` cont / `150A` peak (`30 s`), **`BEC1 5V/3A`**, **`BEC2 5V/3A` or `12V/3A`** (`3A` combined max), `±2%` analog V/I monitor ([`reflexdrive.in/product/rd-pdb-150a/`](https://reflexdrive.in/product/rd-pdb-150a/)). | **🟡 YF-06:** Exact analog sense max output (`<= 3.3V` vs `6.6V`) is `[PENDING VENDOR CONFIRMATION]` before wiring to `U9` [`J10_2/4`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf). |
| **9B** | **PDB Option 2** | **`SVMFG - PDB`** (`MPDB` / `CSB` / `Hybrid BEC`) — SVMFG | `MPDB500A` (`4S–14S`, `5V/3A` + `12V/3A`), `CSB100A/200A` (Allegro Hall sensors), `Hybrid BEC` (`5.35V/3A` + `+5.00V ±0.03V` LDO) ([`svmfg.in`](https://svmfg.in)). | **🟡 YF-06:** Confirm purchased `CSB` model (`50/100/200A`) analog voltage range (`<= 3.3V` for `ADS1015`) before connecting to `J10_2/4`. |
| **9C** | **PDB Option 3** | **`REC - PDB`** (`REC CS-200A` + `REC PDB`) — Recnaile | `REC CS-200A`: `200A`, `<= 14S` (`58.8V`), **`5V/3A` BEC**, **protected analog V/I outputs clamped `<= 3.3V`** ([`recnaile.com/product/rec-cs-200a-current-sensor`](https://recnaile.com/product/rec-cs-200a-current-sensor)); `REC PDB-XT30` (`100A`) / `PDB-XT60` (`150A`) ([`rec-pdb-xt30`](https://recnaile.com/product/rec-pdb-xt30-power-distribution-board)). | **🟢 Voltage Safety:** Native `<= 3.3V` sense clamp protects `ADS1015` / `J10` against overvoltage. |
| **10A** | **Comm Option 1** | **`TARANG TELE 86520`** — Enercomp | **`865–867 MHz`** FHSS/GFSK (SiK-compatible MAVLink), `+20 dBm`, `-120 dBm`, `8 km` LOS, **`3.3V–5V` DC**, `UART` (`57600` throughput / `250 kbps` air), `18 g` ([`enercomp.in/tarang-tele-86520`](https://enercomp.in/tarang-tele-86520)). | **🟢 GF-03:** India license-free ISM band, `3.3–5V` UART, direct Mission Planner / QGC MAVLink match. |
| **10B** | **Comm Option 2** | **`FxMesh V1.2`** — FxUAV | **`902–928 MHz`** FHSS, `100 mW–1 W`, `-108 dBm`, `276 kbps`, `50 km`, **`3.3V` TTL UART**, **`9–55V` DC** (`3S–12S` direct) ([`fxuav.com`](https://www.fxuav.com)). | **🟡 YF-01:** `902–928 MHz` is US ISM band (verify India compliance / organiser clearance); requires battery power (`9–55V`), not `5V` BEC. |
| **AUX** | **Barometer** *(Not in BOM!)* | External `3.3V` I2C Baro (`BMP280`/`BMP388`/`DPS310`) | Not on ARIES v3.0 ([`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf)) or `BotNavigator`/`Orbit Sam`; required for `±1 m` AltHold (`50` pts, `PDF p. 27`). Allowed per `Annexure 7 Note 2` (`PDF p. 50`) if non-Chinese. | **🟡 YF-05 / YF-08:** Source a non-Chinese `3.3V` I2C module for `I2C0` (`J10_10/12`, DS p. 13/17) and document origin/invoice. |

---

## 3. Recommended Hardware Pairing Stack (Lowest Risk)

1. **GNSS + Compass:** **`BotNavigator GNSS V1`** (`3.3V–5V`, `UBX-M10050` + `LIS3MDLTR` on `UART2` `J5` + `I2C0` `J10`).
2. **Telemetry Link:** **`TARANG TELE 86520`** (`865–867 MHz`, `3.3V–5V` UART on `UART1` `J2`, native SiK MAVLink).
3. **RC Receiver:** **`REC BT-101`** in **`PPM`** on one `OWNER_FREE` `EXTI` GPIO (`PA16..21`/`PA25..31` — eliminates `RF-01` & `RF-02`), **or** **`TARANG - RC`** if verified to multiplex RC + MAVLink over a single UART.
4. **Power + Sensing:** **`REC PDB-XT60` + `REC CS-200A`** (`<= 3.3V` clamped sense + `5V/3A` BEC) **or** **`RD PDB 150A Advanced`** (once analog divider output `<= 3.3V` is confirmed).
5. **Auxiliary Baro:** Non-Chinese `3.3V` **`BMP280` / `BMP388` / `DPS310`** on `I2C0` (`J10_10/12`, shared pull-ups with GNSS compass).

---

## 4. Open Items Requiring Team / Vendor / Bench Confirmation

- **[PENDING CONFIRMATION 1]:** Exact BOM selections (`GNSS`, `RC`, `Telemetry`, `PDB`) procured by the team.
- **[PENDING CONFIRMATION 2]:** `TARANG - RC` receiver wire protocol (`SBUS` vs `PPM` vs combined `MAVLink` UART) and `REC BT-101` `PPM` polarity/frame rate on oscilloscope; plus whether `§8.30` propeller guards (`Rulebook p. 13`/`PDF p. 18`) are enforced during `PS 3` `4C`.
- **[PENDING CONFIRMATION 3]:** Bench test of `RD S-Series ESC 25A` at [`target.h#L246`](../../src/platform/ARIES/target/ARIESV3/target.h#L246) `400 Hz` (`1000–2000 us`) vs. vendor-recommended `50 Hz` (`1100–1900 us`) — props **OFF**, BEC + low-ESR cap attached.
- **[PENDING CONFIRMATION 4]:** Chosen PDB's exact `V_BAT` / `I_BAT` analog divider ceiling (`<= 3.3V`) + silicon `I2C2` readback of `U9` (`ADS1015` @ `0x48`).
- **[PENDING CONFIRMATION 5]:** Selected non-Chinese `3.3V` Barometer and full component origin invoices (`§8.42–8.43`, `Rulebook p. 14` / `PDF pp. 40, 50`).

---

## 5. Decision Scoring & Deep-Dive Critique (0 to 10)

| Decision / Selection | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **`BotNavigator GNSS V1` + `TARANG TELE 86520` + `REC BT-101 (PPM)`** | **9.5/10** | Directly reconciles vendor specs against `ARIES v3.0` (`2` header UARTs, uninverted 16550, `3.3V` I/O), solving `RF-01`, `RF-02`, and `YF-01` together. |
| **Mandatory Bench Verification of `RD S-Series ESC 25A` PWM Rate** | **9.0/10** | Directly avoids deploying `400 Hz` [`pwm_motor_aries.c#L380`](../../src/platform/ARIES/pwm_motor_aries.c#L380) against a `50 Hz`-recommended ESC without physical validation. |
| **Sourcing Non-Chinese Barometer + Confirming PDB `<= 3.3V` Sense** | **9.0/10** | Closes the missing-baro gap for `±1 m` AltHold (`PDF p. 27`) while protecting [`J10_2..8` / `U9`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) (`ADS1015`) from overvoltage. |

### Deep-Dive Critique
- **What Went Wrong Previously:** Prior notes assumed ExpressLRS `CRSF` (`target.h#L264`), generic high-rate ESCs, and 3 usable UARTs without checking vendor datasheets or the ARIES header map.
- **What Could Have Been Done Better:** Checking Annexure 7 vendor pages upfront immediately uncovered `REC BT-101` (`SBUS/PPM/PWM`), `RD S-Series ESC 25A` (`50 Hz` PWM / `DShot300`, no BEC), `FxMesh V1.2` (`902–928 MHz`), and `BotNavigator`/`Orbit Sam` I2C compasses.
- **What Were the Good Parts:** Using verified `u-blox M10` + built-in `LIS3MDL`/`IST8310` drivers plus `TARANG TELE 86520` (`865–867 MHz` SiK MAVLink) yields clean drop-in compliance with Annexure 7.
