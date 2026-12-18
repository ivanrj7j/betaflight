# Retrospective Log 16: INA219 I2C0 battery-voltage probe bench debug and wiring resolution

## 1. Executive summary and file traceability

- **Domain:** Standalone external INA219 (`0x40`) battery-voltage bench probe on ARIES v3.0 `I2C0`, plus datasheet cross-check of scaling and min/max voltage thresholds across INA219 and onboard `U9` ADS1015 (`I2C2` @ `0x48`).
- **Primary capture log:** [Phase 10 M10 battery-sense capture](../../logs/dev/phase_10_m10_battery_sense_capture.md#13-hardware-wiring-debug-and-resolution-2026-12-17).
- **Probe source and wiring diagram:** [`ina219_battery_monitor.ino`](../../tempfiles/older%20files/phase_10/ina219_battery_monitor/ina219_battery_monitor.ino) (`v3`) and [`ina219_voltage_only_wiring.py`](../../tempfiles/older%20files/phase_10/ina219_voltage_only_wiring.py).
- **Physical captures:** [Dec 13 COM9 capture](../../tempfiles/older%20files/com9_20261213_185458_proxy.log), [Dec 17 `18:47` COM10 capture](../../tempfiles/com10_20261217_184721_proxy.log), and [Dec 17 `19:02` COM10 capture](../../tempfiles/com10_20261217_190244_proxy.log).
- **Datasheets & Betaflight references:** [`ina219.pdf`](../datasheets/ina219.pdf) (TI SBOS448G), [`ads1015.pdf`](../datasheets/ads1015.pdf), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c#L75-L87), [`voltage.c`](../../src/main/sensors/voltage.c#L161-L166), [`battery.c`](../../src/main/sensors/battery.c#L114-L133), and [Knowledge Gaps Register](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#gap-4-analog-adc-telemetry-u9-external-adc-on-i2c2--0x10001000-vs-sdk-adch).

The standalone `INA219 raw v3` sketch read valid `config[0x00]=0x399F` (`BRNG=1`, `32 V` FSR, `CNVR=1`) over `I2C0`, yet both disconnected and battery-connected runs showed mostly `0.00 V` (`0x0002`) punctuated by `0.01–1.64 V` bursts. Forensic log analysis separated two distinct issues:

1. **Intermittent I2C contact (`18:47` -> `19:02`):** [`com10_20261217_184721_proxy.log`](../../tempfiles/com10_20261217_184721_proxy.log) logged `58` `stage=READ_DATA error=NACK SR0=0xD2/0xDA SR1=0x01 bytes=0/2` errors (including a `43 s` dropout) and `3` `config[0x00]=0xFFFF` reads. Reseating `SCL0`/`SDA0` eliminated all bus errors (`0` NACKs and `0` `0xFFFF` across `147` samples in [`com10_20261217_190244_proxy.log`](../../tempfiles/com10_20261217_190244_proxy.log)), proving the `I2C0` link and INA219 digital core were healthy.
2. **Analog miswiring (`Vin+`/`Vin−` screw terminals & missing common `GND`):** The user reported wiring PDB red (`BAT+`) to the **`Vin+`** screw terminal and PDB black (`BAT−`) to the **`Vin−`** screw terminal. Per [`ina219.pdf`](../datasheets/ina219.pdf) (pp. 3, 5, 9), `IN+` and `IN−` sit across an **onboard low-ohm current-sense shunt resistor** (`R100`), and Bus Voltage register `0x02` measures **`IN−` to `GND`** (`320 kΩ` input impedance). Connecting `BAT+`/`BAT−` across `Vin+`/`Vin−` shorts the battery across the shunt and forces `Vin−` to `0 V` (or leaves `IN−` floating with `~4 s` aliased 50/60 Hz AC hum `0.01–1.31 V` when `GND`/shunt continuity is open).

Isolated `3.3 V` bench checks (battery unplugged, common `GND` tied to ARIES and INA219) confirmed **`3.29 V`** steady when applying `3.3 V` directly to **`Vin−`** (`Vin+` empty) and **`3.18–3.19 V`** when applying `3.3 V` to **`Vin+`** (`Vin−` empty). Moving PDB black (`BAT−`) to the common `GND` strip and PDB red (`BAT+`) to **`Vin−`** (leaving `Vin+` empty) gave steady `0.00 V` before battery insertion and was confirmed working by the user upon connecting the battery (`2026-12-17 19:44 +05:30`; no post-fix serial capture or exact pack voltage was archived in `tempfiles/`).

---

## 2. Decision and action scoring rubric (0 to 10)

| Decision or assumption | Score | Evaluation rationale |
| :--- | :---: | :--- |
| **Verify INA219 registers, bitfields, and scaling directly in `ina219.pdf` before writing tests** | **10/10** | Confirmed `0x40` address, `26 V` pin rating, `0x399F` POR (`BRNG=1`, `32 V` FSR), `(reg0x02 >> 3) * 4 mV` scaling, `IN−`-to-`GND` bus reference, and `320 kΩ` impedance before touching code. |
| **Separate I2C communication health from analog `0.00 V` + hum via the two `COM10` captures** | **10/10** | Comparing `58` NACKs + `3` `0xFFFF` in `18:47` against `0` NACKs in `19:02` proved I2C0 was clean and identified the `~4 s` periodic `0.01–1.31 V` waveform as AC mains hum on floating `IN−`. |
| **Check the user's exact screw-terminal wiring before recommending voltage-threshold or firmware edits** | **10/10** | Asking for the physical hookup uncovered `BAT+ -> Vin+` and `BAT− -> Vin−` across the onboard shunt—catching both the short-circuit hazard and the exact electrical reason `bus[0x02]` read `0 V`. |
| **Gate hardware isolation with safe `3.3 V` jumper tests (`Vin−` first, then `Vin+`) before reconnecting LiPo** | **10/10** | Proved `Vin− = 3.29 V` (healthy silicon/ADC/I2C) and `Vin+ = 3.18–3.19 V` without risking a high-current pack, while revealing a slight `~0.10 V` drop through the stressed shunt path. |
| **Document `INA219` vs. `U9 ADS1015` voltage scaling and Betaflight per-cell min/max distinction** | **9/10** | Prevented confusing INA219's fixed `4 mV/LSB` (`0..26 V`) bus register with `U9`'s mandatory external `<= 3.3 V` divider + `vbatscale = 110` placeholder, and clarified that `vbatmincellvoltage`/`vbatmaxcellvoltage` affect cell detection/alarms rather than raw scaling. |
| **Prior `ina219_voltage_only_wiring.py` recommendation (`BAT+ -> Vin+`, `Vin−` empty) without warning against `BAT−` in `Vin−`** | **4/10** | While its diagram showed `Vin−` empty and dashed `BAT− -> GND`, relying on the onboard shunt `Vin+ -> Vin−` hides both shunt-loss/burn failure and fails to warn beginners that screw terminals `Vin+`/`Vin−` are NOT `+`/`−` power inputs. |
| **Conclude session without archiving a post-fix `.log` capture of the working battery voltage** | **6/10** | User confirmed `"it worked"` after applying common `GND` + `BAT+ -> Vin−`, proving the bench fix, though an archived `.log` + multimeter comparison still needs capture before Betaflight integration. |

---

## 3. Deep-dive critique

### What went wrong

1. **Terminal-name confusion (`Vin+` / `Vin−` as battery polarity):** Users without prior current-shunt breakout experience naturally interpret screw terminals labeled `Vin+` and `Vin−` as battery `+` and `−`. Because the breakout places a low-ohm shunt resistor across `Vin+` and `Vin−`, connecting `BAT+` and `BAT−` there shorts the pack and holds `IN−` at `0 V` (or opens the shunt and leaves `IN−` floating).
2. **Floating `IN−` AC hum masked as sensor data (`com10_20261217_190244_proxy.log`):** Because `IN−` has `320 kΩ` input impedance (`ina219.pdf` p. 5), an open or unreferenced `IN−` wire acts as an antenna, creating `0.01–1.64 V` half-wave rectified hum pulses (`0.00, 0.00, 0.22, 0.02, 0.00...`) between `0x0002` zeros—making an open-circuit fault look like intermittent real voltage.
3. **Intermittent breadboard/jumper contacts (`com10_20261217_184721_proxy.log`):** Loose `SCL`/`SDA`/wire contacts caused `58` `READ_DATA NACK` errors and `3` `0xFFFF` (`SDA` stuck high) samples before `SCL0`/`SDA0` were reseated, and a loose edge-touch ground connection can likewise leave `BAT−` unreferenced to `GND`.

### What could have been done better

1. Instruct beginners to wire `BAT+` directly to **`Vin−`** (or verify `Vin+` ↔ `Vin−` resistance unpowered) for voltage-only sensing, rather than assuming `Vin+` propagates cleanly to `Vin−`.
2. Require a `3.3 V` test check and common-ground continuity check in any standalone voltage-probe runbook *before* plugging in a LiPo battery.
3. Archive a short `com_proxy.py` capture once the battery reads cleanly so pack voltage vs. multimeter delta is logged alongside the fix.

### What were the good / brilliant parts

1. **Register + waveform forensics:** Inspecting `SR0=0xD2/0xDA SR1=0x01`, `0xFFFF`, `0x399F`, and the 4-second beat in `bus[0x02]` immediately separated transient `I2C0` contact dropouts (`18:47`) from the steady-state analog `IN−` reference problem (`19:02`).
2. **Zero-risk `3.3 V` isolation:** Injecting `3.3 V` into `Vin−` (`3.29 V`) and `Vin+` (`3.18–3.19 V`) proved silicon health and pin routing in 60 seconds with zero battery risk.

---

## 4. Verified wiring, scaling reference, and next bench handoff

- **Verified safe voltage-only INA219 wiring (`<= 26 V` max):**
  - `INA219 VCC` → `ARIES 3.3 V`
  - `INA219 GND` + `ARIES GND` + **PDB black (`BAT−`)** → **shared continuous `GND` rail** (never put `BAT−` in `Vin+` or `Vin−`!)
  - `INA219 SCL` → `ARIES SCL0` (`J10` pin 12); `INA219 SDA` → `ARIES SDA0` (`J10` pin 10)
  - **`Vin−` screw terminal** → **PDB red (`BAT+`)** *(more direct than `Vin+`, avoiding the `~0.10 V` drop seen via `Vin+`)*; **`Vin+` screw terminal** → **empty**.
- **Scaling & threshold ground truths verified:**
  - **INA219 (`I2C0` `0x40`):** `0..26 V` direct pin input; `BRNG=1` (`32 V` FSR, `0x399F` POR); `mV = (reg0x02 >> 3) * 4`; standalone `3000`/`4300`/`26000 mV` constants affect only `NS (estimated)` text.
  - **`U9` ADS1015 (`I2C2` `0x48`):** `AINx` limited to `<= 3.3 V` (`VDD=3.3 V`); requires an external divider + two-stage scaling (`adc_aries.c` `0..1650` -> `0..4095`, `voltage.c` `voltageAdcToVoltage()` with `DEFAULT_VOLTAGE_METER_SCALE = 110` still `[PENDING TEAM CONFIRMATION]`); Betaflight `vbatmaxcellvoltage` (`4.30 V`) / `vbatmincellvoltage` (`3.30 V`) govern cell count and alarms.
- **Pending items:** Capture a post-fix `.log` + multimeter cross-check for INA219, confirm whether Betaflight battery sensing will target onboard `U9` ADS1015 (and exact PDB divider ratio) or external INA219 `I2C0`, and author unit tests once scope is chosen.
