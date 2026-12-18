# Phase 10 M10 battery-sense bench capture

## 1. Traceability

2026-12-13, 15:16–15:18 IST. ARIESV3 THEJAS32 at 100 MHz, branch `optimization/m10-gps-betaflight-test`, committed baseline `d7f8c1a1b`. The build stamp in the capture matches the earlier M10 IST8310 bench build. The serial session provides no image hash. [COM9 capture](../../tempfiles/com9_20261213_151648_proxy.log#L55) · [IST8310 build and audit](phase_10_m10_ist8310_compass_bench.md) · [Optimization plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)

## 2. Outcome

The operator reported an initial pack-disconnected interval, then connected a pack that measured 16.2 V on a cell checker and ran the motors. Betaflight reported 5.52–7.77 V across the session. The ranges before and during the motor test overlap, and their medians differ by 0.15 V. The fault is in the battery-sense measurement path. The capture leaves the divider, wiring, ground and ADC input unresolved.

## 3. Capture verification rationale

A host Python decode joined the proxy's RX and TX hex chunks separately and checked each MSPv1 frame's length and XOR checksum. `MSP_ANALOG` supplied centivolts and `MSP_BATTERY_STATE` supplied detected cells. The first non-idle `MSP_SET_MOTOR` and the final idle command define the test window. The exact instant the battery was connected was not recorded. [MSP fields](../../src/main/msp/msp.c#L847) · [First motor command](../../tempfiles/com9_20261213_151648_proxy.log#L1115) · [Idle command](../../tempfiles/com9_20261213_151648_proxy.log#L8421)

## 4. Measurement path

The target selects ADC voltage metering and maps VBAT to ADS1015 channel `AIN0` on `I2C2`. `ADC_CH0` is `J10` pin 2 and takes the divided pack-sense signal. Betaflight derives cell count from the filtered pack voltage, so a false reading around 6 V can register as 2S. The voltage path holds its last displayed value when ADC data becomes invalid. [Target mapping](../../src/platform/ARIES/target/ARIESV3/target.h#L194) · [Pinout](../../knowledgebase/ARIES_V3_DATASHEET_ANALYSIS.md#L114) · [Cell count](../../src/main/sensors/battery.c#L205) · [ADC validity handling](../../src/main/sensors/voltage.c#L178)

## 5. Expected and observed outputs

A working sense input should report pack absence on USB alone and settle near the measured pack voltage once connected and calibrated.

| Window (IST) | `MSP_ANALOG` frames | Minimum / median / maximum | `MSP_BATTERY_STATE` cell counts |
| --- | ---: | --- | --- |
| Before first motor command, through 15:17:05.070 | 25 | 5.85 / 6.42 / 7.23 V | 25 × 0S |
| Motor test, 15:17:05.070 to 15:17:47.426 | 169 | 5.60 / 6.57 / 7.68 V | 64 × 0S, 105 × 2S |
| After final idle command | 148 | 5.52 / 6.485 / 7.77 V | 53 × 0S, 93 × 2S |

All 58 checksum-valid `MSP_SET_MOTOR` requests had success replies. Motor telemetry returned non-idle outputs between 15:17:05.209 and 15:17:47.365. The early voltage swing was already present while heartbeats showed `i2c2Err=0`. The counter reached five later in the session, leaving its contribution to later samples uncertain. An earlier open-input run produced 5.70–5.73 V with zero I2C2 errors. [Early heartbeat](../../tempfiles/com9_20261213_151648_proxy.log#L472) · [Later heartbeat](../../tempfiles/com9_20261213_151648_proxy.log#L14625) · [Earlier open-input observation](opt_phase_06_i2c_sensors_and_ads1015.md#L127)

## 6. Build audit scope

This is a capture analysis of the earlier M10 IST8310 bench image. Its original ten-point verification record is in the [IST8310 phase log](phase_10_m10_ist8310_compass_bench.md#ten-point-silicon-invariant-audit). Physical verification of the later [184,464-byte image](phase_10_m10_size_integrity.md) remains pending.

## 7. Conclusions and decision scores

| Decision | Score | Rationale |
| --- | --- | --- |
| Use verified firmware-reported voltage and cell count | 10/10 | The wire payload establishes the values sent to Configurator. |
| Use motor requests and output replies to bound the test | 9/10 | The capture identifies the motor window. Pack insertion time comes from the operator's report. |
| Measure the divided signal at the ADC before calibration | 10/10 | A scale change would amplify the existing swings. A voltage measurement on each side of the sense wire distinguishes an upstream divider or connection issue from a board-side sampling problem. |

With props removed and the motors stopped, compare the divided sense output at the power distribution board and at `ADC_CH0` relative to ARIES ground, first on USB alone and then with the pack connected. A signal that fails to change at the divider points upstream. A change at the divider that fails to reach `ADC_CH0` points to wiring or the ground reference. A stable change at `ADC_CH0` with no corresponding telemetry change points to the ADC sampling path. [ADS1015 input limits](../../knowledgebase/datasheets/ads1015.pdf)

## 8. INA219 follow-up

The operator connected the INA219 to external I2C0 and recorded another COM9 session at 17:05 IST on 2026-12-13. The build stamp was `Dec 13 2026 10:51:42`. The checksum-valid `MSP_BATTERY_CONFIG` reply at 17:05:15.301 contains `01 01` at the voltage- and current-source fields, selecting ADC for both. The 403 checksum-valid `MSP_ANALOG` replies ranged from 5.87 to 7.51 V with a median of 6.63 V. Of 402 `MSP_BATTERY_STATE` replies, 392 reported 2S and ten reported zero cells. All 104 heartbeats reported `i2c0Err=1` and `i2c2Err=1`. [Build stamp](../../tempfiles/com9_20261213_170503_proxy.log#L64) · [Battery configuration reply](../../tempfiles/com9_20261213_170503_proxy.log#L123)

The active metering path reads `ADC_CH0` and `ADC_CH1` through the onboard ADS1015 on I2C2 at `0x48`. The M10 firmware has no INA219 reader or meter source for the typical INA219 address `0x40` on I2C0. Wiring SDA and SCL therefore leaves the firmware reading the original analog input. The capture establishes the selected source. INA219 communication and measured pack voltage at the module still need their own verification. [MSP source fields](../../src/main/msp/msp.c#L987) · [ARIES source mapping](../../src/platform/ARIES/target/ARIESV3/target.h#L194) · [ADS1015 driver](../../src/platform/ARIES/adc_aries.c#L54) · [INA219 datasheet](../../knowledgebase/datasheets/ina219.pdf)

**Decision score 10/10** for checking the live meter-source fields against the target and driver. This confirms the firmware signal path independently of the Configurator label and aggregate I2C error counters.

## 9. Standalone INA219 bench sketch

The first Arduino build used VEGA `TwoWire(0)` on J10 and targeted address `0x40`. It configured 12-bit continuous bus-voltage conversions and decoded register `0x02` at 4 mV per count. The probe reports via UART0 at 115200 baud once per second. The cell count is a voltage-based estimate using the default Betaflight 4.30 V threshold. [Current sketch](../../tempfiles/phase_10/ina219_battery_monitor/ina219_battery_monitor.ino) · [INA219 register definitions](../../knowledgebase/datasheets/ina219.pdf) · [Betaflight estimate](../../src/main/sensors/battery.c#L205)

The host harness supplied 8.40, 16.20 and 25.20 V and verified 2S, 4S and 6S output. It also verified the one-second interval across timer wraparound, the I2C register transactions, handling of an incomplete read or NACK, and reconfiguration on recovery. The 16.20 V scenario produced `16.20 V | 4S (estimated)`.

Arduino CLI compiled `vega:riscv:aries_v3:upload_method=serialMethod` with VEGA core 1.1.3. The [BIN](../../tempfiles/phase_10/ina219_battery_monitor.bin) is 14,972 B and the [ELF](../../tempfiles/phase_10/ina219_battery_monitor.elf) is 203,436 B. Entry is `0x00202000`. Disassembly found 0 compressed and 0 M-extension instructions. Linked text, data and BSS total 16,060 B. The initial stack pointer is `0x00209EC0`, 32,448 B above the entry with 215,360 B of margin to the project's bootloader-safe SRAM ceiling. The provider for the serial upload path is VEGA Flasher. Physical verification awaits a host flash and serial capture.

**Decision score 10/10** for separating the INA219 bus read from the Betaflight meter configuration. The bench sketch exposes the module's measured voltage and flags communication failures before any firmware integration.

## 10. Raw register probe after banner-only output

The operator reported seeing the initial `ARIES I2C0 | address 0x40` banner with no subsequent output. The banner in the first build was printed before any INA219 transaction. VEGA `Wire` has unbounded waits for controller status bits, making a blocked I2C transfer one possible cause. The original report supplies no status snapshot, so the failed stage and electrical cause remain open. [VEGA Wire implementation](../../lib/vega-bsp/libraries/Wire/src/Wire.cpp#L139)

The revision prints `INA219 raw v2`, reads configuration register `0x00` and the two battery-voltage bytes at `0x02` immediately, and repeats at one-second intervals. It writes the register pointer and leaves the INA219 conversion settings intact. The direct I2C0 sequence follows the ARIES driver and limits each status wait to 2.5 ms. Failures print the register, stage, reason, `SR0` and `SR1`. [Current sketch](../../tempfiles/phase_10/ina219_battery_monitor/ina219_battery_monitor.ino) · [ARIES I2C sequence](../../src/platform/ARIES/bus_i2c_aries.c#L187)

The simulated controller verified exact write/read address bytes, raw data decoding, the 2S, 4S and 6S estimates, conversion-pending output, a stuck START, NACKs, a short receive and recovery. It also verified the one-second interval through 32-bit cycle-counter wrap. A simulated 16.20 V sample produced `INA219 config[0x00]=0x399F bus[0x02]=0x7E 0x92 | 16.20 V | 4S (estimated)`.

The VEGA ARIES v3 build produced a [6,812 B BIN](../../tempfiles/phase_10/ina219_battery_monitor_raw_v2.bin) and [168,880 B ELF](../../tempfiles/phase_10/ina219_battery_monitor_raw_v2.elf). Entry is `0x00202000`, with 0 compressed and 0 hardware M instructions. Linked text, data and BSS total 7,840 B. The initial stack pointer is `0x00207EA0`, 24,224 B from the entry, leaving 223,584 B to the bootloader-safe ceiling. The next user-flashed Serial Monitor capture can distinguish a direct I2C reply, a NACK and a controller timeout.

**Decision score 10/10** for capturing status before recovery and bounding each wait. The expected raw bytes and diagnosed failure preserve evidence even when the original symptom was a silent probe.

## 11. Per-byte FIFO probe after short read

The operator reported `error=short read` from v2. That branch requires the receive-complete flag followed by a receive-empty flag before two bytes were collected. The report establishes the firmware condition. The register, byte count and exact controller status from the board remain pending.

Version 3 follows the VEGA Wire pattern of checking FIFO availability separately for each byte, with a 2.5 ms deadline per byte. If the FIFO stays empty, the serial line includes `bytes=0/2` or `bytes=1/2` and prints any byte received before aborting. A simulated delayed second byte was decoded correctly. Simulated incomplete transactions reported both byte counts and preserved `0x39` in the one-byte configuration case. [Sketch](../../tempfiles/phase_10/ina219_battery_monitor/ina219_battery_monitor.ino) · [VEGA FIFO loop](../../lib/vega-bsp/libraries/Wire/src/Wire.cpp#L163)

The [BIN](../../tempfiles/phase_10/ina219_battery_monitor_raw_v3.bin) is 8,084 B and the [ELF](../../tempfiles/phase_10/ina219_battery_monitor_raw_v3.elf) is 173,856 B. The VEGA build enters at `0x00202000` and contains 0 compressed and 0 hardware M instructions. Linked text, data and BSS total 9,112 B. The initial stack pointer is `0x00208398`, 25,496 B from the entry, with 222,312 B of margin to the bootloader-safe ceiling. The next board capture will distinguish a delayed byte from an incomplete transfer.

**Decision score 10/10** for retaining the byte count and any data that arrived while keeping the FIFO wait bounded. This exposes the partial transfer even if the controller continues to assert receive-complete.

## 12. Valid INA219 reads with near-zero sense voltage

The 18:54:58–18:55:36 IST capture contains 38 complete INA219 reports. All returned configuration `0x399F`, the documented 32 V range with continuous conversions, and all bus words had the conversion-ready bit set. The capture contains no logged I2C errors. Of the 38 bus words, 36 were `0x0002` (0 mV), one was `0x02B2` at 18:55:21 (344 mV), and one was `0x0102` at 18:55:22 (128 mV). The operator reports the two nonzero readings appeared when disconnecting the battery. The capture does not independently timestamp the physical connector change. [COM9 capture](../../tempfiles/com9_20261213_185458_proxy.log#L90) · [INA219 datasheet](../../knowledgebase/datasheets/ina219.pdf)

The bus register already contains near-zero voltage data, and applying the documented 4 mV scaling reproduces the displayed values. This capture verifies I2C communication to the INA219. The remaining check is the voltage physically present at the module. With the pack connected and the motors stopped, measure both screw terminals relative to the module's `GND` header pin. TI defines bus voltage as `VIN−` relative to `GND`. With the voltage-only tap on `VIN+` and an intact onboard shunt, both terminals should sit near the measured pack voltage. A low `VIN+` points to the battery feed or ground reference. Pack voltage on `VIN+` with low `VIN−` calls for inspecting continuity through the terminal and shunt with power removed. Pack voltage on both terminals would shift the investigation to the module's analog path.

**Decision score 10/10** for verifying the documented register values before changing firmware or calibration. A direct measurement at each screw terminal can locate the remaining analog fault.

## 13. Hardware wiring debug and resolution (2026-12-17)

1. **Pre-fix COM10 captures ([`com10_20261217_184721_proxy.log`](../../tempfiles/com10_20261217_184721_proxy.log) and [`com10_20261217_190244_proxy.log`](../../tempfiles/com10_20261217_190244_proxy.log)):**
   - The `18:47` run recorded `688` INA219 lines: `627` bus reads (`254` at `0.00 V` / `0x0002`, `373` between `0.01 V` and `1.64 V` / `0x0CD2`), `58` `READ_DATA NACK` errors (`SR0=0xD2/0xDA`, `SR1=0x01`, `bytes=0/2`, including a `43 s` dropout), and `3` `config[0x00]=0xFFFF` reads (`conversion pending`).
   - After reseating `SCL0`/`SDA0`, the `19:02` run achieved **`0` NACKs and `0` `0xFFFF` reads** across all `147` lines (`config[0x00]=0x399F`, `CNVR=1`), while `bus[0x02]` still showed `97` zeros (`0.00 V`) and `50` samples (`0.01–1.31 V`) in a ~4 s aliased half-wave hum pattern on floating `IN−` (`320 kΩ` input impedance in [`ina219.pdf`](../../knowledgebase/datasheets/ina219.pdf#L1)).
2. **Physical root cause identified (`Vin+`/`Vin−` shunt short & missing common `GND`):**
   - The user reported wiring PDB red (`BAT+`) into the `Vin+` screw terminal and PDB black (`BAT−`) into the `Vin−` screw terminal. Because an INA219 breakout places its onboard shunt resistor across `Vin+` and `Vin−` and measures Bus Voltage `0x02` from `IN−` to `GND`, placing `BAT+`/`BAT−` across `Vin+`/`Vin−` shorts the pack across the shunt and pins `Vin−` to `0 V` (or leaves `IN−` floating if shunt/`GND` continuity is interrupted).
3. **`3.3 V` bench isolation & working resolution:**
   - With battery unplugged and common `GND` shared between ARIES and INA219: `3.3 V` directly on **`Vin−`** (`Vin+` empty) read constant **`3.29 V`**; `3.3 V` on **`Vin+`** (`Vin−` empty) read constant **`3.18–3.19 V`**.
   - Re-wiring PDB black (`BAT−`) to the shared breadboard `GND` rail and PDB red (`BAT+`) into **`Vin−`** (`Vin+` empty) gave steady `0.00 V` before battery connection, and the user confirmed **`"it worked"`** after connecting the battery (post-fix `.log` and exact pack voltage reading remain to be archived in `tempfiles/`).
   - Full forensic scoring, scaling breakdown (`INA219` fixed `4 mV/LSB` up to `26 V` vs. `U9` `ADS1015` `<= 3.3 V` external divider + `battery.c` per-cell thresholds), and handoff are recorded in [Retrospective Log 16](../../knowledgebase/retrospective_logs/16_RETROSPECTIVE_INA219_BATTERY_BENCH.md).
