# Critical Knowledge Gaps, Hardware Boundaries & Assumption Guardrails

> **MANDATORY POLICY FOR ALL AGENTS AND DEVELOPERS:**  
> When operating on this repository, **NEVER ASSUME OR GUESS** hardware parameters, pinout behaviors, or protocol requirements.  
> If a task touches any subsystem documented below that is marked with **[PENDING TEAM CONFIRMATION]**, you **MUST NOT** hallucinate an implementation. You must present the verified boundaries, state the open questions, and request user/team confirmation.

---

## 1. Summary of Identified Knowledge Gaps

```mermaid
graph TD
    subgraph SENSORS ["1. IMU & Sensor Subsystem"]
        G1["IMU Breakout Model & Axis Alignment"]
        G1_DESC["Exact sensor (ICM42688P vs BMI270 vs MPU6000), 3.3V LDO, DRDY on PA0, Board Orientation"]
    end

    subgraph RC_RX ["2. Radio Control & Inversion"]
        G2["RC Protocol & Hardware Inversion Reality"]
        G2_DESC["16550 UART lacks hardware pin inverter; CRSF/ELRS (420k, Divisor 15) vs SBUS inverted logic"]
    end

    subgraph ACTUATORS ["3. Motor ESC Signaling"]
        G3["ESC Protocol & PWM Constraints"]
        G3_DESC["4-in-1 ESC type, OneShot125 vs DShot; Timer 1 IRQ 8 deadline scheduler limits"]
    end

    subgraph ADC_VBAT ["4. Analog & Battery Telemetry"]
        G4["I2C ADC (U9) vs Internal 0x10001000"]
        G4_DESC["External U9 chip on I2C2 (Header J10) vs VEGA SDK internal ADC register block 0x10001000"]
    end

    subgraph FLASH_PERSIST ["5. Non-Volatile Parameter Persistence"]
        G5["SPI3 Flash Persistence vs CONFIG_IN_RAM"]
        G5_DESC["No-XIP reality; 0x20000000 causes mcause=7; true persistent storage requires SPI3 (0x10200200)"]
    end

    subgraph BOOT_FLASH ["6. Board Flashing & Boot Jumpers"]
        G6["Flashing Runbook & Jumper Configuration"]
        G6_DESC["BOOT_SEL on J12, XMODEM transfer at 0x00200000, vega_flasher.py / OpenOCD binary offsets"]
    end
```

---

## 2. Granular Gap Breakdown & Strict Assumption Guardrails

### Gap 1: Physical IMU Model, Wiring & Axis Alignment
* **Current Knowledge Base Reality:**
  - Header J1 exposes `SPI0` pins: `PA5` (SCK), `PA6` (MISO), `PA7` (MOSI), `PA8` (CS), and `PA0` (`EXTI` DRDY).
  - Driver `bus_spi_aries.c` clamps SCK to **12.5 MHz** (Divisor 1) to respect the 24.0 MHz maximum specification of high-grade sensors like ICM-42688P.
* **The Gap [PENDING TEAM CONFIRMATION]:**
  - **Specific Sensor Model:** Which sensor breakout is physically mounted to Header J1 on the drone/bench setup? (e.g., ICM-42688P, BMI270, MPU6000, or an indigenous Indian MEMS IMU?)
  - **Voltage Supply:** Does the breakout accept 3.3V directly from Header J1, or does it require 5V from an external BEC?
  - **Sensor Orientation:** Betaflight calculates roll/pitch/yaw using `CW0`, `CW90`, `CW180`, `CW270`, or `CUSTOM` matrix alignment. An incorrect orientation causes instant flyaways upon takeoff!
* **Guardrail Rule for Agents:**
  > **DO NOT** hardcode sensor orientation or assume a specific IMU model without verifying `target.h` against the user's physical sensor board. If sensor data reads inverted or axes swap, immediately prompt the user for physical module orientation.

---

### Gap 2: RC Receiver Protocol & Serial Inversion Realities
* **Current Knowledge Base Reality:**
  - The [ARIES target](../src/platform/ARIES/target/ARIESV3/target.h#L336) selects `UART1` for CRSF. Physical TX and RX are `J2_13` and `J2_15`, with firmware tags `PB2` and `PB3`, respectively.
  - For a 100 MHz APB clock, standard 420,000 baud generates:
    $$\text{Divisor} = \frac{100{,}000{,}000}{16 \times 420{,}000} \approx 14.88 \implies \text{Divisor } 15 \ (416{,}666.7\text{ baud}, -0.79\%\text{ error})$$
* **The Gap [CRITICAL SILICON LIMITATION]:**
  - **No Hardware Inverter on 16550 UART:** Unlike STM32F3/F7/H7, the THEJAS32 16550 UART has **no internal hardware signal inverters**.
  - **SBUS / SmartPort Limitation:** Standard inverted SBUS requires external inversion before entering `J2_15`. The current ARIES target also needs an SBUS-enabled firmware build for that protocol.
  - **CRSF / ExpressLRS Compatibility:** The [standalone ER8 bench](../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture) verified direct, non-inverted CRSF on `J2_15`. Four captures yielded 17,009 RC frames and 692 link-statistics frames with zero observed CRC errors, record gaps or UART losses. Receiver failsafe, return telemetry, and Configurator behavior with the full Betaflight build remain open.
* **Guardrail Rule for Agents:**
  > **DO NOT** configure SBUS or SmartPort telemetry without explicitly alerting the user that an external hardware inverter is electrically required. Recommend **ExpressLRS (CRSF)** at 420,000 baud as the native non-inverted protocol for ARIES v3, and verify whether NIDAR Ver 2.2 whitelisted receivers (`TARANG - RC` / [`REC BT-101`](https://recnaile.com/product/bt-101-remote-controller) — `SBUS`/`PPM`/`PWM`) require external inversion on `UART1 RX` (`PB3` / `J2_15` per [`io_def_generated.h#L116-L135`](../src/platform/ARIES/io_def_generated.h#L116-L135)) or should run `PPM` on a free GPIO.

---

### Gap 3: Physical ESC Hardware & Protocol Selection
* **Current Knowledge Base Reality:**
  - Motor outputs 1..4 (`PA1`–`PA4`) use Hardware Timer 1 (IRQ 8) ascending deadline event scheduling.
  - Generates 400 Hz Standard PWM ($1000\text{--}2000\,\mu\text{s}$) or OneShot125 ($125\text{--}250\,\mu\text{s}$) consuming $< 3\,\mu\text{s}$ CPU total.
* **The Gap [PENDING TEAM CONFIRMATION]:**
  - **ESC Protocol Support:** [`NIDAR-26-27-Rulebook-Ver_2_2.pdf`](NIDAR-26-27-Rulebook-Ver_2_2.pdf) `Annexure 7` (`PDF p. 50`) prescribes [`RD S-Series ESC 25A`](https://reflexdrive.in/product/rd-s-series-esc-25a/) (`PWM` `1100–1900 us` `50 Hz` rec., `DShot300`, **NO BEC**) with `3110 900kv` motors. Does `RD S-Series ESC 25A` accept [`target.h#L246`](../src/platform/ARIES/target/ARIESV3/target.h#L246) `400 Hz` PWM ([`pwm_motor_aries.c#L380`](../src/platform/ARIES/pwm_motor_aries.c#L380)), or require `50–200 Hz`?
  - **DShot Feasibility:** THEJAS32 lacks STM32-style timer DMA burst engines. Bit-banged DShot300 requires tight timing loops that conflict with soft-float processing.
* **Guardrail Rule for Agents:**
  > **DO NOT** attempt to write a bit-banged DShot driver on THEJAS32 unless Timer 1 OneShot125 is proven insufficient. OneShot125 provides sub-millisecond response latency with zero CPU blocking overhead.

---

### Gap 4: Analog ADC Telemetry (`U9` External ADC on `I2C2` / `0x10001000` vs. SDK `adc.h`)
* **Current Knowledge Base Reality:**
  - `oldfiles/logs/ARIESv3 0_Datasheet_14-10-24.pdf` ([`ARIES_V3_DATASHEET_ANALYSIS.md`](ARIES_V3_DATASHEET_ANALYSIS.md)) confirms Header `J10` analog inputs (`ADC_CH0`–`ADC_CH3`) connect to **`U9`**, an external 4-channel I2C ADC chip wired to **`I2C2` dedicated SoC Pin 32 (`SCL` -> `U9_10`) and Pin 31 (`SDA` -> `U9_9`)** (NOT `PA32`/`PA31`; `PA32` does not exist and `PA31` is Header `J9` GPIO31).
  - Official VEGA Arduino BSP ([`lib/vega-bsp/thejas32/include/platform.h#L17,L71`](../lib/vega-bsp/thejas32/include/platform.h#L17) and [`Wire8.cpp`](../lib/vega-bsp/cores/arduino/Wire8.cpp)) maps `I2C2` / `U9` at **`IIC_ADC_ADDR = 0x10001000`** (`IIC8_REG`, byte-wide `_REG8` I2C master `0x00..0x0A`, 16-byte FIFO), matching `IIC0` (`0x10000800`) and `IIC1` (`0x10000900`), whereas [`lib/vega-sdk/vega-sdk/bsp/include/i2c.h`](../lib/vega-sdk/vega-sdk/bsp/include/i2c.h) only indexes `0..1` (`I2CReg(2) = 0x10000A00` collides with Timer 0).
  - Conversely, [`lib/vega-sdk/vega-sdk/bsp/include/adc.h`](../lib/vega-sdk/vega-sdk/bsp/include/adc.h) defines a conflicting 32-bit `ADCReg_type` (`address_reg`, `status_reg`, `data_reg`) at the same `0x10001000` base:
    ```c
    #define ADC_BASE_ADDRESS 0x10001000
    typedef struct {
        UI address_reg; // 0x14 (A0), 0x15 (A1), 0x16 (A2), 0x17 (A3)
        UI status_reg;  // Poll bit 0 for done
        UI data_reg;    // 32-bit conversion
    } ADCReg_type;
    ```
* **Phase 6 Silicon Update, 2026-12-17 INA219 Resolution & Remaining Gap [PROVISIONAL — PENDING HARDWARE LOCK]:**
  - [`lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231`](../lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231), [`wiring_analog.h#L24-L47`](../lib/vega-bsp/cores/arduino/wiring_analog.h#L24-L47), and [`datasheets/ads1015.pdf`](datasheets/ads1015.pdf) identify ARIES v3's `U9` I2C ADC as **`ADS1015`** (**7-bit address `0x48`**, 12-bit, `3300 SPS`, `PGA ±4.096 V` = `2 mV/LSB`, `0xC3C3` config on `I2C2 = 0x10001000` `_REG8`). Because `VDD = 3.3 V`, `AINx` is capped at `<= 3.3 V`, requiring an external divider plus [`adc_aries.c`](../src/platform/ARIES/adc_aries.c#L75-L87) (`0..1650 -> 0..4095`) and [`voltage.c`](../src/main/sensors/voltage.c#L161-L166) scaling (`vbatscale`).
  - **Verified on Silicon (`2026-12-05`, [`phase6.log`](../tempfiles/phase6.log)):** Non-blocking [`bus_i2c_aries.c`](../src/platform/ARIES/bus_i2c_aries.c) + [`adc_aries.c`](../src/platform/ARIES/adc_aries.c) ran for `240 s` with **`i2c2Err=0`** and live `MSP_ANALOG` readings (`0x023A..0x023D`), while bare-board `I2C0` stayed NACK-safe (`i2c0Err=2` at boot only).
  - **Standalone INA219 (`I2C0` @ `0x40`) Bench Resolution (`2026-12-17`, [`16_RETROSPECTIVE_INA219_BATTERY_BENCH.md`](retrospective_logs/16_RETROSPECTIVE_INA219_BATTERY_BENCH.md)):** Verified [`datasheets/ina219.pdf`](datasheets/ina219.pdf) (`0..26 V` pin rating, `BRNG=1` `32 V` FSR, `0x399F` POR, Bus `0x02` = `(raw >> 3) * 4 mV` measured from **`IN−` to `GND`** at `320 kΩ` input impedance). Resolved prior `0.00 V` + hum (`58` NACKs / `3` `0xFFFF` in `18:47`, `0`-NACK floating `IN−` hum in `19:02`) caused by placing `BAT+`/`BAT−` across the `Vin+`/`Vin−` shunt screw terminals: with `BAT−` moved to common `GND` (`ARIES GND` + `INA219 GND`) and `BAT+` on **`Vin−`** (`Vin+` empty), safe `3.3 V` checks gave `3.29 V` on `Vin−` (`3.18–3.19 V` on `Vin+`), pre-pack read `0.00 V`, and user confirmed working battery readout (`it worked`; post-fix `.log` + pack value still to be archived).
  - **Combined INA219 bench, 2026-12-18:** The user reported successful battery, compass, and receiver operation with the opt-in INA219 profile in `combined_fixed.bin`. The fix polls I2C0 from the INA219 client before starting a due read while sharing the bus with IST8310. [Phase 10 bench result](../logs/dev/phase_10_ina219_shared_i2c0.md#6-silicon-build-audit-and-bench-acceptance)
  - **Still `[PROVISIONAL — PENDING TEAM CONFIRMATION]`:** Whether production Betaflight uses onboard `U9` `ADS1015` or external `INA219`, and exact PDB analog voltage/current divider scaling (`ADC_VOLTAGE_SCALE_DEFAULT = 110`, `ADC_CURRENT_SCALE_DEFAULT = 400` in [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h)) plus external `BMP388` / `LIS3MDL` sensor selection on `I2C0` until final hardware lock.
* **Guardrail Rule for Agents:**
  > **DO NOT** enable `#define USE_ADC` until either:
  > 1. Register reads on `0x10001000` are validated on physical hardware, or
  > 2. An asynchronous driver for `U9` over `I2C2` is written and tested.

---

### Gap 5: Non-Volatile Flash Persistence across Power Cycles
* **Current Knowledge Base Reality:**
  - The external SPI flash is **NOT memory-mapped** for CPU read/write caching.
  - Attempting to dereference `0x20000000` triggers a fatal Store Access Fault (`mcause = 7`).
  - Active configuration uses `#define CONFIG_IN_RAM` (`EEPROM_SIZE 8192`). [`platform.h`](../src/platform/ARIES/include/platform/platform.h) now defines `PERSISTENT` (`.noinit`), placing `persistentObjects` (`0x00235dd0`, `64 B`) and `eepromData` (`0x00235e10`, `8,192 B`) in `.noinit` (`0x00235dd0..0x00237e10` directly beneath `.stack`, verified in [`betaflight_ARIESV3.elf`](../obj/main/betaflight_ARIESV3.elf)).
  - **Current Reality (`19B`/`19E`/`19F`):** Warm soft-reboot persistence works in `.noinit`, while cold power-off persistence still requires `MDP_SPI_3`. `Erratum 19` (`write_word()` upper-bounds guard, `isEEPROMStructureValid()` `+2` `sizeof(*storedCrc)` stride, and `32 B` guard band below `.stack`) is remediated and host/ELF verified in [`phase_19f_audit1_memory_atomics_remediation.md`](../logs/dev/phase_19f_audit1_memory_atomics_remediation.md).
* **The Proven Solution from C-DAC SDK:**
  - C-DAC's reference example [`lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c`](../lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c) proves how to access persistent storage safely:
    - Target controller: `MDP_SPI_3` at **`0x10200200`** (`SPI_BASE_ADDR(3) + 0x100` per [`spi.h#L156`](../lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156) & [`lib/vega-bsp/thejas32/include/platform.h#L26`](../lib/vega-bsp/thejas32/include/platform.h#L26); `0x10200100` is `SPI2`!), connected to onboard `U5` (`AT25SF161`, JEDEC `1f:86:01`, `2 MB` flash).
    - Use `SPI_set_CSAAT_pin(MDP_SPI_3, 1)` to assert Chip Select.
    - Read via command `0x03` (`RD_DATA_BYTES_SPI_CMD`) and write via `0x02` (`BYTE_PAGE_PGM_SPI_CMD`) with `0x20` (Sector Erase, non-blocking state machine required during flight).
* **Guardrail Rule for Agents:**
  > **NEVER** write pointer dereferences (`*(uint32_t *)0x20000000 = val`) for flash persistence. If cold-reboot persistence is requested, implement the `MDP_SPI_3` command-based driver following the C-DAC example.

---

### Gap 6: Board Flashing Runbook & Boot Jumpers
* **Current Knowledge Base Reality:**
  - Firmware executes from SRAM starting at `0x00202000` with a strict $248\text{ KB}$ ceiling.
  - Intel HEX files (`.hex`) must be converted to raw binary (`.bin`) before uploading to internal SRAM.
* **The Gap [PENDING LAB RUNBOOK]:**
  - Exact boot jumper state: Header `J12` (`BOOT_SEL`) must be documented for SPI boot vs UART XMODEM mode.
  - Flashing commands:
    ```bash
    # OpenOCD SRAM Upload
    openocd -f aries_openocd.cfg -c "init; halt; load_image betaflight_ARIESV3.bin 0x00202000; resume 0x00202000; exit"

    # Serial Bootloader Upload
    python3 vega_flasher.py -p /dev/ttyUSB0 -b 115200 -a 0x00202000 -w betaflight_ARIESV3.bin
    ```
* **Guardrail Rule for Agents:**
  > **DO NOT** instruct users to flash `.hex` files directly to `0x20000000` without specifying the target memory medium (SRAM vs SPI flash) and conversion steps.

---

### Gap 7: NIDAR 2026-27 Rulebook (Ver 2.2) PS 3 (`VEGAPilot`) Hardware, BOM & Navigation Gaps
* **Current Knowledge Base Reality ([`optimization/README.md`](optimization/README.md), [`optimization/01..04`](optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md), [`NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md`](NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md), [`NIDAR-26-27-Rulebook-Ver_2_2.pdf`](NIDAR-26-27-Rulebook-Ver_2_2.pdf)):**
  - [`target.h#L37-L157`](../src/platform/ARIES/target/ARIESV3/target.h#L37-L157) & [`target.mk#L17-L137`](../src/platform/ARIES/target/ARIESV3/target.mk#L17-L137) currently disable `USE_GPS`, `USE_GPS_RESCUE`, `USE_ALTITUDE_HOLD`, `USE_POSITION_HOLD`, `USE_BARO`, `USE_MAG`, `USE_TELEMETRY`, `USE_SERIALRX_MAVLINK`, `USE_ADC`, and `USE_BLACKBOX`, leaving `18,308 B` SRAM headroom (`229,500 / 247,808 B`, [`phase_19h...md#L75`](../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75)).
  - **3-UART Pinch (`RF-01`) & RC Inversion (`RF-02`):** [`ARIESv3 0_Datasheet_14-10-24.pdf`](../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) pp. 11, 13–14/17 wires `UART0` only to `CP2102N` USB-UART, leaving only `UART1` (`J2_13/15`) + `UART2` (`J5_2/1`) for `3` airborne links (RC, GNSS, Telemetry), while [`REC BT-101`](https://recnaile.com/product/bt-101-remote-controller) outputs `SBUS`/`PPM`/`PWM` (no CRSF) and [`TARANG`](https://enercomp.in) uses `SBUS`/`MAVLink`.
  - **ESC & RF Band Gaps (`RF-07`, `YF-01`):** [`RD S-Series ESC 25A`](https://reflexdrive.in/product/rd-s-series-esc-25a/) lists `PWM` (`1100–1900 us`, `50 Hz` recommended) and `DShot300` with **NO BEC**; [`FxMesh V1.2`](https://www.fxuav.com) runs `902–928 MHz` (`9–55V`) vs. [`TARANG Tele 86520`](https://enercomp.in/tarang-tele-86520) `865–867 MHz` (`3.3–5V`).
* **The Gaps [PENDING TEAM CONFIRMATION]:**
  - **Autonomous Navigation (`420/600` Marks) & `242 KB` (`247,808 B`) SRAM Budget:** Rulebook `§8.35`, `§8.41` (`PDF pp. 18–19`), and `§9` Phase 4D (`PDF p. 27`) require `AltHold` (`±1 m`), `PosHold` (`±3 m`), `5`-WP mission, `RTL`, and failsafes; upstream modules (`01` §3) overflow (`259–287 KB` w/ Blackbox). Recovering `~101–128 KB` (`01` + `04`: `CLI`, `MSP`, `-msave-restore -fno-jump-tables` in [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk#L93-L95), [`common_pre.h#L355-L441`](../src/main/target/common_pre.h#L355-L441), `EEPROM_SIZE 4096` + `rc_adjustments`, `mixTable`, `millis` `__udivdi3`, `.stack`) enables lean custom Nav/MAVLink/Logger (`~137–178 KB` total).
  - **GCS / Telemetry / Blackbox (`100/600` Marks + `§8.39`):** [`msp_protocol.h#L186,L246`](../src/main/msp/msp_protocol.h#L186) (`MSP_WP`) has zero cases in `msp.c`; mission upload requires MAVLink ([`mavlink_mission.c#L792-L795`](../src/main/telemetry/mavlink_mission.c#L792-L795), fixing [`mavlink.c#L412`](../src/main/telemetry/mavlink.c#L412) `(double)` cast that pulls `__extendsfdf2`/`__gtdf2`) plus §8.39 logging via `SPI3` (`0x10200200` `AT25SF161`) or telemetry.
  - **Whitelisted Hardware Selection (`Annexure 7`, `PDF p. 50`):** Confirmed selection & bench check of `GNSS` ([`BotNavigator GNSS V1`](https://www.botlabdynamics.store/products/botnavigator-gnss-v1-module) `UBX`+`LIS3MDLTR` vs [`Orbit Sam`](https://aeroatoms.com/products/orbit-sam) `UBX`+`IST8310`), `RC` (`REC BT-101` `PPM` vs `TARANG-RC`), `Telemetry` (`TARANG Tele 86520` vs `FxMesh V1.2`), `RD S-Series ESC 25A` `400 Hz` vs `50 Hz` PWM, `PDB` (`RD PDB 150A` / `SVMFG` / [`REC CS-200A`](https://recnaile.com/product/rec-cs-200a-current-sensor)) analog `<= 3.3V` scaling, non-Chinese `3.3V` Barometer (`Annexure 7 Note 2`), and non-Chinese BOM documentation (`§8.42–8.43`, `PDF p. 40`) remain `[PENDING TEAM CONFIRMATION]`.
  - **Temporary M10 bench test does not close this gap:** [The 2026-12-12 Holybro SKU12040 test](../logs/dev/gnss_testing_m10_2026_12_12.md) confirmed checksum-valid UBX and mostly valid 3D fixes outdoors on UART2. The later [user-flashed Configurator test](../logs/dev/phase_10_m10_gps_betaflight_bench.md) confirmed physical Betaflight GPS reception, readable fix/coordinates and GPS MSP replies in an opt-in receive-only profile. This module was explicitly for testing, not competition selection; GNSS RX command delivery, I2C compass, absolute accuracy, production/competition GNSS selection, and whitelisted hardware confirmation remain pending.
  - **Temporary Configurator integration gate resolved for the bench profile:** [The M10 unit-test plan](../logs/dev/m10_betaflight_gps_unit_test_plan.md) found that upstream UBX startup sent `MON-VER` polls and swept baud even with `autoConfig=OFF` when no replies arrived. The opt-in build now holds the measured UART2 setting and consumes NAV-PVT without relying on the unverified GNSS RX wire. [The physical COM9 capture](../tempfiles/gnss%20test.log) shows live M10 navigation and `MSP_RAW_GPS` while Configurator is connected; it does not confirm the receiver's command input.
  - **M10 IST8310 source selection implemented; physical compass still pending:** Holybro identifies the tested SKU12040 as its IST8310 10-pin variant. For `ARIES_M10_GPS_BENCH=1`, [target.h](../src/platform/ARIES/target/ARIESV3/target.h) now selects `USE_MAG_IST8310` instead of `USE_MAG_LIS3MDL`, and [ARIES.mk](../src/platform/ARIES/mk/ARIES.mk) with [target.mk](../src/platform/ARIES/target/ARIESV3/target.mk) compiles `compass_ist8310.c` while excluding `compass_lis3mdl.c`. The LIS3MDL driver source is preserved and ordinary builds still select it. [The Phase 10 compass log](../logs/dev/phase_10_m10_ist8310_compass_bench.md) records passing ELF/host audits. No attached IST8310 ACK/ID, heading orientation, calibration, or competition suitability has been measured on the user's hardware.
* **Guardrail Rule for Agents:**
  > **DO NOT** propose companion computers, auxiliary MCUs (`PDF pp. 40–41`), or Chinese-origin autopilot components (including passives/connectors). Before enabling GNSS/Hold/MAVLink/Blackbox modules, budget SRAM impact against [`aries_v3.ld#L28,L164`](../src/platform/ARIES/link/aries_v3.ld#L28) (`242 KB` = `247,808 B` / `0x0023E7FF`) and confirm whitelisted module interfaces with the user.

---

## 3. Verified Silicon Errata & Architecture Guardrails (Code Audit Node 02)

The following architectural guardrails and silicon quirks were confirmed through physical hardware testing, technical debt analysis ([`code_audit/02_WORKING_TREE_REVIEW_AND_TECHNICAL_DEBT.md`](code_audit/02_WORKING_TREE_REVIEW_AND_TECHNICAL_DEBT.md)), and consultation of official C-DAC VEGA SDK/BSP sources:

### Erratum 1: Synopsys DW_apb_uart 16550 Hardware FIFO Errata (`FCR = 0x00` Mandatory)
* **The Hardware Reality**: The DW_apb_uart 16550 IP on THEJAS32 (VEGA ET1031) silicon has hardware FIFO pointer and clock-crossing errata. Writing `UART_IIR_FCR = 0x07` or `0x01` causes incoming keystrokes to arrive scrambled/out-of-order, duplicates characters, and eventually freezes the hardware FIFO pointer.
* **The Official Precedent**: Every official C-DAC driver ([`lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c:104`](../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c), [`lib/vega-bsp/cores/arduino/HardwareSerial.cpp:114`](../lib/vega-bsp/cores/arduino/HardwareSerial.cpp), [`lib/vega-bsp/cores/arduino/UARTClass.cpp:101`](../lib/vega-bsp/cores/arduino/UARTClass.cpp)) strictly disables hardware FIFOs by writing `UART_IIR_FCR = 0x00`.
* **Register Readback Quirk (Verified on Silicon, Phase 19)**: Offset `0x08` (`UART_IIR_FCR`) is write-only `FCR` and read-only `IIR`. On idle UART1 silicon ([`tempfiles/phase19.1.txt`](../tempfiles/phase19.1.txt)), reading `UART_IIR_FCR` returns `0x00000001` (`Bit 0 = 1` = no IRQ pending; `Bits [7:6] = 00` = FIFOs disabled). Diagnostics must verify `(iir & 0xC0U) == 0U`, not `Bit 0 == 0`.
* **Guardrail Rule**: Always operate in 1-byte register mode (`UART_IIR_FCR = 0x00`). Never enable hardware FIFOs in runtime code.

### Erratum 2: 921,600 Baud Timing Error Exceeds Asynchronous Tolerance (-3.12%)
* **The Math**: On a 100 MHz APB clock, 921,600 baud yields integer divisor 7:
  $$\text{Actual Baud} = \frac{100{,}000{,}000}{16 \times 7} \approx 892{,}857.14\text{ bps} \implies \text{Error} = -3.12\%$$
* **The Consequence**: Exceeds the standard $\pm 2.5\%$ UART asynchronous margin, causing framing errors (`FE`) on high-speed blackbox or logging ports.
* **Guardrail Rule**: Clamp or reject 921,600 baud in `thejas32_uart_set_baudrate_ex()`. Safe high-speed baud rates are 230,400 (Divisor 27, $+0.47\%$) and 420,000 (Divisor 15, $-0.79\%$).

### Erratum 3: Concurrency Hazard in Generic Polled Ingestion Hooks
* **The Mechanism**: In `src/main/drivers/serial_uart.c`, `#ifdef THEJAS32` calls `uartIrqHandler((uartPort_t *)uartPort)` inside `uartTotalRxBytesWaiting()` and `uartRead()`.
* **The Concurrency Risk**: In thread mode, these calls execute without atomic masking. If the hardware external interrupt (`thejas32_uart0_isr`) fires concurrently, both thread and ISR mutate `rxBufferHead` and read `UART_DR` simultaneously, corrupting ring buffers.
* **Guardrail Rule**: Any thread-mode invocation of `uartIrqHandler` must be enclosed in an `ATOMIC_BLOCK(NVIC_PRIO_SERIALUART)`.

### Erratum 4: `.noinit` Section (`PERSISTENT` & `USE_PERSISTENT_OBJECTS` — Resolved in Pre-Phase 20)
* **Resolved Behavior**: [`platform.h`](../src/platform/ARIES/include/platform/platform.h) now defines `#define PERSISTENT __attribute__((section(".noinit")))` and `#define USE_PERSISTENT_OBJECTS`, and [`stub_drivers.c`](../src/platform/ARIES/stub_drivers.c) annotates `persistentObjects[16]` with `PERSISTENT`. [`betaflight_ARIESV3.map`](../obj/main/betaflight_ARIESV3.map#L1149-L1155) confirms `.noinit = 0x2000` (`8,192 B` `eepromData`), isolated from `startup.S` `.bss` zeroing; warm-reset Configurator retention remains to be exercised on physical silicon.

### Erratum 5: Missing Memory Barrier Fences Across Timer 1 MMIO Writes (RVWMO)
* **Guardrail Rule**: Always insert `__asm__ volatile ("fence" : : : "memory");` after writing `LoadCount` before writing `Control = 0x03` on Synopsys DW APB timers so APB write buffering cannot reorder timer enable ahead of reload.

### Erratum 6: Bank-Wide EXTI Interrupt Fan-Out
* **Guardrail Rule**: IRQ 10 (`THEJAS32_IRQ_GPIO0`) and IRQ 11 (`THEJAS32_IRQ_GPIO1`) have no per-pin HW pending status register; strictly enforce at most 1 active interrupt pin on Bank 0 (`PA0` ICM-42688P Gyro DRDY).

### Erratum 7–9 Summary (Remediation Applied on `rebuild`; Final Serial Re-Flash Pending)
* **UART0 TX, Polled `IIR` Fix & Configurator Hook (`Erratum 7`)**: Fixed via `UART_TX_BUFFER_SIZE = 512`, keeping `ETBEI` (`0x02`) strictly `0` (`UART_IE = 0x01`) + atomic `uartEnableTxInterrupt()`, `1 kHz` `taskMain()` `uartPollTx()`, **omitting polled `UART_IIR_FCR` reads inside `uartIrqHandler()`** (Phase 13.4 DW_apb_uart `LSR & 0x01` desync guard, confirmed in `tempfiles/audit19b.1.txt`), and parameterized `ARIES_DEV_LOGGING ?= 1` gating `USE_IMMEDIATE_CLI`.
* **Motor Safety & PWM Gating (`Erratum 8`)**: Fixed via `ariesPwmEmergencyStop()` in trap/reset/failure/shutdown paths plus active-pulse and `motorPwmRate` gating in `ariesPwmMotorUpdateComplete()`.
* **242 KB Linker Ceiling, `.noinit` Cold Init, SPI0 Mode 3 & Alignment (`Erratum 9`)**: Clamped `aries_v3.ld` & `build_verify.sh` to `242K` (`0x0023E7FF`) with `_stack_size >= 0x2000` assertion, enabled `PERSISTENT` (`.noinit`) + `persistentObjectInit()` in `systemInit()` (warm `save` retention confirmed in `tempfiles/audit19b.2.txt`), initialized SPI0 to Mode 3 (`0x30`), added `-mstrict-align` + `DMA_DATA`, implemented High-Z `unusedPinsInit()` + UART `IOInit()`, and set `BOOTLOADER_REQUEST_ROM` to safe `__WFI()` halt pending verified ROM vector (`0x00010000`).

### Erratum 10: CRSF `23.8 us` UART1 Deadline, Untested `PA0` IRQ 10 & Phase 20 SPI3 Erase Stall (Audit 08 — Physical Verification Pending)
* **The Mechanisms**:
  1. Because `Erratum 1` keeps `UART1` in 1-byte mode (`FCR = 0x00`), `420,000` baud CRSF allows at most **`23.8 us`** per byte before `ORE` drops RC frames—any `thejas32_atomic_enter()` lock or ISR longer than `~20 us` threatens RC link integrity.
  2. `mpuIntExtiInit()` expects floating rising-edge `PA0`, while THEJAS32 lacks SW pull/trigger regs and `thejas32_gpio0_isr()` clears no edge latch—real silicon `IRQ 10` edge vs. level sensitivity and live `1 kHz` soft-float `pidController`/`imuMahonyAHRSupdate` WCET (`GYRO: None` so far) remain unverified until bench testing with live ICM-42688P + CRSF hardware.
  3. VEGA SDK's reference SPI write/erase (`spi_write_read_pgm/main.c:119-121`) spins on `while (bStatus & 0x01)` during multi-ms `4 KB` sector erases (`0x20`)—deferred to Phase 20 (`MDP_SPI_3`).

### Erratum 11: Active-LOW `LD1` RGB LED (`PA22`–`PA24`), `unusedPinsInit()` Purple Trap & Silent Boot Masking (`2026-11-27`)
* **Hardware Reality ([`ARIESv3 0_Datasheet_14-10-24.pdf`](../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) pp. 5, 15 & [`LED_Series.ino`](../lib/vega-bsp/libraries/GPIO/examples/LED_Series/LED_Series.ino#L11-L58)):**
  * Onboard RGB LED `LD1` is **active-LOW** (`0` = ON, `1` = OFF): `GPIO22` (`LD1_4` Green), `GPIO23` (`LD1_3` Blue), `GPIO24` (`LD1_2` Red). Dedicated `LD4` (`LD4_1`) is wired to SoC pin `PROC_HB` (Pin 16), not `GPIO22`.
  * Bootloaders (`flasher_min.bin`, `flasher_arduino.bin`) contain zero writes to `0x10180000` (Bank 1 GPIO).
* **Silicon Regression Mechanism ([`phase_19b_post_audit_remediation.md`](../logs/dev/phase_19b_post_audit_remediation.md), [`code_audit/09_PHASE_19B_SILICON_PURPLE_LED_REGRESSION.md`](code_audit/09_PHASE_19B_SILICON_PURPLE_LED_REGRESSION.md)):**
  1. Implementing [`unusedPinsInit()`](../src/platform/ARIES/stub_drivers.c#L164-L173) as `IOLo(io); IOConfigGPIO(io, IOCFG_OUT_PP);` drives all unowned Bank 1 pins `LOW`, turning `PA23` (Blue) + `PA24` (Red) **ON** while [`LED0_OFF`](../src/main/fc/init.c#L792) / [`light_led.c`](../src/main/drivers/light_led.c#L88) holds `PA22` (Green) `HIGH` (`OFF`) $\rightarrow$ **Purple `LD1`** upon reaching `initPhase3()` line `1080`.
  2. [`serial_uart_aries.c`](../src/platform/ARIES/serial_uart_aries.c) omits `IOInit()` on `PA16`/`PA17`/`PA30`/`PA31`, leaving them `OWNER_FREE` so `unusedPinsInit()` drives header pins `GPIO16..17` (`J10`) and `GPIO30..31` (`J9`) LOW.
  3. Switching [`ARIES_DEV_LOGGING ?= 0`](../src/platform/ARIES/mk/ARIES.mk#L59) + removing `USE_IMMEDIATE_CLI` suppresses all boot UART output; solid purple without `PA22` 500 ms [`warningLedFlash()`](../src/main/fc/core.c#L564-L570) toggles also requires re-checking post-`initPhase3()` scheduler/TX IRQ flow (including `UART_IE |= 0x02U` added at [`serial_uart_aries.c:246`](../src/platform/ARIES/serial_uart_aries.c#L246) vs `H22`).
* **Remediation Verified/Updated (`rebuild`):** `unusedPinsInit()` High-Z cleared `LD1` Purple on silicon (`LD4` `PROC_HB` yellow blink in bench run), `uartPinConfigure()` claims `OWNER_SERIAL_TX`/`RX` via `IOInit()`, `ETBEI` stays `0`, polled `UART_IIR_FCR` read was removed from `uartIrqHandler()` (`191,828 B`), `ARIES_DEV_LOGGING ?= 1` keeps bench banners & Enter CLI active, and Phase 19C (`192,380 B`, `334/334` host PASS) added `UART0` `LSR & 0x01` acceptance, floating `PA17` `IRQ 1` storm suppression, bounded `TEMT`+RX flush, and HW-ISR-only `IIR` ack.
* **OPEN SILICON DEFECT (2026-11-27 Flash Result):** Physical `COM9` runs across `audit19.2..4`, `audit19b.1`, `audit19b.3` (`191,828 B`), **and user flash of Phase 19C (`192,380 B`) STILL reproduce intermittent CLI character drops and `# ` RX freeze**, whereas `Run 3` / `com9_output.txt` / `bootstrap_diag` passed cleanly. Cause beyond `PE|FE`, `PA17` noise, `TEMT`, and `IIR` split remains **UNRESOLVED** (user paused further CLI debugging to advance to Phase 20; re-investigate pure polled `UART_IE = 0x00` vs `IRQ 0` + `LD4`/trap diagnostics before flight).
* **Guardrail Rule:**
  > **NEVER** force `OWNER_FREE` GPIO lines push-pull `LOW` in `unusedPinsInit()` on ARIES v3.0 (use `IOCFG_IN_FLOATING` like high-Z reset state, or claim/park `PA23`/`PA24` `HIGH` / `OFF`). Never test `UART_IE |= 0x02` (`ETBEI`) or silent `ARIES_DEV_LOGGING=0` simultaneously with unverified GPIO shutdowns without checking serial `#`/MSP response.

### Erratum 12: VEGA ET1031 `M`-Extension Trap Corruption (`-march=rv32i_zicsr` Mandatory)
* **The Hardware Reality ([`11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md`](code_audit/11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md)):** Although ET1031 boots advertising `RV32IM`, asynchronous external interrupts preempting hardware `mul`/`div`/`rem` instructions corrupt pipeline/register/`mstatus.MIE` state across trap return.
* **Verified Remediation:** [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk#L63) compiles with `-march=rv32i_zicsr` (pure software `__mulsi3`/`__divsi3`/`__udivsi3`) and [`startup.S`](../src/platform/ARIES/startup.S#L127-L137) saves `x5` (`t0`) before computing pre-trap `sp`, eliminating all `30` unguarded `Boot Silicon Lab` stress failures (`drops=0`, `err=0` across `com9_proxy_20261128_155027.txt` and [`com9_proxy_20261203_102129.txt#L257-L343`](../tempfiles/com9_proxy_20261203_102129.txt#L257-L343)).
* **Guardrail Rule:** Never enable `-march=rv32im_zicsr` on ARIES v3.0 builds; keep ELF invariant checks verifying `0` M-extension opcodes.

### Erratum 13: `csrrci`/`csrc mstatus, 8` Wipes `MPIE` (`bit 7`) When `MIE == 0`
* **The Hardware Reality ([`11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md`](code_audit/11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md)):** Executing `csrrci`/`csrc mstatus, 8` inside a trap context where `mstatus == 0x00001880` (`MIE=0, MPIE=1`) clears `MPIE` to `0` (`0x00001800`), causing `mret` to exit with `MIE=0` permanently (`5 s` Configurator disconnects whenever `txIsr=1`).
* **Verified Remediation:** [`platform.h`](../src/platform/ARIES/include/platform/platform.h#L113-L128) unifies `thejas32_atomic_enter()`, `thejas32_atomic_exit()`, `__set_BASEPRI*()`, and `__disable_irq()` behind `csrr` + conditional `if (prev_mstatus & 8U) csrc mstatus, 8` and `csrs mstatus, 8` followed by `4x nop`.
* **Residual Caveat Tested on Silicon (`2026-12-03`):** In [`com9_proxy_20261203_102129.txt#L325-L331`](../tempfiles/com9_proxy_20261203_102129.txt#L325-L331), `H5_DIV_ATOM` (`tm=5`) passed cleanly (`drops=0, err=0`), but `H1_DIV_ATOM` (`tm=1`, executing `csrw mepc, a0` on IRQ exit) still failed once at `epc=0x00223C68` (`2nd nop` after `csrs mstatus, 8`) with `m=0x00001800` and `err=1(k=0x20)`.

### Erratum 14: `mret` / `csrs` Boundary `MPIE=0` Trap-Entry Latch & Open Non-Probe Mid-TX Freeze (`2026-12-03`)
* **The Hardware Reality ([`13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md`](code_audit/13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md), [`hurdle_timer1_pwm_et1031_mret_mpie_loss.md`](../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md)):**
  1. When staggered `Timer 1` (`IRQ 8`) falling-edge interrupts (`writeDisarmedMotors()` + individual motor sliders) overlap `UART0` (`IRQ 0`) MSP bursts, ET1031 can take a back-to-back external IRQ right across an `mret` boundary (`[41776:I0B@00203F00:00001880->00001880]` followed immediately by `BAD_T: idx=175960 ms=41777 epc=0x00203F00 in=0x00001800 out=0x00001800`, [`com9_proxy_20261203_102129.txt#L44675-L44689`](../tempfiles/com9_proxy_20261203_102129.txt#L44675-L44689)).
  2. Hardware latches `MPIE=0` (`0x00001800`) on trap entry despite `MIE=1` beforehand; because `startup.S` skips `mstatus` updates on async IRQs (`mcause < 0`), `mret` permanently disables `MIE` (`STAT=0x00000100` stuck pending, `pollDR=102` dropping 90% of RX bytes until disconnect).
  3. Under `ARIES_PROBE_DEBUG=1`, `thejas32_uart_poll_rx()` holding `thejas32_atomic_enter()` across `uartIngestRxByte()` -> `millis()` (`0x00206F60`) also triggered a false `MIE_LOST` dump at `ms=81,205` (`badMpie=0`) that masked later genuine drops.
* **OPEN DISCREPANCY (`ARIES_PROBE_DEBUG=0` `3.9–4.9 s` Mid-TX Freeze):** With `writeDisarmedMotors()` active (`Dec  2 2026 17:22:56`, `ARIES_PROBE_DEBUG=0`) and zero motor slider inputs, [`com9_proxy_20261203_100907.txt`](../tempfiles/com9_proxy_20261203_100907.txt), [`com9_proxy_20261203_101058.txt`](../tempfiles/com9_proxy_20261203_101058.txt), and [`com9_proxy_20261203_101350.txt`](../tempfiles/com9_proxy_20261203_101350.txt) halted TX mid-packet (`14/33 B` of `cmd=150`; `4/15 B` of `cmd=110`) within `3.9–4.9 s`, whereas `taskMain()` stayed alive in `ARIES_PROBE_DEBUG=1` (`102129.txt`).
* **Stage 2 Resolution (`2026-12-03` Afternoon, [`14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md`](code_audit/14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md)):** Promoting `tm=15` (`fence + 4x nop` before `mret` + `MPIE=0` repair), atomic `INTR_EN` RMW in `system.c`, and `gProbeFastArmed` suppression across `thejas32_uart_poll_rx()` eliminated false `MIE_LOST` alerts, eliminated the `3.9–4.9 s` non-probe stalls ([`111624`](../tempfiles/com9_proxy_20261203_111624.txt) `4m 40s`, [`114215`](../tempfiles/com9_proxy_20261203_114215.txt) `6m 50s`), and held `bad=0` across `173,945` traps ([`115554`](../tempfiles/com9_proxy_20261203_115554.txt)) and `137,049` traps ([`121200`](../tempfiles/com9_proxy_20261203_121200.txt)). Syncing `tm=15` cleanly into `startup.S` `#else` release epilogue remains required.

### Erratum 15: Any Runtime `csrc`/`csrs mstatus` or `mie` Toggling Corrupts Pipeline Registers (`H20`/`H21`); `H19` MMIO Masking Mandatory (`2026-12-03`)
* **Stage 2 Discovery ([`14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md`](code_audit/14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md)) & Stage 3 Definitive Proof ([`15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md), [`com9_proxy_20261203_135814.txt`](../tempfiles/com9_proxy_20261203_135814.txt)):**
  1. Initial Stage 2 `H16_FEN_ATOM` (`fence; 4x nop` around `csrc/csrs mstatus, 8`) was **falsified** once protected with an anti-VRP asm barrier and stressed over `50–100 ms` across `5` consecutive boots (`135814.txt` `L252–L330`): `H15_DIV_ATOM` (`badM=3, err=3`), `H16_FEN_ATOM` (`badM=3, err=3`), and `H16_TM1_100M` (`tm=1`, `drops=3, badM=3, err=3`) all failed identically at `0x00207B64` (`nop` after `csrs mstatus, 8`).
  2. Masking `mie.MEIE` (`H17_MIE_ATOM`) failed even with `badM=0` (`pre0=1164, err=1, q=0x00000000, sq=0x80000000` at `epc=0x00207D10`), and pure `mul`-only (`H20_NODIV`: `badM=5, err=5, q=0x00001808` at `epc=0x0022D7B8`) plus pure `nop`-only (`H21_NOP_AT`: `badM=31`) proved **ET1031 (`imp=0x80000004`) leaks `mstatus` (`0x00001808`) and corrupts GPRs on `csrc`/`csrs mstatus` itself**, independent of integer multiply/divide.
  3. **`H19_INTR_AT` (`tm=15`, `100 ms`, `4,629 it`, `2,499 irqs`) & `H19_TM1` (`tm=1`, `50 ms`, `2,320 it`, `1,249 irqs`)**, which leave `mstatus.MIE=1` and `mie=0x00000800` (`MEIE` only) untouched and mask via MMIO `THEJAS32_INTR_CTRL.INTR_EN = 0U; fence; (void)INTR_EN;` -> restore `prev`, passed with **`0` errors, `0` drops, `0` `badM`**.
* **Guardrail Rule:** **NEVER** execute `csrc`/`csrs mstatus` or `mie` for runtime critical sections on ET1031 after `__enable_irq()` at boot. Implement `thejas32_atomic_enter()` / `exit()` and interrupt enable/disable masking strictly via **`H19` MMIO `THEJAS32_INTR_CTRL.INTR_EN`** (enforced in host/ELF checks upon Stage 3 rollout).

### Erratum 16: `MAIN_FREEZE` (`PC = currentTimeUs`) & Unmapped `~399 MB/s` Walk to `~9.5 s` Boot ROM `TRAP` Reset — Root Cause Closed (`2026-12-03`)
* **Solved Across 3 Timer 2 Deadman (`IRQ 9`, `1.50 s`) Captures ([`15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md`](code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md), [`com9_proxy_20261203_135814.txt`](../tempfiles/com9_proxy_20261203_135814.txt)):**
  1. **Memory Verified Intact:** Across all 3 `MAIN_FREEZE` dumps (`L14192`, `L51893`, `L149750`), `.text[0]` (`st0=0x00000093`), stack sentinels (`stk=0xCAFEBABE/DEADBEEF`), `mtvec` (`0x00202100`), and stack depth (`minSp >= 0x0023DE6C`) were completely clean.
  2. **Exact Jump State:** Right after `csrs mstatus, 8` calls (`AT_H=0x54209B88` in `uartEnableTxInterrupt` `0x00209B64` for Freezes 1 & 3; `AT_H=0x502199FC` in `taskHandleSerial` + `BAD#1` `ms=19321` for Freeze 2), CPU registers were corrupted (`sp=0x0023E290`/`0x0023E2A0`, `s0/s1` holding caller timestamps or `0x0023A09C`, **`ra == BC_H.T` (`currentTimeUs`: `0x05E9820C`, `0x050ED363`, `0x03AA813A`)**) and `ret` jumped PC directly to `currentTimeUs`.
  3. **No-Fault Unmapped Walk & `~9.5 s` ROM Bootloader Wrap Explained:** ET1031 executes unmapped address space linearly without raising an access/instruction fault (`TR_H` measured **`382.6–399.4 MB/s`**, i.e., `100 MHz × 4 B/cycle`). Advancing from `0x03..0x05xxxxxx` through `0x28..0x2Axxxxxx` wraps `0xFFFFFFFF -> 0x00000000` (Boot ROM) **`9.25–9.59 s`** after each freeze dump (Boot 1->2: `9.59 s`; Boot 3->4: `9.37 s`; Boot 8->9: `9.25 s`) while timers/UART IRQs remain enabled, spamming `~8,480` lines of `TRAP\n\r` over `~5.3–5.6 s`. (Boot 6 -> Boot 7 wrapped/jumped in `94 ms`.)
* **Guardrail / Next Step:** Eliminating runtime `csrc/csrs mstatus` via **`H19` MMIO `INTR_EN` atomics** addresses both `badMpie` (`Boot 5 BAD#1`) and post-CSR GPR/`ra` corruption; implemented and `18m36s`-verified in [`phase_19e_h19_mmio_intr_en_atomics.md`](../logs/dev/phase_19e_h19_mmio_intr_en_atomics.md), with nesting/fence edge hardening tracked in `Erratum 18`.

### Erratum 17: Newlib `libnosys.a(__getreent)` Stub Returns `NULL` -> `0x00000000` Store Fault (`mcause = 7`) — **REMEDIATED IN PHASE 19F (`2026-12-04`)**
* **The Linked Binary Reality ([`16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md`](code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md), [`betaflight_ARIESV3.elf`](../obj/main/betaflight_ARIESV3.elf)):**
  1. Despite `-ffast-math` in [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk), soft-float `rv32i_zicsr` emits library calls to newlib `sqrtf` (`libm_a-wf_sqrt.o`) from `acos_approx`, `quadraticBezier`, `imuUpdateAttitude`, `mixTable`, and `performGyroCalibration`, while [`cli.c#L5968-L5977`](../src/main/cli/cli.c#L5968-L5977) (`cliSetVar`, plus [`cli.c#L3063`](../src/main/cli/cli.c#L3063) `errno = 0`) invokes `strtoull` / `strtoll`.
  2. Previously both `__errno` and `strtoll`/`strtoull` called `libnosys.a(getreent.o)` returning `NULL`, risking `sw a5, 0(0x00000000)` Store Access Faults (`mcause = 7`).
  3. **Phase 19F Fix ([`system.c`](../src/platform/ARIES/system.c)):** Implemented bare-metal `static struct _reent thejas32_reent;` in `.bss` with `__getreent()` (`0x00205570`) and `__errno()` (`0x00205578`). Verified via `test_07_baremetal_reent_errno_no_libnosys_null_sink` in `aries_elf_invariants_unittest.py` (`libnosys.a(getreent.o)` absent).
* **Guardrail Rule:** Never leave `libnosys.a(getreent.o)` as the active `errno` provider on bare-metal THEJAS32; override single-core `int *__errno(void)` / `__getreent()` in `.bss` and assert `getreent.o` absence in `aries_elf_invariants_unittest.py`.

### Erratum 18: `H19` `ATOMIC_BLOCK` Inside `__disable_irq()` Leaks `lock_depth = 1U` & Unlocks Before `fence` — **REMEDIATED IN PHASE 19F (`2026-12-04`)**
* **The Software Composition Defect ([`platform.h`](../src/platform/ARIES/include/platform/platform.h), [`atomic.h`](../src/main/build/atomic.h)):**
  1. `__set_BASEPRI_MAX(1U)` and `__set_BASEPRI()` previously omitted `global_disabled == 0U` checks, causing `ATOMIC_BLOCK` inside `__disable_irq()` to latch `lock_depth = 1U` and block `__enable_irq()` from restoring `THEJAS32_INTR_CTRL.INTR_EN`.
  2. Both `thejas32_atomic_exit()` and `__enable_irq()` placed `THEJAS32_MEMORY_FENCE()` *after* writing `THEJAS32_INTR_CTRL.INTR_EN = saved_en`.
  3. **Phase 19F Fix:** Added `global_disabled == 0U` guards, placed `THEJAS32_MEMORY_FENCE()` strictly *before* restoring `INTR_EN`, and enabled real `platform.h` `BASEPRI` execution on host tests via `ARIES_HOST_REAL_BASEPRI` (verified by `aries_atomics_unittest` `14/14` + ELF `test_06`).
* **Guardrail Rule:** Test real `platform.h` `BASEPRI` helpers on host (`__disable_irq()` + `ATOMIC_BLOCK`), guard `__set_BASEPRI_MAX` when interrupts are already masked, and enforce compiler/hardware memory fences *before* restoring `INTR_EN`.

### Erratum 19: Unchecked `.noinit` EEPROM Writes, `+2 B` `storedCrc` Bug & `518 B` MSP TX Ring Wrap — **REMEDIATED IN PHASE 19F (`2026-12-04`)**
* **The Bounds Defects ([`config_streamer.c`](../src/main/config/config_streamer.c), [`config_eeprom.c`](../src/main/config/config_eeprom.c), [`serial_uart.c`](../src/main/drivers/serial_uart.c), [`aries_v3.ld`](../src/platform/ARIES/link/aries_v3.ld), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h)):**
  1. **EEPROM Bounds, `storedCrc` Stride & Stack Guard Band:** Added `eepromData` `[ramStart, ramEnd]` + `c->size` bounds checking to `write_word()` (`config_streamer.c`), added remaining-byte guards + fixed `p += sizeof(*storedCrc)` (`+2 B`) in `isEEPROMStructureValid()` (`config_eeprom.c`), inserted a `32 B` `.noinit`/stack guard band (`_enoinit = 0x00237b30`, `_sstack = 0x00237b50`), painted `.stack` with `0xA5A5A5A5` in `startup.S`, and enabled `USE_STACK_CHECK`.
  2. **MSP TX Ring Wrap:** Raised `UART_TX_BUFFER_SIZE` to `1024` (`ARIESV3/target.h`) and guarded `uartWrite()`/`uartWriteBuf()` capacity against `txBufferTail` (`serial_uart.c`).
* **Guardrail Rule:** Bounds-check `write_word()` against `eepromData + EEPROM_SIZE`, advance `storedCrc` by `sizeof(*storedCrc)` after verifying `p + 4 <= &__config_end`, keep `>= 32 B` stack guard band above `.noinit`, and guard `uartWriteBuf()` / `uartWrite()` against TX ring wrap.

### Erratum 20: Debug-Session Test Coupling, `scheduler.c` `readSchedulerLocals()` Loss & Step D5 Guardrails — **REMEDIATED IN PHASE 19G (`2026-12-04`)**
* **The Regression & Cleanup Resolution ([`17_PHASE2_DEBUG_CLEANUP_AUDIT.md`](code_audit/17_PHASE2_DEBUG_CLEANUP_AUDIT.md), [`phase_19g_audit2_debug_cleanup_remediation.md`](../logs/dev/phase_19g_audit2_debug_cleanup_remediation.md)):**
  1. **Upstream Test Regression:** Restored `#if defined(UNIT_TEST) readSchedulerLocals(selectedTask, selectedTaskDynamicPriority); UNUSED(taskExecutionTimeUs);` in [`scheduler.c`](../src/main/scheduler/scheduler.c) (`scheduler_unittest` `12/12 PASS`).
  2. **Probe Cleanup & Test Decoupling:** Decoupled `aries_startup_unittest.cc`, `aries_silicon_runtime_edge_unittest.cc`, `aries_uart_rx_unittest.cc`, `aries_target_config_unittest.cc`, and `aries_elf_invariants_unittest.py` (`test_10`) into anti-probe guards, stripped all `~375` probe hooks across `10` active files (restoring 2-arg `uartIngestRxByte()`), and deleted `aries_probe.{c,h}` and `bootstrap_diag.c` (`-3,583` lines total).
  3. **Feature Retention & Build Hygiene:** Retained [`timer_def.h`](../src/platform/ARIES/timer_def.h) and `writeDisarmedMotors()` ([`mixer.c`](../src/main/flight/mixer.c), [`tasks.c`](../src/main/fc/tasks.c)), set `ARIES_DEV_LOGGING ?= 0` in [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk), removed `scripts/__pycache__/com9_betaflight_proxy.cpython-310.pyc` (`26,893 B`), added `__pycache__/` + `*.pyc` to [`.gitignore`](../.gitignore), and fixed [`Flash_GUIDE.md`](../Flash_GUIDE.md).
* **Guardrail Rule:** Keep release builds at `ARIES_DEV_LOGGING ?= 0` (use explicit `ARIES_DEV_LOGGING=1` only for temporary bench CLI logging) and let `aries_target_config_unittest` + `aries_elf_invariants_unittest.py` block any probe symbol or bytecode leakage.

### Erratum 21: TX/RX (UART) & SCL/SDA (I2C) Audit Findings — Enum Collision, Pin Aliasing, `LSR` Double-Read & Open-Drain Ordering — **REMEDIATED IN PHASE 19H (`2026-12-04`, Pending Host Flash)**
* **Audited Reality ([`18_TX_RX_I2C_ACCURACY_AUDIT.md`](code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md), [`phase_19h_uart_i2c_accuracy_remediation.md`](../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md)):**
  1. **Option Bit Collision (`CRITICAL-1`):** Removed colliding `#define SERIAL_PARITY_ODD (2 << 2)` (`0x08`) in [`serial_uart_aries.c`](../src/platform/ARIES/serial_uart_aries.c) so [`serial.h#L44`](../src/main/drivers/serial.h#L44) `SERIAL_BIDIR = (1 << 3)` (`0x08`) keeps 8N1 (`LCR = 0x03`).
  2. **Dedicated Pin vs. GPIO Aliasing (`CRITICAL-2`):** Defined virtual non-GPIO tags `PB0..PB5` (`DEFIO_TAG_MAKE(1, 0..5)`, `DEFIO_REC__PB* NULL`) in [`io_def_generated.h`](../src/platform/ARIES/io_def_generated.h) and mapped `UART0` (`PB0/1`), `UART1` (`PB2/3`), and enabled `USE_UART2` (`PB4/5`) in [`ARIESV3/target.h`](../src/platform/ARIES/target/ARIESV3/target.h), keeping `PA16/17/30/31` strictly `OWNER_FREE`.
  3. **TX Fit, Blocking Chunks, `LSR` Double-Read & `460.8k` Baud (`CRITICAL-3`/`HIGH-2`/`MEDIUM`):** Added `THEJAS32_MEMORY_FENCE()` before `txBufferHead` stores ([`serial_uart.c`](../src/main/drivers/serial_uart.c)), enforced full-frame fit under `USE_UART_POLLED_DRAIN` ([`msp_serial.c`](../src/main/msp/msp_serial.c)), chunked `serialWriteBufBlocking()` ([`serial.c`](../src/main/drivers/serial.c)), tracked `uartLineNoiseSeen[3]` inside single-read `uartIrqHandler()`, clamped `>= 460800U -> 420000U`, and eliminated `%` in TX/RX hot loops (physical `UART0` `# ` CLI RX check still open pending host flash).
  4. **I2C Register Map & Open-Drain Ordering (`HIGH-1`/`HIGH-3`/`LOW`):** Added `_REG8` `thejas32_i2c_t` (`I2C0=0x10000800`, `I2C1=0x10000900`, `I2C2=0x10001000`) in [`bsp_thejas32.h`](../src/platform/ARIES/include/platform/bsp_thejas32.h) + `I2CDEV_COUNT 3` in [`platform.h`](../src/platform/ARIES/include/platform/platform.h) while keeping `USE_I2C` & `USE_ADC` disabled pending `[PENDING TEAM CONFIRMATION]`, ordered `*reg = 0; fence;` before `*dir` in open-drain [`io_aries.c`](../src/platform/ARIES/io_aries.c), and excluded `bus_i2c_*.c` + `serial_softserial.c` in [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk).
* **Guardrail Rule:** Never reuse `portOptions_e` bits locally (`SERIAL_BIDIR == 0x08`); keep `PA` GPIOs disjoint from dedicated `PB0..PB5` UART tags; always clear `*reg = 0` with `fence` before setting `DIR` in open-drain `IOLo()`.

### Erratum 22: Optional Runtime Debug Probe Restoration Hazards on `temp/debug-probe-restore` — **HARDENED IN PHASE 19I (`2026-12-04`)**
* **Restored Checkpoint ([`temp_debug_probe_restore_log.md`](../logs/dev/temp_debug_probe_restore_log.md), commits `edbaa843b` -> `8acd7d4bd` off `fb0c10dd4`):**
  1. **SRAM Overflow & `Erratum 15` CSR Lab:** With `UART2` (`+1,424 B` `.bss`), including retired `labRunTimer1Case()` (`H1..H21` CSR tests) overflowed `242 KB` SRAM by `816 B` and introduced `csrc mstatus` + duplicate `__enable_irq()`. Deleted `labTimer1Isr()`/`labRunTimer1Case()` and the duplicate `__enable_irq()`, yielding `242,058 / 247,808 B` (`5,750 B` headroom) and `0` runtime `csrc mstatus`.
  2. **`USE_STACK_CHECK` Canary Collision:** `aries_probe.c` previously wrote `0xCAFEBABE`/`0xDEADBEEF` into `_sstack[0..1]`, breaking [`stack_check.c`](../src/main/drivers/stack_check.c) `0xA5` scan; changed `PROBE_STACK_CANARY0/1` to `0xA5A5A5A5U`.
  3. **Production Default Isolation:** `ARIES_PROBE_DEBUG ?= 0` + `ifeq ($(ARIES_PROBE_DEBUG),1)` in [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk) keeps default builds identical to `rebuild-after` (`195,108 B`, `test_10` clean), while `ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=1` activates UART/MSP/CLI/Trap/Timer2 telemetry (`205,908 B`).
  4. **Historical Rollback Pointer:** Unpruned full `3,539`-line restore (including `bootstrap_diag.c` and retired CSR lab) remains preserved at commit `edbaa843b`; pruned clean runtime probe sits at `8acd7d4bd`..HEAD.
* **Guardrail Rule:** Keep `ARIES_PROBE_DEBUG ?= 0` and `ARIES_DEV_LOGGING ?= 0` by default in `ARIES.mk`, never overwrite `_sstack` with non-`0xA5` sentinels, and never reintroduce `labRunTimer1Case` `csrc mstatus` tests or `lastUs`/`lastMs` ISR races into `system.c`.

### Erratum 23: Phase 6 Provisional Sensor/PDB Flags, Configurator `2027.6.0` UI Observations & Thin-Probe TX Ring Overlap (`phase6.log`) — **FLAGGED (`2026-12-05`)**
* **Observed in [`opt_phase_06_i2c_sensors_and_ads1015.md`](../logs/dev/opt_phase_06_i2c_sensors_and_ads1015.md) & [`phase6.log`](../tempfiles/phase6.log):**
  1. **Provisional Hardware (`[PENDING TEAM CONFIRMATION]`):** `USE_BARO_BMP388`, `USE_MAG_LIS3MDL`, and PDB voltage/current divider scales (`110` / `400` in [`ARIESV3/target.h`](../src/platform/ARIES/target/ARIESV3/target.h)) are provisional until external baro/compass/PDB hardware is finalized.
  2. **Missing "Pilot Name" Field in Configurator `2027.6.0` Configuration Tab ([`phase6.log#L32638`](../tempfiles/phase6.log#L32638)):** User observed the Pilot Name input field missing in Configurator `2027.6.0`. Wire logs show FC answered `MSP2_GET_TEXT` (`12294`) `textType=1` (`PILOT_NAME`) cleanly ([`phase6.log#L314-L319`](../tempfiles/phase6.log#L314-L319)) while `textType=5` (`BUILDKEY`) returned `!` ([`#L304-L307`](../tempfiles/phase6.log#L304-L307)), and [`ARIESV3/target.h`](../src/platform/ARIES/target/ARIESV3/target.h#L167) defines `#undef USE_CRAFTNAME_MSGS` & `#undef USE_OSD`. Flagged for tracking (not a silicon fault).
  3. **Frequency Tab Static Note ([`phase6.log#L32638`](../tempfiles/phase6.log#L32638)):** Configurator displayed `"Note: Make sure your FC is able to operate at these speeds! Check CPU and cycletime stability Changing this may require PID re-tuning- TIP: Disable Accelerometer and other sensors to gain more performance"` — newly observed by user; `MSP_STATUS` / `MSP_STATUS_EX` showed normal `9–10%` CPU load and `DEFAULT_PID_PROCESS_DENOM 8` keeps ARIES clamped at `1.0 kHz`.
  4. **Thin-Probe `uartIdle` vs Software TX Ring (`ARIES_PROBE_DEBUG=1` Only):** [`aries_probe.c#L144`](../src/platform/ARIES/aries_probe.c#L144) checks `UART_LSR & 0x60U` without checking software TX ring emptiness, causing `29x` `[BAD CRC MSP1]` / `39x` `[STRAY 0x02]` during 5 s `[HBHEX]` bursts (`MSP_BOXNAMES` / `MSP_STATUS_EX`), while `BENCH` CLI `\x02get esc_sensor_uart` latched `maxLoopUs=49115`. Absent in clean release builds (`ARIES_PROBE_DEBUG=0`).

### Erratum 24: Phase 10 Configurator `BENCH` / `MAVLINK_ONLY` Bench Reality, `NOGYRO BOOTGRACE` & `SPI3` Readiness Ambiguity — **ACTIVE GATE (`2026-12-06`)**
* **Observed in [`opt_phase_10_spi3_flight_logger_and_signoff.md`](../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md), [`p10 betaflight.log`](../tempfiles/p10%20betaflight.log) & [`p10 mavlink.log`](../tempfiles/p10%20mavlink.log):**
  1. **Single-Protocol `UART0` Staged Builds Required ([`phase10.log`](../tempfiles/phase10.log)):** `ARIES_FLIGHT_MODE=MAVLINK_ONLY` intentionally compiles out `USE_MSP` and `USE_CLI` to own `UART0` (`115200` baud). Staging ambiguous `betaflight_ARIESV3.bin` / `betaflight_ARIESV3_thin_probe.bin` names caused Configurator to probe a `MAVLINK_ONLY` board with zero MSP replies. Explicit 4-pair staging (`bench`, `bench_thin_probe`, `mavlink_only`, `mavlink_only_thin_probe` + `SHA256SUMS`, enforced by [`aries_phase10_artifact_unittest.py`](../src/test/unit/aries_phase10_artifact_unittest.py)) immediately resolved Configurator (`Dec 6 2026 16:41:36` `BENCH`: `0` `[BAD CRC]`, `68` `MSP_SET_MOTOR`, `.noinit` save+reboot verified).
  2. **Legacy `MSP_DATAFLASH_SUMMARY` vs MAVLink `LOG_*`:** With `#undef USE_FLASHFS`, Betaflight Configurator receives `13` zero bytes for `MSP_DATAFLASH_SUMMARY`; Phase 10 `SPI3` (`0x10200200` `AT25SF161`) logs are listed/downloaded strictly via MAVLink `LOG_REQUEST_LIST`/`LOG_DATA` in `MAVLINK_ONLY` (`scripts/phase8_mavlink_test.py --log-only`).
  3. **`NOGYRO BOOTGRACE` & Unseparated `SPI3` Readiness:** Bare-board `COM9` tests booted with `Arming disabled: NOGYRO BOOTGRACE` (`MSP_STATUS` sensor mask `0`, `base_mode=64`), preventing `tryArm()` from opening an `ARLG` session. Because [`mavlink_log.c#L192`](../src/main/telemetry/mavlink_log.c#L192) returns `LOG_ENTRY {num_logs=0}` identically for both "storage unavailable" and "empty formatted partition", physical `SPI3` flash write/persistence remains unverified until an attached gyro passes boot detection and permits arming.
* **Guardrail Rule:** Never overwrite or hand off ambiguous `betaflight_ARIESV3*.bin` aliases when `BENCH` and `MAVLINK_ONLY` share `UART0`; keep explicit profile names + `SHA256SUMS`, run Configurator checks on `betaflight_ARIESV3_bench.bin`, and confirm gyro detection (`sensor mask != 0`) before expecting non-empty `LOG_ENTRY` catalogs.

### Erratum 25: Hardware Decoupling Batches 1–4 Changes, Provisional Assumptions & Bare-Board Boundary (`2026-12-21`)
* **Implemented on `optimization/hardware-decoupling` (`03ef5e387`..`9cb7dc1b3`, `38` commits, `31` files, Batch 5 frozen):**
  - Full canonical log of changes and all `18` explicit assumptions (`ASM-01`..`ASM-18`): [`code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md`](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md).
  - **Key assumptions still pending live external hardware confirmation (`[PROVISIONAL — PENDING HW]`):**
    1. **`ASM-01` (`HD4-06`, `fde436a98`):** Writes `{0x39, 0x9F}` to INA219 `CONFIG_REG` (`0x00`) on init (bare-board retry confirmed at `19.41/s` `i2c0Err`; wake from power-down `0x3998` untested on live INA219).
    2. **`ASM-02` (`HD4-05`, `08c13ee0c`):** Keeps `batteryCellCount` & thresholds while `ARMED` across transient INA219 faults (still reports `0 V`). Confirm desired mid-flight disconnect policy with team.
    3. **`ASM-12` (`HD2-04` SPI, `03f6dab25`):** Assumes VEGA SDK `SPI_BAUD_CFD_128..2048` (`5..9`) yields `781.25 kHz` on physical `PA5` (`SCK0`); **unverified on oscilloscope**. Bank 0/1 EXTI stays 1 active pin per bank (`Erratum 6`, enforced by `7ad2213d5`).
    4. **`ASM-09` (`HD3-08`, `74900bc97`):** Enforces a `1 Hz` `HEARTBEAT` discovery floor on `ARIES` even when retained `mavlink_extra2_rate == 0`.
    5. **`ASM-14` (`GNSS-MAG-03`, `7741004bc`):** `needsBenchReclaim` heuristic preserves valid user GPS/RX settings across warm boot (`ARIES_BENCH_AUTO_RECOVER=1` restores forced overwrite).
    6. **`ASM-08` (Build scope):** `ARIES_VBAT=ina219` still requires `BENCH`/`BENCH_DUAL_USB`, and `ARIES_CURR=none` is currently macro-only (`adc_aries.c` stays linked).
    7. **`ASM-18` (Verification boundary):** All four bare-board captures (`com9_20261221_162639`, `165131`, `170858`, `172548`) verify boot, scheduler, dual-USB, `H19` atomics, and bounded `i2c0Err` — **not** attached sensors, electrical levels, baud drift, axis orientation, or `PA1..PA4` PWM pulse widths.
* **Guardrail Rule:** Check `07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md` before changing any `BEHAVIOR_FIX(<ID>)` commit, altering `device_registry.mk` defaults, or assuming bare-board PASS proves peripheral wiring.

---

## 4. Mandatory Agent Operational Rules Summary

1. **Before writing code touching these areas:** Check this document first.
2. **If an item is marked [PENDING TEAM CONFIRMATION]:** Ask the user for clarification rather than assuming default STM32/ESP32 behavior.
3. **If a team member provides physical hardware details or audits:** Immediately invoke `knowledge-update` to document findings and track technical debt!
4. **Compilation & Sandbox Split:** Run host C++ tests (`make -C src/test ...`) sandboxed (`BypassSandbox: false`). Run RISC-V cross-compiles (`make TARGET=ARIESV3 ...`), `aries_elf_invariants_unittest.py -v`, `./src/test/unit/aries/build_verify.sh`, and `riscv32-esp-elf-*` inspections with **`BypassSandbox: true`** (toolchain lives outside the sandbox mount), copy `obj/betaflight_2026.12.0-alpha_ARIESV3.bin` to `obj/main/betaflight_ARIESV3.bin`, and stage explicit profile/probe pairs (`bench`, `bench_thin_probe`, `mavlink_only`, `mavlink_only_thin_probe` + `SHA256SUMS`) under `tempfiles/phase_<n>/`.
5. **Proxy Connection Check:** When inspecting `com*_proxy_*.txt` captures, verify `[CLIENT CONNECTED]` and `Board: ARV3` are present — `Board: , version: 0` + `UID: 0x0` with zero proxy TX/RX indicates Configurator connected to its built-in `Virtual` simulator instead of `Manual` (`ws://127.0.0.1:5761` / `tcp://127.0.0.1:5761`).
