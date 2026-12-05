# Optimization Audit 02: Hardware Buses, Pin Allocation & Silicon Constraints

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Authoritative Datasheets & KB:** [`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) (PDF pp. 2, 4, 11, 13–16/17), [`ARIES_V3_DATASHEET_ANALYSIS.md`](../ARIES_V3_DATASHEET_ANALYSIS.md#L50-L120), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L68-L135), [`11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md`](../code_audit/11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md#L44)
- **C-DAC VEGA SDK/BSP Sources:** [`lib/vega-bsp/thejas32/include/platform.h#L20-L26`](../../lib/vega-bsp/thejas32/include/platform.h#L20-L26), [`lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231`](../../lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231), [`lib/vega-bsp/cores/arduino/wiring_analog.h#L24-L47`](../../lib/vega-bsp/cores/arduino/wiring_analog.h#L24-L47), [`lib/vega-bsp/cores/arduino/Wire8.cpp#L145-L281`](../../lib/vega-bsp/cores/arduino/Wire8.cpp#L145-L281), [`lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156`](../../lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156), [`lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c#L117-L122`](../../lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c#L117-L122)
- **Target HAL & Test Sources:** [`bsp_thejas32.h#L34-L210`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L34-L210), [`target.h#L170-L265`](../../src/platform/ARIES/target/ARIESV3/target.h#L170-L265), [`config.h#L23-L26`](../../src/platform/ARIES/target/ARIESV3/config.h#L23-L26), [`io_def_generated.h#L16-L135`](../../src/platform/ARIES/io_def_generated.h#L16-L135), [`serial_uart_aries.c#L49-L297`](../../src/platform/ARIES/serial_uart_aries.c#L49-L297), [`pwm_motor_aries.c#L43-L381`](../../src/platform/ARIES/pwm_motor_aries.c#L43-L381), [`bus_spi_aries.c#L42-L55`](../../src/platform/ARIES/bus_spi_aries.c#L42-L55), [`serial_softserial.c#L68-L172`](../../src/main/drivers/serial_softserial.c#L68-L172), [`gps.c#L2194-L2228`](../../src/main/io/gps.c#L2194-L2228)
- **Domain:** Physical pin/bus conflict mapping, `SPI3`/`U5` flash & `I2C2`/`U9` ADC register reconciliations, the 3-UART airborne bottleneck, and real-time RV32I interrupt/blocking limits.

---

## 2. Peripheral & Register Reconciliations Discovered

### A. `SPI3` Onboard Flash (`U5`: Adesto/Renesas `AT25SF161`, JEDEC `1f:86:01`)
- **Verified Silicon Identity & Pins:**
  - Boot capture [`tempfiles/com6_proxy_20261204_214642.txt#L65`](../../tempfiles/com6_proxy_20261204_214642.txt#L65) prints `[INFO] Flash ID: 1f:86:01`.
  - Per Renesas/Adesto `AT25SF161` JEDEC `9Fh` Read ID specification ([renesas.com](https://www.renesas.com) / `AT25SF161` datasheet), `1Fh` = Adesto/Renesas, `86h 01h` = `16-Mbit` (`2 MB`) SPI NOR Flash.
  - [`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) (p. 11/17 & p. 13/17 rows 13–16) maps `SPI_SS3` (`U5_1`), `SPI_SCLK3` (`U5_6`), `SPI_MISO3` (`U5_2`), `SPI_MOSI3` (`U5_5`) directly to `SPI BOOT FLASH IC` `U5` (also pins 7, 10, 11, 12 on p. 6/17).
- **RED FLAG (`RF-05`) — Base Address Ambiguity (`0x10200100` vs. `0x10200200`):**
  - [`bsp_thejas32.h#L36`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L36) defines `#define THEJAS32_SPI_2_3_BASE 0x10200100UL` (`SPI2`), with `(n) % 2 * 0x100` stride at [`#L209`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L209).
  - [`lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156`](../../lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156) computes `SPI_BASE_ADDR(i) + (0x100 * (i % 2))`, and [`lib/vega-bsp/thejas32/include/platform.h#L25-L26`](../../lib/vega-bsp/thejas32/include/platform.h#L25-L26) explicitly sets **`SPI2_BASE_ADDR = 0x10200100`** and **`SPI3_BASE_ADDR = 0x10200200`**.
  - **Action:** When implementing `SPI3` post-flight logging (§8.39) or config persistence, always define `THEJAS32_SPI3_BASE 0x10200200UL` (i.e., `THEJAS32_SPI_2_3_BASE + 0x100`), never `0x10200100UL`.
- **Blocking Erase Hazard (`YF-04`):** [`lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c#L119-L121`](../../lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c#L119-L121) polls `while (bStatus & 0x01)` synchronously after `0x02` / `0x20` commands. Flash writes/erases in flight must use a **non-blocking state machine** or disarmed/post-landing flush so they never stall the `1 kHz` control loop or `Timer 1` soft-PWM.

### B. `I2C2` External ADC (`U9`: TI `ADS1015` @ `0x48`)
- **Verified BSP Identification (`YF-06`):** [`lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231`](../../lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231) and [`wiring_analog.h#L24-L47`](../../lib/vega-bsp/cores/arduino/wiring_analog.h#L24-L47) prove that ARIES v3 (`#else` branch) talks to an **`ADS1015`** on `Wire8` (`I2C2` at `0x10001000`, `_REG8`, SoC pins 31/32 $\rightarrow$ `U9_9`/`U9_10` per [`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) p. 13/17 rows 21–22):
  - 7-bit I2C Address: `ADS1015_ADDRESS (0x48)` ([`wiring_analog.h#L46`](../../lib/vega-bsp/cores/arduino/wiring_analog.h#L46))
  - 4 Single-Ended Inputs: `J10_2`/`U9_4` (`ADC_CH0`), `J10_4`/`U9_5` (`ADC_CH1`), `J10_6`/`U9_6` (`ADC_CH2`), `J10_8`/`U9_7` (`ADC_CH3`) (Datasheet p. 16/17 rows 73–76)
  - Format & Config: `12-bit` (`>> BIT_SHIFT` `4`, `#L44`), `3300 SPS` (`0x00C0`, `#L41`), `PGA_4_096V` (`0x0200`, `#L29`), single-shot conversion (`0x8100`, `#L24,#L42`).
- **Non-Blocking Requirement:** [`Wire8.cpp#L145-L281`](../../lib/vega-bsp/cores/arduino/Wire8.cpp#L145-L281) spins endlessly on status registers without bounded cycle timeouts. A Betaflight `U9` driver on [`THEJAS32_I2C(2)`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L43,L145) must use split `start conversion` $\rightarrow$ `read conversion` states across `TASK_BATTERY` ticks (`10–50 Hz`) with bounded timeouts, and validate `0x48` ACK on silicon.

---

## 3. The 3-UART Hardware Pinch & Airborne Bus Allocation (`RF-01`, `RF-02`)

### A. Physical Header Reality ([`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) pp. 13–14/17; [`serial_uart_aries.c#L50-L96`](../../src/platform/ARIES/serial_uart_aries.c#L50-L96))
- **`UART0` (`0x10000100`, IRQ 0, [`PB0`/`PB1`](../../src/platform/ARIES/io_def_generated.h#L116-L135)):** Wired **only** to onboard **`CP2102N` (`U10_17`/`U10_18`)** USB-UART bridge (Datasheet p. 11/17 & p. 13/17 rows 23–24). **Not broken out to any header.**
- **`UART1` (`0x10000200`, IRQ 1, `PB2`/`PB3`):** Exposed on **`J2_13` (`TX1`, SoC Pin 45)** and **`J2_15` (`RX1`, SoC Pin 50)** (Datasheet p. 14/17 rows 25–26).
- **`UART2` (`0x10000300`, IRQ 2, `PB4`/`PB5`):** Exposed on **`J5_2` (`TX2`, SoC Pin 106)** and **`J5_1` (`RX2`, SoC Pin 105)** (Datasheet p. 14/17 rows 27–28).

### B. Airborne Peripheral Demand vs. Available UARTs
Without USB attached in flight, NIDAR `PS 3` (`§8.35–8.38`, [`03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md)) demands **three** links:
1. **RC Receiver:** `REC BT-101` (`SBUS` / `PPM` / `PWM`, **no CRSF**) or `TARANG - RC` (`SBUS` / `MAVLink`)
2. **GNSS Module:** `BotNavigator GNSS V1` (`115200` UART) or `Orbit Sam` (`38400` UART)
3. **Telemetry Radio:** `TARANG TELE 86520` (`3.3–5V` UART, SiK MAVLink) or `FxMesh V1.2` (`3.3V` TTL UART)

**Why `SoftSerial` Is NOT Recommended:** [`serial_softserial.c#L68-L172`](../../src/main/drivers/serial_softserial.c#L68-L172) requires `timerHardware_t` hardware input-capture timer channels; THEJAS32 exposes 3 basic countdown timers ([`bsp_thejas32.h#L40-L41,L117`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L40-L41)) without input capture, and bit-banged TX/RX would contend with `Timer 1` soft-PWM (`IRQ 8`) at `100 MHz`.

### C. Conflict-Free Wiring Topologies (Zero Unlisted Bridge MCUs per Rulebook PDF pp. 40–41 §3/§5)

| Topology | `UART1` (`J2_13/15`) | `UART2` (`J5_1/2`) | Free GPIO (`PA*`) | `I2C0` (`J10_10/12`) | Trade-Offs |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Option A (Recommended with `REC BT-101`)** | **Telemetry** (`TARANG TELE 86520` @ `57600`) | **GNSS** (`BotNavigator`/`Orbit Sam` @ `38400`/`57600`) | **`PPM` RC input** on 1 free `EXTI` GPIO (`PA16..21` / `PA25..31`) | **Compass** (in GNSS) + **Baro** (`BMP280`/`DPS310`) | Solves **both** the 3-UART pinch (`RF-01`) and missing 16550 HW SBUS inverter (`RF-02`) with zero extra ICs (`§8.34`). Requires lightweight GPIO-EXTI `PPM` RX capture (`~500 B`). |
| **Option B (If `TARANG` Combined RC+MAVLink)** | **TARANG Link** (MAVLink `RC_CHANNELS` + Telemetry) | **GNSS** (`BotNavigator`/`Orbit Sam`) | Unused / failsafe switch | **Compass** + **Barometer** | Needs only 2 UARTs if Enercomp `TARANG` carries RC+MAVLink over one UART (`[PENDING VENDOR CONFIRMATION]`). |
| **Option C (External `SBUS` Inverter + TX/RX Split)** | **RC `SBUS` RX** (with non-Chinese NPN inverter) | **GNSS / Telemetry** | — | — | Only 2 UARTs exist; splitting one UART's TX & RX across unrelated peripherals forces matching baud rates and fragile half-duplex routing (not recommended). |

---

## 4. Verified Pin & Bus Conflict-Free Matrix (`ARIESV3` Competition Configuration)

Out of `32` `GPIO` lines [`PA0..PA31`](../../src/platform/ARIES/io_def_generated.h#L16-L47), `11` are owned or reserved on-board (`PA0`, `PA1..4`, `PA5..8`, `PA22`, plus `PA23`/`PA24` active-LOW RGB LED left High-Z per [`target.h#L207`](../../src/platform/ARIES/target/ARIESV3/target.h#L207) / `Erratum 11`), leaving **`20` `OWNER_FREE` GPIOs** (`PA9..PA21`, `PA25..PA31`) because `UART0..2` now reside on virtual [`PB0..PB5`](../../src/platform/ARIES/io_def_generated.h#L116-L135).

| Subsystem | SoC Resource & Code Anchor | Physical Pins / Datasheet Page | Logic Level / Speed | Status & Constraints |
| :--- | :--- | :--- | :--- | :--- |
| **Bench USB MSP/CLI** | `UART0` (`0x10000100`, IRQ 0, [`target.h#L226-L229`](../../src/platform/ARIES/target/ARIESV3/target.h#L226-L229)) | `U10` `CP2102N` $\rightarrow$ `J6` USB-C (DS p. 11, 13/17) | `115200` baud, `FCR=0x00` ([`serial_uart_aries.c#L233`](../../src/platform/ARIES/serial_uart_aries.c#L233)) | Bench/config only; idle during airborne flight. |
| **IMU (`ICM-42688P`)** | `SPI0` (`0x10000600`) + `EXTI` ([`target.h#L252-L260`](../../src/platform/ARIES/target/ARIESV3/target.h#L252-L260), [`bus_spi_aries.c#L43`](../../src/platform/ARIES/bus_spi_aries.c#L43)) | `PA5..PA8` (`J1_5..8`), `PA0` (`J2_11` DRDY) | `3.3V`, `12.5 MHz` (`Div 1`), `1 kHz` | Verified on silicon (`18–19 us` burst — [`phase_19_crsf_rx_battery.md#L105,L172`](../../logs/dev/phase_19_crsf_rx_battery.md#L105)). |
| **Motors 1–4** | `Timer 1` (`IRQ 8`) Soft-PWM ([`target.h#L243-L250`](../../src/platform/ARIES/target/ARIESV3/target.h#L243-L250), [`pwm_motor_aries.c#L380-L381`](../../src/platform/ARIES/pwm_motor_aries.c#L380-L381)) | `PA1..PA3` (`J2_9,7,16`), `PA4` (`J2_14`) (DS p. 14/17) | `3.3V`, `400 Hz` *(or `50–200 Hz` for `RD ESC`)* | Verified on silicon; confirm `RD S-Series ESC 25A` rate (`RF-07`). |
| **Status LED0** | `GPIO1` (`0x10180000`, [`target.h#L207,L215`](../../src/platform/ARIES/target/ARIESV3/target.h#L207)) | `PA22` (`LD1_4` Green, active-LOW) | `3.3V`, `12 mA` max (DS p. 2, 4/17) | Verified (`Erratum 11`, [`09_PHASE_19B_SILICON_PURPLE_LED_REGRESSION.md#L23`](../code_audit/09_PHASE_19B_SILICON_PURPLE_LED_REGRESSION.md#L23)). |
| **Telemetry / GNSS** | `UART1` (`0x10000200`, IRQ 1, [`target.h#L232-L235`](../../src/platform/ARIES/target/ARIESV3/target.h#L232-L235)) | `J2_13` (`TX1`), `J2_15` (`RX1`) (DS p. 14/17) | `3.3V` TTL, `FCR=0x00` | No HW inverter; keep baud `<= 115200` (`57600` ideal). |
| **GNSS / Telemetry** | `UART2` (`0x10000300`, IRQ 2, [`target.h#L238-L240`](../../src/platform/ARIES/target/ARIESV3/target.h#L238-L240)) | `J5_2` (`TX2`), `J5_1` (`RX2`) (DS p. 14/17) | `3.3V` TTL, `FCR=0x00` | Enabled in Phase `19H` ([`phase_19h_uart_i2c_accuracy_remediation.md#L75`](../../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md#L75)). |
| **RC `PPM` (Option A)** | `GPIO` + `EXTI` (`IRQ 11`, [`bsp_thejas32.h#L74`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L74)) | e.g., `PA16` (`J10_11`) or `PA25` (`J9_7`) (DS p. 15/17) | `3.3V`, `12 mA` max | Keep Bank 0 (`PA0`) isolated per `Erratum 6` ([`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L187`](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L187)). |
| **Compass + Baro** | `I2C0` (`0x10000800`, `_REG8`, [`bsp_thejas32.h#L37`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L37)) | `J10_12` (`SCL0`), `J10_10` (`SDA0`) (DS p. 13/17) | `3.3V`, external pull-ups | Non-blocking `_REG8` state machine required (`YF-04`). |
| **Battery V/I ADC** | `I2C2` (`0x10001000`, `_REG8`, [`bsp_thejas32.h#L43`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L43)) | Internal Pins 31/32 $\rightarrow$ `U9` (`ADS1015` `0x48`, [`wiring_analog.h#L46`](../../lib/vega-bsp/cores/arduino/wiring_analog.h#L46)) | `J10_2` (`CH0`), `J10_4` (`CH1`) `<= 3.3V` (DS p. 16/17) | Verify `0x48` ACK on silicon + PDB divider scaling (`YF-06`). |
| **Post-Flight Flash** | `SPI3` (`0x10200200`, [`platform.h#L26`](../../lib/vega-bsp/thejas32/include/platform.h#L26)) | Internal SoC $\rightarrow$ `U5` (`AT25SF161`, DS p. 13/17) | `2 MB` NOR Flash (`1f:86:01`) | Use `0x10200200`, never `0x10200100` (`RF-05`). |

---

## 5. Multi-UART IRQ & Soft-Float CPU Real-Time Analysis (`YF-02`, `YF-03`)

1. **16550 `FCR = 0x00` Interrupt Density (`Erratum 1`, [`serial_uart_aries.c#L231-L233`](../../src/platform/ARIES/serial_uart_aries.c#L231-L233)):**
   - Because hardware FIFOs are disabled (`FCR = 0x00`), every received byte triggers one UART RX IRQ (`11,520` IRQs/s at `115200` baud if verbose NMEA streams continuously).
   - **Optimization:** Configure u-blox M10 to emit **only `UBX-NAV-PVT`** ([`gps.c#L2194-L2228`](../../src/main/io/gps.c#L2194-L2228): `92 B` struct payload + `6 B` UBX header + `2 B` Fletcher checksum = `100 B`/frame) at `10 Hz` and disable NMEA (`1,000 B/s` vs. `> 10 KB/s` multi-sentence NMEA at `10 Hz`), keeping `H19` critical sections brief and eliminating `ORE` risk even at `38400` or `57600` baud.
2. **RV32I Soft-Float Headroom (`Erratum 12`, [`ARIES.mk#L61-L62`](../../src/platform/ARIES/mk/ARIES.mk#L61-L62)):**
   - Flight loop is clamped to `1.0 kHz` (`DEFAULT_PID_PROCESS_DENOM 8` at [`target.h#L176`](../../src/platform/ARIES/target/ARIESV3/target.h#L176) and [`config.h#L23-L26`](../../src/platform/ARIES/target/ARIESV3/config.h#L23-L26); PID WCET $\approx 290\,\mu\text{s}$ per [`02_WORKING_TREE_REVIEW_AND_TECHNICAL_DEBT.md#L99`](../code_audit/02_WORKING_TREE_REVIEW_AND_TECHNICAL_DEBT.md#L99)).
   - Silicon test capture [`logs/dev/phase_19_crsf_rx_battery.md#L105,L172`](../../logs/dev/phase_19_crsf_rx_battery.md#L105) / [`tempfiles/olderfiles/phase19.4.txt`](../../tempfiles/olderfiles/phase19.4.txt) verified peak `1 kHz` diagnostic sum `386–390 us <= 420 us` (`CRSF+TX+ADC` + `PID(290)` + `IMU(18–19 us)`), retaining `> 58%` CPU headroom.
   - Therefore, run `AltHold` / `PosHold` / `5-WP` / `RTL` at **`25–50 Hz`** (down from upstream [`TASK_POSITION_RATE_HZ = 100`](../../src/main/flight/position.h#L25)) using single-precision `float` and `sin_approx`/`cos_approx`/`atan2_approx`, staggering `I2C` Baro/Mag/`ADS1015` ticks so no single `1000 us` frame overruns.

---

## 6. Decision Scoring & Deep-Dive Critique (0 to 10)

| Decision / Finding | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **Correcting `SPI3` (`0x10200200`) & Identifying `U9` as `ADS1015` (`0x48`)** | **10/10** | Verified line-for-line in [`platform.h#L25-L26`](../../lib/vega-bsp/thejas32/include/platform.h#L25-L26), [`spi.h#L156`](../../lib/vega-sdk/vega-sdk/bsp/include/spi.h#L156), and [`wiring_analog.cpp#L162-L231`](../../lib/vega-bsp/cores/arduino/wiring_analog.cpp#L162-L231). |
| **Flagging 3-UART Pinch (`RF-01`) & Recommending `PPM` / Single-Link `TARANG`** | **9.5/10** | Directly matches [`ARIESv3 0_Datasheet_14-10-24.pdf`](../../oldfiles/logs/ARIESv3%200_Datasheet_14-10-24.pdf) pp. 13–14/17 without adding forbidden helper MCUs (Rulebook PDF pp. 40–41). |
| **Disabling NMEA / Running `10 Hz UBX-NAV-PVT` on `16550 FCR=0x00`** | **9.0/10** | Cuts `16550` 1-byte RX IRQ traffic (`serial_uart_aries.c#L233`) while maintaining `> 58%` soft-float loop headroom (`target.h#L176`). |

### Deep-Dive Critique
- **What Went Wrong Previously:** Earlier KB documents assumed `UART0/1/2` could serve USB + RC + GPS/Telemetry simultaneously and left `SPI3` documented at `0x10200100` (`SPI2`) while marking `U9` unknown.
- **What Could Have Been Done Better:** Checking `wiring_analog.cpp` and `platform.h` during initial hardware inspection resolves `U9` (`ADS1015`) and `SPI3` (`0x10200200`) immediately.
- **What Were the Good Parts:** Moving `UART0..2` to `PB0..PB5` in Phase `19H` freed `20` `PA*` GPIOs (`io_def_generated.h#L16-L135`), alongside untouched `I2C0`/`I2C1` and `SPI1`/`SPI2` headers for clean sensor expansion.
