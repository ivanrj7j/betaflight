# Porting Component Knowledge Node: Bus Peripherals (SPI & I2C)
**Component ID**: `PORT-COMP-07`  
**Parent Knowledge Graph**: [PORTING_KNOWLEDGE_GRAPH.md](../PORTING_KNOWLEDGE_GRAPH.md)  
**Primary References**:
* [10_STM32_BUS_SPI_HW.md](../../logs/hardware_inspection/10_STM32_BUS_SPI_HW.md) (Cortex-M7 L1 D-Cache invalidation & DMA2 Errata 2.1.10)
* [21_ESP32_BUS_SPI_I2C.md](../../logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md) (GDMA word alignment bounce buffers & 64-byte polled bypass)
* [THEJAS32_PROGRAMMER_MANUAL_ANALYSIS.md](../THEJAS32_PROGRAMMER_MANUAL_ANALYSIS.md) (SPI0–SPI3 and I2C0–I2C2 controllers)
* [ARIES_V3_DATASHEET_ANALYSIS.md](../ARIES_V3_DATASHEET_ANALYSIS.md) (SPI0 onboard flash `U5`, SPI3 on `J4`, I2C2 on `U9`)

---

## 1. Architectural Role & Execution Flow

The SPI and I2C serial bus drivers provide the high-speed data conduits to internal and external flight sensors:
1. **High-Speed Sensor Bus (SPI)**: Reads angular velocity and linear acceleration from the IMU (e.g. ICM42688P / BMI270) at up to 8 kHz loop rates, and interfaces with onboard SPI flash (`U5`).
2. **Peripheral Bus (I2C)**: Queries barometers, magnetometers, and specifically the **onboard external 4-channel I2C ADC chip (`U9`)** on `I2C2`.
3. **Multi-Segment Chaining**: Executes multi-byte reads with dynamic Chip Select (`CS`) negation flags (`busSegment_t`).

```mermaid
graph TD
    subgraph Sensors ["Sensors & Peripherals"]
        IMU["SPI IMU / Gyro (Header J4)"]
        FLASH["2 MB SPI Flash (U5 Onboard)"]
        ADC_U9["4-Ch External ADC (U9 Onboard)"]
    end

    subgraph Bus_Layer ["src/platform/ARIES/"]
        SPI_POLLED["Polled SPI Driver (bus_spi_aries.c)"]
        I2C_POLLED["Polled I2C Driver (Pending; USE_I2C Disabled)"]
    end

    subgraph Hardware_Controllers ["THEJAS32 SoC Hardware (Verified VEGA SDK / BSP)"]
        SPI0_HW["SPI0 Header J1 (0x10000600, 12.5 MHz IMU)"]
        SPI3_HW["SPI3 Onboard Flash U5 (0x10200200)"]
        I2C2_HW["I2C2 / IIC_ADC U9 (0x10001000, _REG8; I2C0=0x10000800, I2C1=0x10000900)"]
    end

    IMU <==> SPI0_HW
    FLASH <==> SPI3_HW
    ADC_U9 <==> I2C2_HW

    SPI0_HW <--> SPI_POLLED
    SPI3_HW <--> SPI_POLLED
    I2C2_HW -.-> I2C_POLLED
```

---

## 2. Hardware Comparison: STM32 vs. ESP32 vs. THEJAS32

Backed directly by [10_STM32_BUS_SPI_HW.md](../../logs/hardware_inspection/10_STM32_BUS_SPI_HW.md) and [21_ESP32_BUS_SPI_I2C.md](../../logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md):

| Feature | STM32 (`10_STM32_BUS_SPI_HW.md`) | ESP32 (`21_ESP32_BUS_SPI_I2C.md`) | THEJAS32 / ARIES v3.0 |
| :--- | :--- | :--- | :--- |
| **Cache Coherency Hazards** | **Critical on Cortex-M7**: L1 D-Cache causes stale reads from DMA buffers. Requires manual `SCB_InvalidateDCache_by_Addr()`. | None on internal SRAM; PSRAM uses write-back cache. | **None**: VEGA ET1031 operates directly against coherent unified SRAM. |
| **DMA Word Alignment Faults** | None: ARM DMA supports unaligned byte streams. | **Severe**: GDMA requires 32-bit aligned addresses. Unaligned buffers require `dummyRxBuf` bounce buffers and `memcpy`. | **None in polled mode**: CPU executes simple byte-level register access. |
| **Small Transfer Optimization** | Direct register polling only during boot or DMA conflict. | Explicit threshold (`ESP32S3_SPI_SHORT_POLLED_MAX_SIZE = 16`): Gyro bursts bypass DMA to save CPU cycles. | **100% Polled Mode**: Eliminates all DMA descriptor overhead, saving ~6 KB of code for <128KB build! |
| **I2C Architecture** | Interrupt/DMA state machine monitoring status registers (SB, ADDR, TXE, RXNE). | Hardware Command Coprocessor (`i2c_ll_hw_cmd_t`). | Standard register-driven Master controller with FIFO. |

---

## 3. Failure Modes & How Other Platforms Overcame Them

### Failure Mode 1: L1 Data Cache Invalidation Corruption (STM32 Cortex-M7)
* **The Bug**: On STM32H7, when SPI DMA writes incoming gyro samples into SRAM, the CPU L1 Data Cache does not know RAM changed. If the CPU subsequently reads the buffer, it reads stale cache lines, causing severe gyro packet corruption and violent flyaways.
* **Overcome By**: From [10_STM32_BUS_SPI_HW.md](../../logs/hardware_inspection/10_STM32_BUS_SPI_HW.md), STM32 forces cache invalidation across cache-line boundaries in `spiRxIrqHandler()`:
  ```c
  #ifdef __DCACHE_PRESENT
  SCB_InvalidateDCache_by_Addr(addr, size);
  #endif
  ```
* **ARIES v3.0 Resolution**: The VEGA ET1031 core in THEJAS32 operates without an aggressive non-coherent L1 cache. All writes to SRAM at `0x00200000` are immediately visible to the CPU.

### Failure Mode 2: I2C Slave Bus Latching (SDA Stuck Low)
* **The Bug**: If the flight controller reboots mid-transaction while an external I2C slave (such as the `U9` ADC or a magnetometer) is holding the SDA line low during a read ACK, the hardware I2C master sees a permanently busy bus and deadlocks.
* **Overcome By**: From [21_ESP32_BUS_SPI_I2C.md](../../logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md), implemented `i2cRecover()`:
  * Disconnects the I2C peripheral from pins.
  * Toggles SCL manually 9 times to clock out stuck slave bits.
  * Sends a software STOP condition (SCL high while SDA transitions from low to high).
  * Re-initializes the I2C master.
* **ARIES v3.0 Resolution**: Adopt this exact 9-pulse unstick sequence in `i2c_thejas32.c`.

---

## 4. Verified Register Reality vs. Historical Blueprint (`Audit 18 / 2026-12-04`)

> [!IMPORTANT]
> **Historical Blueprint Supersession:** Earlier draft revisions of this node listed `SPI0 = 0x10001000`, `SPI3 = 0x10001300`, `I2C2 = 0x10000400`, and simplified 32-bit `SPI_CTRL_REG`/`STAT`/`DATA` registers under `src/platform/THEJAS32/`. Per verified silicon drivers ([`src/platform/ARIES/bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c), [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h)) and [`18_TX_RX_I2C_ACCURACY_AUDIT.md`](../code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md), the actual hardware layout is:
> - **SPI0/SPI1 (`0x10000600` / `0x10000700`)** & **SPI2/SPI3 (`0x10200100` / `0x10200200`)**: `Control` (`+0x00`), `Status` (`+0x04`), `Baudrate` (`+0x08`), `TxData` (`+0x0C`), `RxData` (`+0x10`); Header `J1` uses `SPI0` clamped to `12.5 MHz` (`Divisor 1`) for the IMU, while `U5` SPI flash is on `SPI3` (`0x10200200`).
> - **I2C0 (`0x10000800`, IRQ 5, Pins 33/34 `J10`)**, **I2C1 (`0x10000900`, IRQ 6, Pins 96/95 `J1`)**, and **I2C2 / `IIC_ADC` (`0x10001000`, Pins 32/31 `U9`)**: Byte-wide `_REG8` registers [`Wire8.h`](../../lib/vega-bsp/cores/arduino/Wire8.h#L42-L52) (`CR=0x00`, `SR0=0x01`, `SR1=0x02`, `IER=0x03`, `TxFF=0x04`, `RxFF=0x05`, `CHL=0x06`, `CHH=0x07`, `CHHL=0x08`, `CHHH=0x09`, `TXCLR=0x0A`) with a `16 B` HW FIFO. (Note VEGA SDK `i2c.h` `I2CReg(2)` = `0x10000A00` collides with Timer 0, and `adc.h` defines a conflicting 32-bit `ADCReg_type` at `0x10001000`.)
> - **Open-Drain Caution:** When implementing `i2cUnstick()` (`IOCFG_OUT_OD`), [`io_aries.c`](../../src/platform/ARIES/io_aries.c#L131-L139) must clear `*reg = 0` before setting `*dir |= bit`, and external pull-up resistors are mandatory on silicon (no internal GPIO pull-ups).

Active production SPI driver implementation resides in [`src/platform/ARIES/bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c); hardware I2C (`USE_I2C`) remains disabled pending `U9` confirmation (`Gap 4`).

---

## 5. Verification Checklist
- [ ] Reading JEDEC ID from onboard Winbond/GigaDevice SPI Flash (`U5`) via SPI0 returns valid Manufacturer and Device ID (`0xEF4015` or similar).
- [ ] Transferring 16 bytes over SPI3 runs at up to 10 MHz clock rate without byte corruption.
- [ ] Calling `i2cRecover()` unlatches SDA if an external slave is held low during hot reset.
