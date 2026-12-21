# ARIES runtime concurrency audit

Findings for `optimization/m10-gps-betaflight-test` at `2f1c0919d`. Each batch has its own report. The reports record source evidence, trigger conditions, impact, and verification status.

| Batch | Scope | Report |
| --- | --- | --- |
| 1 | Interrupts, missed deadlines, jitter, and watchdog resets | [Interrupts and timing](01_INTERRUPTS_AND_TIMING.md) |
| 2 | Deadlocks, livelocks, starvation, priority inversion, convoy effects, and busy waits | [Progress and resource contention](02_PROGRESS_AND_CONTENTION.md) |
| 3 | Races, data races, atomicity violations, tearing, and ABA | [Shared state and atomicity](03_SHARED_STATE_AND_ATOMICITY.md) |
| 4 | Ordering violations, memory reordering, and volatile access | [Ordering and visibility](04_ORDERING_AND_VISIBILITY.md) |
| 5 | GPIO read-modify-write, bus transactions, and DMA cache coherency | [GPIO, bus transactions, and DMA](05_GPIO_BUS_AND_DMA.md) |
| 6 | Power-up and reset races | [Power-up and reset](06_POWER_UP_AND_RESET.md) |
| 7 | Stack overflow, false sharing, and thrashing | [Stack use, false sharing, and thrashing](07_STACK_FALSE_SHARING_AND_THRASHING.md) |
| 8 | Receiver latency, command freshness, and failsafe timing | [Receiver latency and failsafe](08_RECEIVER_LATENCY_AND_FAILSAFE.md) |

## Hardware dependencies across audited batches

The counts classify the primary dependency of the **36 numbered findings** across all eight completed batches. Some findings cross layers. RT1-01 depends on ARIESV3's polled SPI3 transfer and gyro timing even though the logger uses shared foreground scheduling. Protocol or device-specific findings follow the selected protocol or peripheral driver across controllers. The counts measure findings. Firmware size and porting effort depend on the replacement hardware.

| Batch | ARIES hardware or target integration | Protocol or device-specific code | Shared Betaflight logic |
| --- | --- | --- | --- |
| [1](01_INTERRUPTS_AND_TIMING.md) | **3** · RT1-01 through RT1-03. SPI3 timing, Timer 1 PWM, Timer 2 probe | **0** | **1** · RT1-04. Scheduler admission |
| [2](02_PROGRESS_AND_CONTENTION.md) | **2** · RT2-01 and RT2-04. ARIES polled TX dependency and I²C0 admission | **1** · RT2-05. MAVLink queue ordering | **2** · RT2-02 and RT2-03. Serial wait helpers and scheduler fallback |
| [3](03_SHARED_STATE_AND_ATOMICITY.md) | **2** · RT3-03 and RT3-05. Clear-on-read UART status and I²C completion history | **0** | **3** · RT3-01, RT3-02, and RT3-04. UART RX/TX snapshots and gyro EXTI counter wrap |
| [4](04_ORDERING_AND_VISIBILITY.md) | **1** · RT4-04. I²C STOP acknowledgment | **2** · RT4-02 and RT4-03. CRSF link statistics and UBX baud detection | **1** · RT4-01. Gyro EXTI timing snapshot |
| [5](05_GPIO_BUS_AND_DMA.md#4-hardware-dependency-and-design-assessment) | **1** · RT5-01. PA22 LED toggle in foreground and Timer 2 ISR | **1** · RT5-02. IST8310 sample validity | **1** · RT5-03. SPI configuration write status in IMU setup |
| [6](06_POWER_UP_AND_RESET.md#4-hardware-dependency-and-design-assessment) | **3** · RT6-01 through RT6-03. SPI3 recovery scan, logger commit before reboot, and I²C shutdown | **0** | **0** |
| [7](07_STACK_FALSE_SHARING_AND_THRASHING.md#4-hardware-dependency-and-design-assessment) | **3** · RT7-01, RT7-02, and RT7-04. Interrupt stack margin, probe stack sampling, and SPI0 recovery | **0** | **2** · RT7-03 and RT7-05. Stack scan cost and failed gyro sample accounting |
| [8](08_RECEIVER_LATENCY_AND_FAILSAFE.md#5-hardware-and-receiver-portability) | **1** · RX8-01. THEJAS32 UART recovery | **2** · RX8-02 and RX8-07. CRSF frame ownership and subset channels | **4** · RX8-03 through RX8-06. RX scheduling, failsafe timestamps, AUX order, and stick dwell |
| **Total** | **16 of 36** | **6 of 36** | **14 of 36** |

The previously reported NAV-8 frame-rate discrepancy is recorded in Batch 1. It is excluded from this count of numbered findings.
