# ARIES hardware decoupling audit

This audit maps the replaceable hardware around the ARIESV3 flight controller. Each report traces build selection, board assignments, hardware drivers, retained settings, shared processing, and tests. The reports are the handoff for the implementation agent.

| Batch | Hardware | Report |
| --- | --- | --- |
| 1 | Holybro M10 GNSS, IST8310 and LIS3MDL compasses | [GNSS and compass](01_GNSS_AND_COMPASS.md) |
| 2 | ICM-42688P IMU and BMP388 barometer | [IMU and barometer](02_IMU_AND_BAROMETER.md) |
| 3 | RadioMaster ER8 receiver and SiK telemetry radios | [RC receiver and telemetry](03_RC_RECEIVER_AND_TELEMETRY.md) |
| 4 | INA219 and ADS1015 battery sensing, and PWM ESC outputs | [Battery sensing and ESC output](04_BATTERY_SENSING_AND_ESC_OUTPUT.md) |
| 5 | CP2102N USB bridge, AT25SF161 flash, and onboard status LED | [USB bridge, flash, and status LED](05_USB_BRIDGE_FLASH_AND_STATUS_LED.md) |
| Strategy | Batches 1–4 decoupling & no-hardware regression strategy | [Decoupling & no-hardware regression strategy](06_DECOUPLING_AND_NO_HW_REGRESSION_STRATEGY.md) |
| Impl & Assumptions | Complete Batches 1–4 changes (`38` commits, `31` files) & `ASM-01..18` register | [Changes & assumptions register](07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md) |

Batch 1 found that the M10 bench switch affects the compass driver, GPS parser set, navigation feature gates, diagnostics, and warm-boot UART assignments. The report records the independent replacement boundaries and separate acceptance cases for GNSS-only and compass-only swaps. The [earlier runtime concurrency audit](../20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md) documents timing and shared-resource defects referenced in this review.

Batch 2 found that the IMU and barometer can be replaced independently. The report traces saved sensor bindings, startup error propagation, SPI and EXTI constraints, and the barometer's conversion and trim handling. It covers 3,820 nonblank source lines and records four hardware swap estimates. [IMU and barometer findings](02_IMU_AND_BAROMETER.md#3-decoupling-findings-and-implementation-handoff)

Batch 3 found that a compatible CRSF receiver and a transparent MAVLink radio can reuse their protocol implementations, provided each has a compatible UART assignment. The report covers 4,905 nonblank source lines and traces the conflicting historical UART1 allocations, receiver timing and freshness, the USB mux, and MAVLink backpressure. [RC receiver and telemetry findings](03_RC_RECEIVER_AND_TELEMETRY.md#3-decoupling-findings-and-implementation-handoff)

Batch 4 traces 2,826 nonblank source lines across ADS1015 and INA219 acquisition, shared battery state, and Timer 1 PWM. It records how each measurement source reports unavailable data, how motor pins are resolved, and why the configured PWM rate can differ from the delivered rate. [Battery sensing and ESC findings](04_BATTERY_SENSING_AND_ESC_OUTPUT.md#3-decoupling-findings-and-implementation-handoff)

Batch 5 traces 3,461 nonblank source lines across UART0, the host proxy, the SPI3 logger and LED0. It records the compatible bridge and LED paths alongside flash geometry, startup timing, in-flight partition accounting, and reboot behavior. All five reports are complete. [USB bridge, flash, and status LED findings](05_USB_BRIDGE_FLASH_AND_STATUS_LED.md#3-decoupling-findings-and-implementation-handoff)

## Code size and replacement estimates

Every completed batch reports its inspected source footprint, the estimated lines to add or change for a hardware swap after decoupling, and how many inspected lines of existing logic can carry over. Each report states the replacement assumptions and records one-time decoupling separately. Planning estimates use nonblank source lines and exclude tests and bench work. Shared ranges can appear in multiple batches, so batch totals should only be added after deduplication.

| Batch | Replacement scenario | Lines to add or change after decoupling | Inspected lines of existing logic reusable |
| --- | --- | ---: | ---: |
| [1 · GNSS and compass](01_GNSS_AND_COMPASS.md#5-code-size-and-replacement-estimate) | Both already supported | 5–20 | About 2,400–2,500 |
| 1 | New I²C compass driver | 110–225 | About 2,300 |
| 1 | New receive-only GNSS protocol | 260–475 | About 1,850–1,950 |
| 1 | New GNSS protocol and new compass driver | About 370–690 | About 1,800 |
| [2 · IMU and barometer](02_IMU_AND_BAROMETER.md#5-code-size-and-replacement-estimate) | Both already supported | 0–35 | About 3,690–3,740 |
| 2 | New polled SPI IMU driver | 280–500 | About 3,040–3,240 |
| 2 | New forced-conversion I²C barometer driver | 215–380 | About 3,300–3,340 |
| 2 | New IMU and barometer drivers | 495–880 | About 2,650–2,850 |
| [3 · RC receiver and telemetry](03_RC_RECEIVER_AND_TELEMETRY.md#5-code-size-and-replacement-estimate) | Compatible CRSF receiver and transparent MAVLink radio | 0–25 | About 4,720–4,800 |
| 3 | Existing alternate serial receiver driver and transparent radio | 10–45 | About 3,860–4,040 |
| 3 | New serial receiver protocol and transparent radio | 150–300 | About 3,860–3,940 |
| 3 | Compatible receiver and new basic telemetry protocol | 240–450 | About 3,910–3,980 |
| 3 | New serial receiver and new basic telemetry protocol | 390–750 | About 3,050–3,120 |
| [4 · Battery sensing and ESC output](04_BATTERY_SENSING_AND_ESC_OUTPUT.md#5-code-size-and-replacement-estimate) | Compatible sensing hardware and standard-PWM ESC | 0–30 | About 2,660–2,730 |
| 4 | New voltage-only digital monitor, existing current and PWM paths | 90–175 | About 2,520–2,590 |
| 4 | New I²C voltage/current adapter, standard-PWM ESC | 145–285 | About 2,290–2,480 |
| 4 | Existing battery sensing, new timed-pulse ESC format using Timer 1 | 140–280 | About 2,420–2,590 |
| 4 | New I²C voltage/current and new timed-pulse ESC adapters | 285–565 | About 2,050–2,340 |
| [5 · USB bridge, flash, and status LED](05_USB_BRIDGE_FLASH_AND_STATUS_LED.md#5-code-size-and-replacement-estimate) | Compatible USB–UART bridge on existing UART0 | 0–10 | About 3,240–3,320 |
| 5 | Compatible GPIO status LED, including pin/polarity changes | 0–12 | About 3,240–3,320 |
| 5 | Different NOR with compatible commands, addressing and erase geometry | 5–30 | About 3,200–3,300 |
| 5 | New SPI NOR adapter on existing SPI3 | 140–300 | About 2,850–3,080 |
| 5 | Compatible bridge and GPIO LED plus new SPI NOR adapter | 140–325 | About 2,830–3,070 |
