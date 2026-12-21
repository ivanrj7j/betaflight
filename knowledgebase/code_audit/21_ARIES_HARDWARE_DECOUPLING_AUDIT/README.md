# ARIES hardware decoupling audit

This audit maps the replaceable hardware around the ARIESV3 flight controller. Each report traces build selection, board assignments, hardware drivers, retained settings, shared processing, and tests. The reports are the handoff for the implementation agent.

| Batch | Hardware | Report |
| --- | --- | --- |
| 1 | Holybro M10 GNSS, IST8310 and LIS3MDL compasses | [GNSS and compass](01_GNSS_AND_COMPASS.md) |
| 2 | ICM-42688P IMU and BMP388 barometer | Pending |
| 3 | RadioMaster ER8 receiver and SiK telemetry radios | Pending |
| 4 | INA219 and ADS1015 battery sensing, and PWM ESC outputs | Pending |
| 5 | CP2102N USB bridge, AT25SF161 flash, and onboard status LED | Pending |

Batch 1 found that the M10 bench switch affects the compass driver, GPS parser set, navigation feature gates, diagnostics, and warm-boot UART assignments. The report records the independent replacement boundaries and separate acceptance cases for GNSS-only and compass-only swaps. The [earlier runtime concurrency audit](../20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md) documents timing and shared-resource defects referenced in this review.

## Code size and replacement estimates

Every completed batch reports its inspected source footprint, the estimated lines to add or change for a hardware swap after decoupling, and how many inspected lines of existing logic can carry over. Each report states the replacement assumptions and records one-time decoupling separately. Planning estimates use nonblank source lines and exclude tests and bench work. Shared ranges can appear in multiple batches, so batch totals should only be added after deduplication.

| Batch | Replacement scenario | Lines to add or change after decoupling | Inspected lines of existing logic reusable |
| --- | --- | ---: | ---: |
| [1 · GNSS and compass](01_GNSS_AND_COMPASS.md#5-code-size-and-replacement-estimate) | Both already supported | 5–20 | About 2,400–2,500 |
| 1 | New I²C compass driver | 110–225 | About 2,300 |
| 1 | New receive-only GNSS protocol | 260–475 | About 1,850–1,950 |
| 1 | New GNSS protocol and new compass driver | About 370–690 | About 1,800 |
