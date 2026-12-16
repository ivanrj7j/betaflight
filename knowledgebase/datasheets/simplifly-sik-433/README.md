# Simplifly SiK telemetry radio, 433 MHz and 100 mW

This is the radio the operator identified for the temporary ARIES UART1 bench. This reference compiles specifications from model-specific product listings. A Simplifly manufacturer PDF was unavailable in the public sources checked. [Robu product listing](https://robu.in/product/simplifly-sik-telemetry-radio-100-mw-433-mhz/) · [Robocraze specifications](https://robocraze.com/products/simplifly-sik-telemetry-radio-100-mw-433-mhz) · [Fioparts specifications](https://fioparts.com/products/sik-telemetry-radio-433-mhz-100mw)

## Published product specifications

| Item | Listed value | Source |
| --- | --- | --- |
| Model | Simplifly SiK Telemetry Radio, 433 MHz, 100 mW | [Robu](https://robu.in/product/simplifly-sik-telemetry-radio-100-mw-433-mhz/) |
| Firmware and protocol | SiK firmware and bidirectional MAVLink | [Fioparts](https://fioparts.com/products/sik-telemetry-radio-433-mhz-100mw) |
| Flight controller interface | Six-pin JST-GH UART connector | [Fioparts](https://fioparts.com/products/sik-telemetry-radio-433-mhz-100mw) |
| Ground interface | USB Type-C | [Fioparts](https://fioparts.com/products/sik-telemetry-radio-433-mhz-100mw) |
| Electrical specifications in listing | 5 V USB supply and 3.3 V logic | [Robocraze](https://robocraze.com/products/simplifly-sik-telemetry-radio-100-mw-433-mhz) |
| Antenna connector | RP-SMA | [Fioparts](https://fioparts.com/products/sik-telemetry-radio-433-mhz-100mw) |

The listings establish the connector type. The pin order, air-side power pin specification, and configured UART rates of the bench units still need confirmation for the actual hardware.

## SiK configuration reference

The [downloaded ArduPilot Mission Planner guide](ArduPilot-SiK-Mission-Planner-guide.rst) is the original reStructuredText source from the ArduPilot documentation contributors. The guide is generic SiK documentation, licensed under CC BY-SA 3.0 Unported. [Rendered guide](https://ardupilot.org/copter/docs/common-configuring-a-telemetry-radio-using-mission-planner.html) · [Upstream source](https://github.com/ArduPilot/ardupilot_wiki/blob/master/common/source/docs/common-configuring-a-telemetry-radio-using-mission-planner.rst) · [License](https://github.com/ArduPilot/ardupilot_wiki/blob/master/LICENSE)

ArduPilot documents `SERIAL_SPEED=57` as **57,600 baud** in the standard SiK setup. The serial rate is configurable. Mission Planner's SiK Radio **Load Settings** screen can read the local and remote rates when both units are linked. The temporary ARIES build uses **115,200 baud** on UART1, so the air unit's reported serial rate is the relevant comparison. The RF data rate is configured separately. [SiK configuration guide](https://ardupilot.org/copter/docs/common-configuring-a-telemetry-radio-using-mission-planner.html) · [SiK serial rate encoding](https://ardupilot.org/copter/docs/common-3dr-radio-advanced-configuration-and-technical-information.html#serial-and-air-rates-one-byte-form) · [ARIES bench session](../../integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md)
