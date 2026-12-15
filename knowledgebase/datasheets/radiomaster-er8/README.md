# RadioMaster ER8 2.4 GHz ExpressLRS receiver

The RadioMaster ER8 (`HP0157.RX-ER8`) is a 2.4 GHz ExpressLRS receiver with eight PWM outputs and serial support for CRSF and SBUS. RadioMaster lists a 4.5–8.4 V DC receiver supply and a 43 × 30 × 15 mm case. [RadioMaster product specifications](https://radiomasterrc.com/products/er8-2-4ghz-elrs-pwm-receiver)

## Manufacturer files

- [ER8 receiver user manual (PDF)](ER8-user-manual.pdf), which includes the specifications and connector drawings. The English text contains stray ER6 and ER4 references. Use the ER8 drawings and the model-specific product page to cross-check those passages. [Official PDF](https://cdn.shopify.com/s/files/1/0609/8324/7079/files/ER8.pdf?v=1726133954)
- [ER8 product photo (JPG)](ER8-product-photo.jpg). The case is marked **ER8**, **ExpressLRS 2.4**, and **HV**, with **CH1–CH8** and **BATT** labels along the left edge. [Official product photo](https://radiomasterrc.com/cdn/shop/files/ER8-1.jpg?v=1750061563&width=1000)
- [ER8 specifications](ER8-specifications.md) records the model-specific manufacturer table, alongside the specifications in the original ER8 manual.
- [RadioMaster USB UART Tool connection guide (PDF)](RadioMaster-USB-UART-Tool-Connection-Guide.pdf) shows the supported four-wire programming connection for the ER8. [RadioMaster programming tool](https://radiomasterrc.com/products/radiomaster-expresslrs-usb-uart-flasher-v2)

## Firmware and protocol references

RadioMaster publishes the ER8 user manual and the UART-tool connection guide. The firmware and wire-level references are the [ExpressLRS Web UI guide](ExpressLRS-Web-UI.md) and the [Team BlackSheep CRSF protocol specification](TBS-CRSF-protocol.md). [ExpressLRS Web UI](https://www.expresslrs.org/quick-start/webui/) · [Upstream CRSF specification](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md)

## ARIES receiver bench status

The standalone bench verified **ER8 TX → ARIES UART1 RX (`J2_15`)** using non-inverted CRSF at nominal **420000 baud** and common ground. The bench image logged through the USB bridge at **576000 baud**. The [capture build and host instructions](../../../logs/dev/phase_10_er8_uart1_bench.md) include the binary and the proxy and logger commands. [ARIES UART details](../../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#gap-2-rc-receiver-protocol--serial-inversion-realities)

Four physical COM9 captures yielded **17,009 RC frames** and **692 link-statistics frames**. All link reports showed **100% uplink quality**. Bridge CRC errors, missing record numbers, CRSF CRC errors and reported UART losses were zero within the capture windows. The [latest timeline](../../../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture) records the throttle, yaw, pitch and roll inputs under the AETR mapping assumption. CH5–CH16 stayed constant. Return telemetry, link-loss recovery and the full Betaflight Receiver tab remain to be verified.
