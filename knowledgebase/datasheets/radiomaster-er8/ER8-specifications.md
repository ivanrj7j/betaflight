# RadioMaster ER8 specifications

This reference records the specifications RadioMaster publishes for the **ER8 2.4 GHz ELRS PWM receiver**, SKU `HP0157.RX-ER8`. The [manufacturer PDF](ER8-user-manual.pdf) includes the specifications and connector drawing. [RadioMaster specification table](https://radiomasterrc.com/products/er8-2-4ghz-elrs-pwm-receiver)

| Field | Published value |
| :--- | :--- |
| Radio | 2.4 GHz ExpressLRS, diversity antennas |
| Receiver power supply | 4.5–8.4 V DC |
| Outputs | Eight PWM outputs, CRSF or SBUS serial output |
| Serial connector | Four-pin CRSF, labeled `−`, `+`, `RX`, `TX` |
| Factory firmware | ExpressLRS 3.3.0, ER8 2.4 GHz Diversity+8xPWM RX target |
| Receiver telemetry transmit power | Up to 100 mW |
| External battery sensing range | 4.0–35 V DC on the separate `EXT-V` input |
| Dimensions and mass | 43 × 30 × 15 mm, 16.5 g |

ExpressLRS documents a normal CRSF receiver UART setting of **420,000 baud** with receiver TX inversion disabled. Verify the connected unit's serial protocol and baud in its Web UI if the capture cannot identify CRSF. [ExpressLRS receiver UART settings](https://www.expresslrs.org/quick-start/webui/)
