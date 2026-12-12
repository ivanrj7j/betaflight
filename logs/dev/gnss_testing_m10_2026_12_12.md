# GNSS bench testing: Holybro M10 SKU12040 on ARIES v3

> **Date:** 2026-12-12 (host capture time, Asia/Kolkata)  
> **Branch:** `optimization/nidar-v2-2-footprint-and-nav`  
> **Scope:** Temporary Arduino IDE receiver probe and user-run indoor/outdoor checks. This is not a competition hardware selection, production Betaflight integration, or a new development phase.  
> **Primary probe:** [m10_uart2_divisor27.ino](../../tempfiles/gnss/m10_uart2_divisor27/m10_uart2_divisor27.ino) · [binary](../../tempfiles/gnss/m10_uart2_divisor27.bin)  
> **Host captures:** [baud scan](../../tempfiles/com9_20261212_202455_proxy.log) · [indoor](../../tempfiles/com9_20261212_203144_proxy.log) · [outdoor](../../tempfiles/com9_20261212_205438_proxy.log)

## Testing

### Purpose and method

The user wanted to establish whether the GNSS was electrically connected, whether its UART data could be decoded, and whether it could acquire a position fix. The user flashed the standalone Arduino IDE binaries from the host; the agent did not access or flash the board. The probe used ARIES UART2 for GNSS receive and UART0/COM9 at 115200 for the Serial Monitor. It counted UART line errors, checked UBX packets, decoded `NAV-PVT`, and printed a raw-byte sample every two seconds. No production GPS feature flag or target pin map was changed.

The evidence was evaluated in this order:

1. **Connection:** The user initially observed `rx_bytes=0`. After reversing the UART connection and restoring GPS TX to ARIES RX2, the user observed bytes. This establishes a working receive path in the later captures; it does not independently verify the GNSS RX input.
2. **Initial 115200 attempt:** [The first decoder sketch](../../tempfiles/gnss/m10_uart2_probe/m10_uart2_probe.ino), [an early raw capture](<../../tempfiles/gnss log.log>), and [the later COM9 capture](../../tempfiles/com9_20261212_191719_proxy.log) received hundreds of bytes per two-second interval but decoded no checksum-valid UBX or NMEA frames. [A direct UART2 register probe](../../tempfiles/gnss/m10_uart2_direct/m10_uart2_direct.ino) and [its capture](../../tempfiles/com9_20261212_201028_proxy.log) still produced undecodable data at the initial setting. The receive buffer abstraction alone was therefore not the explanation.
3. **Divisor scan:** [The scan sketch](../../tempfiles/gnss/m10_uart2_divisor_scan/m10_uart2_divisor_scan.ino) tried UART2 divisors `54`, `14`, `108`, `163`, `27`, and `651`. In [the captured scan](../../tempfiles/com9_20261212_202455_proxy.log), only divisor `27` produced decoded `NAV-PVT`: 48 frames on the first pass and 46 on the second. Under the board's nominal 100 MHz UART-clock assumption, divisor `27` corresponds to about 230400 baud. The capture confirms the working divisor; it does not independently measure the physical UART clock or prove how the module acquired its current port configuration.
4. **Indoor fixed-divisor run:** [The indoor capture](../../tempfiles/com9_20261212_203144_proxy.log) lasted 20:31:44.905–20:34:52.521. It contains 895 decoded `NAV-PVT` reports: 64 valid 2D, 330 valid 3D, and 501 invalid. `numSV` ranged from 0 to 5. All 93 complete status intervals reported zero checksum, overrun, parity, framing, and break errors. The 93 intervals totaled 92,859 received bytes and 932 checksum-valid UBX frames. The fix repeatedly came and went while the serial data continued. A sampled 100-byte `NAV-PVT` frame had calculated checksum `A3 07`, matching its received `A3 07`; its payload independently decoded as fix type 2, `gnssFixOK=1`, three satellites used, latitude 10.05744 and longitude 76.6210116. Thus the displayed fix changes are in the receiver payload rather than a text-parser artifact.
5. **Outdoor fixed-divisor run:** After the user moved outdoors with GPS TX connected, [the outdoor capture](../../tempfiles/com9_20261212_205438_proxy.log) lasted 20:54:38.067–20:55:21.521. It contains 211 `NAV-PVT` reports: 198 valid 3D and 13 invalid 3D, with four to six satellites used. The invalid reports form one approximately 2–3-second interval around 20:55:09.895–20:55:12.286, when `numSV` dropped to four; valid 3D returned at 20:55:12.505. The 22 status intervals totaled 22,008 bytes and 221 checksum-valid UBX frames with zero reported checksum or UART line errors. The reported horizontal accuracy for printed positions ranged from 2.818 to 7.106 m (median 3.395 m). `pDOP` was mostly 2.89 but reached 13.69. Reported MSL altitude changed from about +27 m to -30 m during the short capture, so the outdoor run is proof of fix and data-link operation, not a vertical-accuracy validation.

### Expected versus actual and limits

| Check | Expected for a working receive path | Actual | Verdict |
| :--- | :--- | :--- | :--- |
| UART2 data at correct divisor | Repeating checksum-valid GNSS frames | Divisor `27` produced UBX frames at about five `NAV-PVT` reports/s; the other scanned divisors did not | Confirmed for this bench setup |
| UBX field interpretation | Fix type and `gnssFixOK` come from distinct payload fields | Raw checksum and independently decoded sample matched the probe interpretation; `fix=3 INVALID` is possible | Confirmed for sampled frame and consistent with all status counters |
| Indoor versus outdoor reception | More reliable solution with better sky view | Valid reports rose from 394/895 indoors to 198/211 outdoors; outdoor reported horizontal accuracy was mostly a few metres | Strongly supports poor indoor reception; does not exclude antenna, power, or interference problems |
| GNSS RX and I2C | GPS positions arrive without these paths | Probe only reads UART2; valid positions arrived with no I2C test | GNSS receive works; GNSS RX input and compass remain unverified |
| Fix LED | Correlates with a valid receiver solution | User observed irregular blinking indoors and usable blinking only after TX was connected for the outdoor setup | User observation recorded; LED circuit and TX-dependence mechanism unproven |

## M10

### Hardware and protocol boundary

The test item is the [Holybro M10 SKU12040](https://holybro.com/products/m10-gps), the V1 standard ten-pin version. [Holybro's specifications](https://docs.holybro.com/gps-and-rtk-system/m8n-m9n-m10-gps/standard-m10-m9n-m8n-gps/overview) list a 4.7–5.2 V input and 115200 default baud. The local [SKU12040 pinout image](../../tempfiles/gnss/Holybro_M10_SKU12040_Pinout.jpg) identifies pin 1 as red 5 V, pin 2 as GPS RX, pin 3 as GPS TX, pin 4 as SCL, pin 5 as SDA, and pin 10 as GND. GPS TX pin 3 was connected to ARIES J5_1 RX2 for the successful receive tests. Other cable colors were not established by these captures; identify the remaining conductors by pin position and function. SCL/SDA serve the companion compass and were not needed for the position packets in these tests.

The probe checks `NAV-PVT` class `0x01`, ID `0x07`, 92-byte payload and its two-byte checksum. Its `fixType` byte is at payload offset 20, `flags.gnssFixOK` at 21 bit 0, `numSV` at 23, longitude and latitude at 24 and 28, `hMSL` at 36, `hAcc` at 40, ground speed at 60, and `pDOP` at 76, following the [u-blox M10 interface description](https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf#page=98). `fix=2 VALID` is a 2D solution; `fix=3 INVALID` has a 3D fix type but `gnssFixOK=0` and must not be treated as a usable fix. `nmea_ok=0` did not indicate failure because the capture had valid UBX output.

The standalone probe performs receive-only GNSS diagnostics and does not send configuration commands over GNSS RX. The fact that divisor `27` works does **not** establish that a fresh, unconfigured SKU12040 ships at 230400; Holybro lists 115200 as its default. This temporary test also does not verify production Betaflight `USE_GPS`, compass operation, GPS rescue, or competition hardware eligibility.

### Assumptions and corrections

| Earlier assumption or decision | Outcome | Evidence and correction | Score |
| :--- | :--- | :--- | :---: |
| Use the documented 115200 default as the first UART2 setting | Reasonable starting point, wrong for this observed stream | 115200 runs received bytes without valid frames; divisor `27` repeatedly decoded UBX. Use the measured working setting for this bench unit. | 5/10 |
| `rx_bytes>0` by itself proves valid GNSS communication | Wrong | Early runs had hundreds of bytes but no valid UBX/NMEA. Require checksum-valid packets and meaningful fields. | 2/10 |
| I2C must be connected for GPS positioning | Wrong | Position packets arrived without I2C; I2C compass remains untested. | 2/10 |
| A 3D `fixType` by itself proves a usable fix | Wrong | The indoor and short outdoor dropout include `fix=3 INVALID`; the `gnssFixOK` flag must also be set. | 2/10 |
| No NMEA output means the receiver is failing | Wrong | Both successful captures had `nmea_ok=0` alongside repeated checksum-valid UBX. | 2/10 |
| Exact colors of non-red conductors can be assumed from the product name | Unverified | The available pinout identifies functions and red 5 V, but these captures do not prove the colors of the other conductors. Use pin positions and labels. | 1/10 |
| Weak indoor reception was the main cause of unstable fixes | Strongly supported, not exclusive proof | Indoor valid 394/895 versus outdoor valid 198/211 with the working TX receive path; intermittent RF, antenna, or power issues remain possible. | 8/10 |
| Power and ground alone would make the fix light useful for this unit's outdoor test | Wrong as advice for this user's setup | The user reports that the power-only check did not work and that the outdoor check worked with GNSS TX connected. Keep TX to ARIES RX2 connected for repeat tests; do not infer the electrical cause from the two observations. | 1/10 |
| Valid checksum plus raw-field cross-check can separate UART/parser trouble from RF fix trouble | Right | Independent raw checksum and field decoding agree with the sketch; later status intervals have zero serial errors while fix flags change. | 9/10 |

### Open questions and handoff

- The precise reason the user's fix-light check depended on GNSS TX being connected has not been isolated with a controlled same-location A/B test or schematic-level LED investigation. Treat TX-connected operation as the reproducible bench setup, not a universal electrical requirement for GNSS satellites.
- GNSS RX input, I2C compass, true module UART-port configuration, and sustained outdoor accuracy have not been tested.
- The temporary Holybro module is outside the competition hardware selection. The existing `[PENDING TEAM CONFIRMATION]` competition GNSS and target configuration gates in [the knowledge gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) remain open.
