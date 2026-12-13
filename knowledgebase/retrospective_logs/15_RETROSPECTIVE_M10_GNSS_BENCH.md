# Retrospective Log 15: Holybro M10 GNSS bench test

## 1. Executive summary and file traceability

- **Domain:** Temporary Holybro M10 SKU12040 receiver check on ARIES v3 UART2; separate from competition GNSS selection and production Betaflight integration.
- **Primary test record:** [GNSS testing and M10 bench log](../../logs/dev/gnss_testing_m10_2026_12_12.md).
- **Probe source:** [fixed-divisor Arduino IDE sketch](../../tempfiles/gnss/m10_uart2_divisor27/m10_uart2_divisor27.ino) and [scan sketch](../../tempfiles/gnss/m10_uart2_divisor_scan/m10_uart2_divisor_scan.ino).
- **Physical captures:** [scan](../../tempfiles/com9_20261212_202455_proxy.log), [indoor](../../tempfiles/com9_20261212_203144_proxy.log), and [outdoor](../../tempfiles/com9_20261212_205438_proxy.log).
- **Configurator follow-up:** [user-flashed M10 profile report](../../logs/dev/phase_10_m10_gps_betaflight_bench.md) and [COM9/Configurator capture](../../tempfiles/gnss%20test.log).
- **Official references:** [Holybro SKU12040 product and specifications](https://holybro.com/products/m10-gps), [Holybro V1/V2 details](https://docs.holybro.com/gps-and-rtk-system/m8n-m9n-m10-gps/standard-m10-m9n-m8n-gps/overview), [u-blox M10 `NAV-PVT` field definition](https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf#page=98).

The bench receiver and receive path worked. A divisor scan found checksum-valid UBX only at UART2 divisor `27` in the captured test; the fixed probe then recorded 895 indoor `NAV-PVT` reports with 394 valid, versus 211 outdoor reports with 198 valid. The outdoor run had a single short invalid interval, and both fixed-divisor runs reported zero checksum and UART line errors. This supports poor indoor sky visibility as the main reason for the earlier fluctuating fix. The user's separate observation that the fix-light check worked only with GNSS TX connected must be preserved as a setup fact; its electrical mechanism is not established.

## 2. Decision and action scoring rubric (0 to 10)

| Decision or assumption | Score | Evaluation rationale |
| :--- | :---: | :--- |
| Begin at Holybro's documented 115200 default | 5/10 | Sound first trial, but this tested stream produced only undecodable bytes there; default specifications cannot override on-bench protocol evidence. |
| Treat nonzero RX byte count as proof of valid GNSS traffic | 2/10 | Hundreds of bytes arrived at the wrong divisor without a single valid frame. UBX checksum and semantic fields were the necessary checks. |
| Use a direct UART2 probe to distinguish hardware readout from parser failure | 8/10 | The direct-register attempt also failed at the initial setting, reducing the chance that the Arduino receive buffer alone caused the problem. |
| Scan divisors and repeat the successful setting | 9/10 | Both divisor-`27` passes produced valid `NAV-PVT`; the other captured trials did not. The fixed run and zero-error counters confirmed repeatability. |
| Check `gnssFixOK` as well as `fixType` | 10/10 | The captures contain `fix=3 INVALID`; using fix type alone would report an unsafe usable position. |
| Infer indoor reception from the indoor/outdoor comparison | 8/10 | The same receive path gave 394/895 valid indoors and 198/211 valid outdoors. Antenna placement, interference, and power are not separately excluded. |
| Recommend a power-only fix-light check for this particular setup | 1/10 | The user reported that it did not work and that the TX-connected outdoor check did. Future bench instructions should preserve TX to ARIES RX2. |
| Infer every conductor color from a generic product pinout | 1/10 | Only red 5 V is identified in the available pinout; the remaining conductor colors were not established by the captures. Wiring guidance should use numbered pins and labels. |
| Use checksum-valid raw UBX and status counters as primary evidence | 9/10 | An independent checksum and field decode agreed with the probe; no checksum or line errors appeared in the fixed-divisor captures. |
| Move from standalone probe to an opt-in Configurator profile with an independent coordinate line | 9/10 | The nine-minute user flash showed increasing GPS bytes and navigation solutions, live fix/position, repeated `MSP_RAW_GPS` replies and no logged CRC, stall or trap alerts. This validates temporary display integration without proving GNSS command RX or competition readiness. |

## 3. Deep-dive critique

### What went wrong

1. The first 115200 runs conflated **bytes received** with **protocol decoded**. Their `ubx_ok=0` was evidence of a serial setting or signal problem, not of a satellite fix problem.
2. Early interpretation of the LED and a power-only test was too confident. A later user test found a TX-connected setup necessary for the observed outdoor light behavior. The available captures do not establish whether TX itself, LED circuitry, or another simultaneous condition caused that difference.
3. A `fixType` of 3 was initially easy to read as a fix by itself; u-blox's `gnssFixOK` bit disambiguates a usable fix from `fix=3 INVALID`.
4. The module's 115200 shipping default and the successful divisor-`27` run were different facts. The tested UART clock and the module's present configuration were not independently measured.

### What could have been done better

1. Scan serial divisors and require checksum-valid UBX earlier, before attributing all failed parses to hardware wiring or the receiver.
2. Label the LED's physical indication and test power-only versus TX-connected at the **same location and power source**. The indoor/outdoor captures are excellent for reception comparison, but they do not isolate the TX/LED mechanism.
3. Request `NAV-SAT` or `NAV-SIG` signal strength data and a longer outdoor capture before drawing any conclusion about antenna quality or absolute accuracy. The existing short outdoor run still had a 2–3-second dropout and large altitude movement.

### What worked well

1. A receive-only temporary probe avoided changing production `USE_GPS` configuration or competition hardware assumptions.
2. Raw bytes, UBX checksum checks, `fixType`, `gnssFixOK`, `numSV`, accuracy, DOP, and UART error counters separated serial integrity from satellite solution quality.
3. The outdoor comparison showed a much higher valid-fix fraction while the data link stayed clean, providing a useful test outcome without claiming full production sign-off.

## 4. Current handoff

For a repeat of **this bench setup**, use a regulated 5 V supply and ground, keep GNSS TX connected to ARIES J5_1 RX2, and use either the [fixed divisor-27 probe](../../tempfiles/gnss/m10_uart2_divisor27/m10_uart2_divisor27.ino) or the [opt-in Configurator test binary](../../tempfiles/phase_10/betaflight_ARIESV3_m10_bench_probe.bin). The user-flashed [follow-up capture](../../tempfiles/gnss%20test.log) physically verified the temporary Betaflight GPS display path: navigation count advanced from 17 to 2881, fix/coordinates changed, the proxy decoded 1768 `MSP_RAW_GPS` responses, and the user reported successful Configurator display. GNSS RX commands, I2C compass, power-only LED behavior, sustained open-sky quality, and production/competition GNSS selection remain unverified. The competition GNSS hardware gap in [the assumptions register](../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) remains pending.

The later [IST8310 build-selection follow-up](../../logs/dev/phase_10_m10_ist8310_compass_bench.md) switches the **opt-in M10 firmware source selection** from LIS3MDL to IST8310 without deleting either driver file. Its [new binary](../../tempfiles/phase_10/betaflight_ARIESV3_m10_ist8310_bench_probe.bin) links `ist8310Detect` and excludes the LIS3MDL object; physical I2C0 compass detection and heading are still unverified. Ordinary ARIES builds continue to select LIS3MDL.
