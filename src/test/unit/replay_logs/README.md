# Curated Proxy Log Replay Set (Batches 1–4)

Curated from `tempfiles/older files/` (147 files) and `tempfiles/whole_lotta_logs/` (173 files: 63 byte-identical to `older files`, 110 unique new). Original files remain untouched in `tempfiles/`.

## Selection Criteria
1. **Verified decoded evidence over file size:** real `HEX` payloads and `MSP_STATUS` sensor masks (offset `4:6`: `0x0008` GPS, `0x0004` MAG, `0x000C` MAG+GPS), ignoring false-positive `0xFD` bytes (`74`/`'J'`) in MSP logs and removing byte-identical duplicates.
2. **Dynamic variation over idle zeros:** ranked by unique decoded payloads (`gpsU`, `magU`, `rcU`, `anU`, `batU`, `motU`, `setMot`, `crsf`, `latU`).
3. **Golden + real historical fault/edge coverage:** clean baselines paired with dropouts, invalid epochs, `I2C0` starvation, `I2C0`/`I2C2` error storms, `MAIN_FREEZE`, UART0 frame splicing, and a 3.7-hour `micros()` wraparound soak.
4. **Pure + combined topology coverage:** single-protocol streams alongside combined dual-USB sessions.

## Known Gaps
- **Batch 2 (IMU & Barometer):** Across all 257 unique logs, **0** captures show `SENSOR_ACC` (`0x0001`), `SENSOR_BARO` (`0x0002`), or a physical BMP388 readout. Full IMU/baro replay requires synthetic/datasheet MMIO byte fixtures in unit tests.
- **Raw UART2 / I2C / SPI:** USB proxy logs capture `UART0` only (except COBS-framed raw ER8 `UART1` captures at 576000 baud in Batch 3).

## Selected Files

| Batch | File | Role | Size | Duration | Reason |
| :--- | :--- | :---: | ---: | ---: | :--- |
| `batch_1_gnss_compass` | [`b1_m10_ist8310_motors_mega_20261218.log`](batch_1_gnss_compass/b1_m10_ist8310_motors_mega_20261218.log) | `golden` | 5,649,090 B | 467.9 s | NEW #1 combined GNSS+IST8310+battery+motors run (468s, gpsU=1893, M10=78 fix>0:75 latU=70, magU=57, sens=0x000C, setMot=176) |
| `batch_1_gnss_compass` | [`b1_m10_gps_msp_golden_20261212.log`](batch_1_gnss_compass/b1_m10_gps_msp_golden_20261212.log) | `golden` | 3,829,500 B | 574.9 s | Longest GPS-only M10->MSP_RAW_GPS session (575s, gpsU=1645, sens=0x0008, fix>0:21/21) |
| `batch_1_gnss_compass` | [`b1_m10_ist8310_drop_fault_20261213.log`](batch_1_gnss_compass/b1_m10_ist8310_drop_fault_20261213.log) | `fault` | 2,972,339 B | 333.5 s | Highest dynamic IST8310 XYZ (magU=263, gpsU=762) with real GPS stall drop (sens=0x000C->0x0004, i2c0E=13) |
| `batch_1_gnss_compass` | [`b1_m10_ist8310_mavlink_dynamic_20261218.log`](batch_1_gnss_compass/b1_m10_ist8310_mavlink_dynamic_20261218.log) | `golden` | 2,611,437 B | 302.6 s | Strong IST8310 XYZ (magU=168, gpsU=356, sens=0x000C) in dual-USB MAVLink+motors run |
| `batch_1_gnss_compass` | [`b1_m10_ist8310_clean_hold_20261213.log`](batch_1_gnss_compass/b1_m10_ist8310_clean_hold_20261213.log) | `golden` | 1,033,142 B | 114.0 s | Steady simultaneous GPS+IST8310 hold (114s, gpsU=338, magU=81, sens=0x000C, motU=19) |
| `batch_1_gnss_compass` | [`b1_m10_outdoor_3d_locked_nav_pvt_20261212.log`](batch_1_gnss_compass/b1_m10_outdoor_3d_locked_nav_pvt_20261212.log) | `golden` | 329,682 B | 234.3 s | Long 100%-locked outdoor UBX NAV-PVT stream (234s, 1134/1134 valid 3D) |
| `batch_1_gnss_compass` | [`b1_m10_outdoor_51min_soak_nav_pvt_20261212.log`](batch_1_gnss_compass/b1_m10_outdoor_51min_soak_nav_pvt_20261212.log) | `golden` | 432,098 B | 3062.5 s | 51-minute outdoor 3D soak (3063s, 1340/1340 valid 3D) testing long-term continuity |
| `batch_1_gnss_compass` | [`b1_m10_outdoor_brief_loss_nav_pvt_20261212.log`](batch_1_gnss_compass/b1_m10_outdoor_brief_loss_nav_pvt_20261212.log) | `edge` | 60,619 B | 43.5 s | Outdoor NAV-PVT with brief ~2-3s fix loss (198/211 valid 3D) |
| `batch_1_gnss_compass` | [`b1_m10_indoor_unstable_nav_pvt_20261212.log`](batch_1_gnss_compass/b1_m10_indoor_unstable_nav_pvt_20261212.log) | `edge` | 220,999 B | 187.6 s | Indoor unstable/invalid epochs (330/895 valid 3D) testing gnssFixOK gating |
| `batch_1_gnss_compass` | [`b1_m10_divisor_scan_20261212.log`](batch_1_gnss_compass/b1_m10_divisor_scan_20261212.log) | `edge` | 49,980 B | 108.1 s | UART2 divisor scan confirming NAV-PVT locks only at divisor 27 (94 reports) |
| `batch_2_imu_barometer` | [`b2_icm42688p_phase18_standalone_bench.txt`](batch_2_imu_barometer/b2_icm42688p_phase18_standalone_bench.txt) | `golden` | 16,632 B | 0.0 s | Only physical ICM-42688P hardware log (WHO_AM_I + 14B burst standalone bench) |
| `batch_2_imu_barometer` | [`b2_cli_sensor_config_dump_20261221.log`](batch_2_imu_barometer/b2_cli_sensor_config_dump_20261221.log) | `golden` | 598,642 B | 177.1 s | Live CLI status/dump from 2026-12-21 capturing real acc_hardware/baro_hardware/baro_i2c defaults (badcrc=4) |
| `batch_2_imu_barometer` | [`b2_nogyro_combined_negative_baseline_20261218.log`](batch_2_imu_barometer/b2_nogyro_combined_negative_baseline_20261218.log) | `negative` | 1,354,692 B | 291.8 s | Full combined build confirming NOGYRO arming lockout and sens=0x000C (no ACC/BARO bits) |
| `batch_2_imu_barometer` | [`b2_timer2_main_freeze_fault_20261203.txt`](batch_2_imu_barometer/b2_timer2_main_freeze_fault_20261203.txt) | `fault` | 5,207,948 B | 576.0 s | Loaded foreground run capturing 3 MAIN_FREEZE events (576s, setMot=606) |
| `batch_3_rc_telemetry` | [`b3_er8_raw_crsf_576000_s1_20261215.log`](batch_3_rc_telemetry/b3_er8_raw_crsf_576000_s1_20261215.log) | `golden` | 1,600,837 B | 32.5 s | Largest raw COBS ER8 UART1 CRSF wire capture @ 576000 baud (238 KB) |
| `batch_3_rc_telemetry` | [`b3_er8_raw_crsf_576000_s2_20261215.log`](batch_3_rc_telemetry/b3_er8_raw_crsf_576000_s2_20261215.log) | `golden` | 1,089,662 B | 22.5 s | Second independent raw ER8 UART1 CRSF capture @ 576000 baud (165 KB) |
| `batch_3_rc_telemetry` | [`b3_er8_betaflight_msp_rc_live_20261215.log`](batch_3_rc_telemetry/b3_er8_betaflight_msp_rc_live_20261215.log) | `golden` | 2,577,212 B | 325.3 s | Best live CRSF->MSP_RC integration run without MAVLink (325s, rcU=209, crsf=76557) |
| `batch_3_rc_telemetry` | [`b3_er8_mavlink_ina_mega_20261218.log`](batch_3_rc_telemetry/b3_er8_mavlink_ina_mega_20261218.log) | `golden` | 6,668,223 B | 877.2 s | Richest simultaneous ER8+MAVLink+MSP+INA219+IST8310 run (877s, rcU=211, crsf=152382, mav=12539, i2c0E=622) |
| `batch_3_rc_telemetry` | [`b3_dual_usb_msp_mavlink_post_fix_20261218.log`](batch_3_rc_telemetry/b3_dual_usb_msp_mavlink_post_fix_20261218.log) | `golden` | 1,354,692 B | 291.8 s | Post-I2C0-fix combined dual-USB capture (292s, mav=2992, gpsU=159, magU=39, rcU=24, INA=170 stale=0) |
| `batch_3_rc_telemetry` | [`b3_dual_usb_max_mavlink_20261218.log`](batch_3_rc_telemetry/b3_dual_usb_max_mavlink_20261218.log) | `golden` | 5,723,104 B | 852.4 s | Highest MAVLink frame volume dual-USB soak (852s, mav=13740, gpsU=742, magU=100, M10=65/65) |
| `batch_3_rc_telemetry` | [`b3_dual_usb_3h42m_wrap_soak_20261218.log`](batch_3_rc_telemetry/b3_dual_usb_3h42m_wrap_soak_20261218.log) | `edge` | 2,901,226 B | 13302.4 s | 3.7-hour soak (13302s, mav=6971, INA=1050 stale=0) crossing 32-bit micros() wraparound (~71m35s) |
| `batch_3_rc_telemetry` | [`b3_mavlink_only_clean_20261216.log`](batch_3_rc_telemetry/b3_mavlink_only_clean_20261216.log) | `golden` | 401,499 B | 191.4 s | Cleanest pure MAVLINK_ONLY stream (191s, mav=2238, badcrc=0) |
| `batch_3_rc_telemetry` | [`b3_mavlink_phase10_clean_20261216.log`](batch_3_rc_telemetry/b3_mavlink_phase10_clean_20261216.log) | `golden` | 343,115 B | 42.3 s | Phase 10 MAVLINK_ONLY + HBHEX stream (42s, mav=1693, badcrc=0) |
| `batch_3_rc_telemetry` | [`b3_msp_configurator_handshake_20261218.log`](batch_3_rc_telemetry/b3_msp_configurator_handshake_20261218.log) | `golden` | 173,402 B | 37.8 s | Compact TX/RX MSPv1 Configurator handshake (38s, cmd=1,2,3,5,101,160) |
| `batch_3_rc_telemetry` | [`b3_msp_save_post_fix_phase7_1.log`](batch_3_rc_telemetry/b3_msp_save_post_fix_phase7_1.log) | `golden` | 2,974,305 B | 294.8 s | Post-probe-fix Configurator save (295s, badcrc=23 vs 497 pre-fix) |
| `batch_3_rc_telemetry` | [`b3_msp_probe_splice_pre_fix_phase7.log`](batch_3_rc_telemetry/b3_msp_probe_splice_pre_fix_phase7.log) | `fault` | 3,221,912 B | 342.3 s | Pre-probe-fix UART0 [HBHEX] frame-splice regression (badcrc=497) |
| `batch_4_battery_esc` | [`b4_ina219_standalone_live_pack_20261218.log`](batch_4_battery_esc/b4_ina219_standalone_live_pack_20261218.log) | `golden` | 1,724 B | 10.8 s | Live INA219 I2C0 4S pack readout (0x399F, 13.88-23.90-15.90 V) |
| `batch_4_battery_esc` | [`b4_ina219_combined_post_fix_20261218.log`](batch_4_battery_esc/b4_ina219_combined_post_fix_20261218.log) | `golden` | 1,354,692 B | 291.8 s | Post-fix combined Betaflight INA219 (INA=170, stale=0, anU=261, batU=218) |
| `batch_4_battery_esc` | [`b4_ina219_zero_volt_healthy_i2c0_20261217.log`](batch_4_battery_esc/b4_ina219_zero_volt_healthy_i2c0_20261217.log) | `edge` | 17,533 B | 146.4 s | Healthy I2C0 (stale=0, 147 samples) at 0.00 V distinguishing wiring vs bus error |
| `batch_4_battery_esc` | [`b4_ina219_low_volt_soak_20261217.log`](batch_4_battery_esc/b4_ina219_low_volt_soak_20261217.log) | `golden` | 79,914 B | 687.1 s | Longest standalone INA219 I2C0 soak (687s, 688 samples, stale=0) |
| `batch_4_battery_esc` | [`b4_ina219_i2c0_starvation_short_fault_20261218.log`](batch_4_battery_esc/b4_ina219_i2c0_starvation_short_fault_20261218.log) | `fault` | 402,274 B | 50.7 s | Pre-fix confirmed.bin shared-I2C0 starvation (INA=49, stale=23, i2c0E=19, crsf=120009) |
| `batch_4_battery_esc` | [`b4_ina219_i2c0_starvation_long_fault_20261218.log`](batch_4_battery_esc/b4_ina219_i2c0_starvation_long_fault_20261218.log) | `fault` | 5,723,104 B | 852.4 s | Longest INA219 starvation soak (852s, INA=1327, stale=642) |
| `batch_4_battery_esc` | [`b4_ina219_i2c0_error_storm_20261221.log`](batch_4_battery_esc/b4_ina219_i2c0_error_storm_20261221.log) | `fault` | 566,486 B | 119.3 s | 2026-12-21 I2C0 error-storm resilience capture (i2c0E=1759, INA=223 stale=0, mav=1456) |
| `batch_4_battery_esc` | [`b4_ads1015_zero_crc_clean_soak_20261212.log`](batch_4_battery_esc/b4_ads1015_zero_crc_clean_soak_20261212.log) | `golden` | 3,903,013 B | 457.2 s | Cleanest zero-BAD_CRC dynamic ADS1015 battery soak (457s, anU=1721, batU=1720, badcrc=0) |
| `batch_4_battery_esc` | [`b4_ads1015_battery_soak_20261216.log`](batch_4_battery_esc/b4_ads1015_battery_soak_20261216.log) | `golden` | 7,230,008 B | 673.0 s | Highest-volume changing ADS1015 session (673s, anU=2282, batU=2454) |
| `batch_4_battery_esc` | [`b4_ads1015_i2c2_error_burst_fault.log`](batch_4_battery_esc/b4_ads1015_i2c2_error_burst_fault.log) | `fault` | 823,179 B | 168.2 s | Real ADS1015 I2C2 error-burst regression (168s, i2c2E=344, anU=256, batU=265) |
| `batch_4_battery_esc` | [`b4_pwm_motor_sliders_stress_20261203.txt`](batch_4_battery_esc/b4_pwm_motor_sliders_stress_20261203.txt) | `golden` | 11,733,771 B | 1116.2 s | Largest MSP_SET_MOTOR/MSP_MOTOR variation soak (1116s, motU=198, setMot=572) |
| `batch_4_battery_esc` | [`b4_pwm_timer1_phase16_standalone_bench.txt`](batch_4_battery_esc/b4_pwm_timer1_phase16_standalone_bench.txt) | `golden` | 9,950 B | 0.0 s | Standalone Phase 16 Timer 1 soft-PWM bench verification log |
