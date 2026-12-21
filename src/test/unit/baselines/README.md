# Pre-Decoupling Verification Baselines (Batches 1–4)

- **Branch:** `optimization/hardware-decoupling` (branched off `optimization/m10-gps-betaflight-test` @ `529398c4474c052ab58bf0d05bbe760e677dd9e1`)
- **Date:** `2026-12-21`
- **Firmware Source Edits:** **0** (unmodified codebase baseline)
- **Binary Rollback Archive (gitignored):** `tempfiles/decoupling_baseline/<profile>/betaflight_ARIESV3.{elf,bin,map}`
- **Active `obj/main/` Image Left On Disk:** `combined_dual_usb_full`

---

## 1. Firmware Build Matrix (`firmware/`)

| Profile | Make Flags | `.bin` Size | SRAM (`text+data+bss`) | Headroom (`247,808 B`) | `.pg_registry` | `eepromData` | `_stack_size` | `_end` | Symbols (`nm`) | `build_verify.sh` | `elf_invariants` |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :---: | :---: |
| [`combined_dual_usb_full`](firmware/combined_dual_usb_full/metrics.json) | `BENCH_DUAL_USB`, `INA219=1`, `M10=1`, `CLI=0`, `PROBE=1`, `DEV_LOGGING=0` | `175,232 B` | `213,114 B` | `34,694 B` | `1,176 B` | `8,192 B` | `8,192 B` | `0x00236080` | `1,293` | PASS (`0`) | PASS (`0`) |
| [`bench_plain`](firmware/bench_plain/metrics.json) | `BENCH`, `INA219=0`, `M10=0`, `CLI=0`, `PROBE=0`, `DEV_LOGGING=0` | `131,232 B` | `163,802 B` | `84,006 B` | `1,120 B` | `8,192 B` | `8,192 B` | `0x00229fe0` | `1,042` | PASS (`0`) | PASS (`0`) |
| [`mavlink_only`](firmware/mavlink_only/metrics.json) | `MAVLINK_ONLY`, `INA219=0`, `M10=0`, `CLI=0`, `PROBE=0`, `DEV_LOGGING=0` | `121,132 B` | `155,274 B` | `92,534 B` | `1,148 B` | `8,192 B` | `8,192 B` | `0x00227e90` | `1,043` | PASS (`0`) | PASS (`0`) |

Each profile directory stores:
- `metrics.json` — exact byte sizes, SHA-256, linker bounds, and key symbol presence flags.
- `nm_symbols.txt` — sorted `<type> <size> <name>` list for exact pre/post decoupling diffs.
- `build_verify.log` — 10-point silicon invariant audit log.
- `elf_invariants.log` — `aries_elf_invariants_unittest.py` output (`ARIES_EXPECT_M10_MAG=1 ARIES_EXPECT_M10_PROBE=1` on `combined_dual_usb_full`).

*(Note: `nm_symbols.txt` records `--defined-only` symbols, so LTO-inlined/local symbols such as `lis3mdlDetect`, `ist8310Detect`, or `ariesProbeTickMain` appear as `false` there while `.map`-based checks inside `elf_invariants.log` still confirm link presence.)*

---

## 2. Host Test Baseline (`host_tests/`)

Recorded via [`scripts/run_host_baseline.py`](../../../../scripts/run_host_baseline.py) (`61` C++ suites: all `56` `aries_*_unittest.cc` + `scheduler_unittest`, `gps_conversion_unittest`, `compass_ist8310_unittest`, `baro_bmp388_unittest`, `baro_bmp280_unittest`; plus `6` Python suites):

- **C++ Suites:** **`61 / 61` PASS** (**`869 / 869`** tests PASS, `0` fail, `0` skip)
- **Python Suites:** **`5 / 6` PASS** (**`70`** tests PASS)
  - Known environment failure (not a code regression): `aries_phase10_artifact_unittest.py` (`16` tests) fails because archived `tempfiles/phase_10/betaflight_ARIESV3_bench.{bin,elf}` deliverables are absent from this checkout.

### Measured Host Runner Speedups (`6` CPU cores, `ccache` enabled via `/tmp/aries-ccache`)

| Run Mode | Build Time | Exec Time | Total Wall Time | Speedup vs. Sequential |
| :--- | ---: | ---: | ---: | ---: |
| Legacy sequential (`61` separate `make` calls) | — | — | `470.0 s` (`7m50s`) | `1.0×` |
| Parallel cold (`--clean --cov`, cold `ccache`) | `182.89 s` | `5.22 s` | `188.11 s` (`3m08s`) | **`2.5×`** |
| Parallel warm (incremental `--cov`) | `2.16 s` | `13.45 s` | `15.62 s` | **`30.1×`** |

---

## 3. `gcov` Branch-Coverage Floor (`host_tests/gcov_branch_summary.json`)

Captured across **`30 / 31`** target Batch 1–4 files via [`scripts/extract_gcov_summary.py`](../../../../scripts/extract_gcov_summary.py) (best single-suite coverage per file, not union). Lowest baseline files to prioritize when writing decoupling tests:
- `gyro_init.c` — **no `.gcda`** (uncovered in current ARIES host suites)
- `gyro_sync.c` — `0.00%` line / `0.00%` branch taken
- `accgyro_mpu.c` — `10.76%` line / `6.67%` branch taken
- `serial_feature_map.c` — `11.66%` line / `10.00%` branch taken
- `accgyro_spi_icm426xx.c` — `15.29%` line / `7.14%` branch taken
- `gps.c` — `25.54%` line / `16.74%` branch taken
- `compass.c` — `45.79%` line / `26.15%` branch taken

*(Caveat: the `motor.c` entry matched `pg/motor.c` inside `aries_rx_no_gyro_scheduler_unittest/pg`, not `drivers/motor.c`; track `drivers/motor.c` separately when adding Batch 4 tests.)*

---

## 4. Re-Running Verification

```sh
# Fast warm host run (all suites, no gcov overhead)
python3 scripts/run_host_baseline.py

# Affected batch only (1|2|3|4)
python3 scripts/run_host_baseline.py --batch 1

# Full coverage snapshot + branch report
python3 scripts/run_host_baseline.py --clean --cov --write-baseline
python3 scripts/extract_gcov_summary.py

# Snapshot one firmware profile (run RISC-V make + capture outside sandbox)
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 -j6
python3 scripts/capture_firmware_profile.py combined_dual_usb_full "ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0"
```
