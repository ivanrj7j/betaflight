# CLI and Blackbox build verification

## Build policy for the combined profile

Use `ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_BENCH_CLI=0` for future combined Configurator and MAVLink images. The target already undefines `USE_BLACKBOX`. Keep the separate SPI3 flight recorder and its MAVLink export. Plain `BENCH` still defaults to CLI on unless explicitly overridden. [Make defaults](../../src/platform/ARIES/mk/ARIES.mk#L65) · [Target Blackbox gate](../../src/platform/ARIES/target/ARIESV3/target.h#L79) · [Target CLI gate](../../src/platform/ARIES/target/ARIESV3/target.h#L379)

## Saved artifacts reviewed

The older `betaflight_ARIESV3_ina219_usb_mavlink.elf` links `cliPrintVar` and other CLI code. The newer Batch 4 combined ELF links MSP, MAVLink, and the SPI3 logger and has no interactive CLI or Blackbox implementation symbols. The latest navigation ELF in `obj/main` and its staged `phase_nav` counterpart are `MAVLINK_ONLY` and contain neither interactive CLI nor Blackbox. Files in the repository establish the compiled features of each artifact. The test did not identify the binary currently on the physical board.

## Controlled builds and expected results

Full combined sensor/communications bench settings, held constant across fresh object directories:

```text
TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1
ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 ARIES_SIZE_TRIM=0
```

The preprocessor output for `config.c` showed `USE_CLI` only in the CLI-on build and `USE_BLACKBOX` in neither. Both define `USE_MSP`, `USE_TELEMETRY_MAVLINK`, and `USE_ARIES_SPI3_LOGGER`. The validated off build also links `mspFcProcessCommand`, `taskTelemetry` and `ariesLoggerService`.

| Variant | Linked SRAM placement | Result |
| --- | ---: | --- |
| `ARIES_BENCH_CLI=0 ARIES_NAV=0` | **213,632 B** | Linked, **34,176 B free** |
| `ARIES_BENCH_CLI=1 ARIES_NAV=0` | **256,848 B** | Link rejected, **9,040 B over** |
| `ARIES_BENCH_CLI=0 ARIES_NAV=1` | **274,000 B** | Link rejected, **26,192 B over** with the stock full profile |

The matched bench comparison shows **43,216 B less SRAM** with CLI off. Placement uses `_end - 0x00202000`, including alignment. The CLI-off section sum reported by GNU `size` is `213,622 B`; placement includes another `10 B` of alignment.

The resulting verification image uses `0x00202000`, has a **175,732 B** BIN and **311,336 B** ELF, and disassembles to **zero RVC opcodes**. The M10 ELF suite passed **12/12** when pointed at the isolated build products. `build_verify.sh` stops at its branch gate on `optimization/navigation`. No firmware source, target settings defaults, build scripts, or previous named artifacts were changed. The staged bench image is for the CLI/Blackbox comparison and uses `ARIES_NAV=0`. Physical verification is pending.

[Staged bench BIN](../../tempfiles/phase_10/cli_blackbox_verify/betaflight_ARIESV3_dual_usb_bench_cli_off.bin) · [Staged ELF](../../tempfiles/phase_10/cli_blackbox_verify/betaflight_ARIESV3_dual_usb_bench_cli_off.elf)
