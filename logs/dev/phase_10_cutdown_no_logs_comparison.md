# Cutdown build with flight recording disabled

## Scope and reproduction

On `optimization/navigation`, rebuilt a control and a no-logs comparison from the same working tree as `cutdown.bin`. Both use `ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_DEV_LOGGING=0 ARIES_NAV=1 ARIES_PROBE_DEBUG=0 ARIES_CUTDOWN=1`. The comparison uses a temporary forced-include header that includes `platform.h` and undefines `USE_ARIES_SPI3_LOGGER`. The same command adds `-DENABLE_TELEMETRY_MAVLINK_LOG=0`. Both builds use isolated object directories and the standard SRAM cap. [Control build settings](phase_10_cutdown_navigation.md#4-build-and-measured-output)

## Result

| Metric | Logging on | Logging off | Difference |
| --- | ---: | ---: | ---: |
| Binary bytes | 206,832 | **194,828** | **12,004 B smaller** |
| Linked SRAM placement including alignment | 246,656 | **231,392** | **15,264 B saved** |
| Headroom under the 247,808 B limit | 1,152 | **16,416** | **15,264 B gained** |

The comparison ELF is `317,844 B`, linked at `0x00202000`. The linker reports `_end=0x0023A7E0`. The difference between the section sum and placement is 10 bytes of alignment in the log-free image. The paired BIN passed the byte-for-byte ELF check. Both the **10/10 build checks** and **12/12 M10 ELF checks** passed. The opcode audit found zero RVC, hardware M-extension, or FPU instructions.

Symbol inspection confirmed removal of the SPI3 flash transfer and flight recorder task/service from the comparison. MAVLink log dispatch is disabled by its compiler flag. Configurator MSP, MAVLink telemetry, both holds, mission navigation, and RTL remain linked. These are build results with physical verification pending.

The logging-enabled release remains at `obj/main/betaflight_ARIESV3.bin` and `tempfiles/phase_10/cutdown.bin`. The experiment uses only build-local overrides and does not change the target's logging defaults. [No-logs BIN](../../tempfiles/phase_10/cutdown_no_logs.bin) · [No-logs ELF](../../tempfiles/phase_10/cutdown_no_logs.elf)

## Retrospective

**10/10 as a size measurement.** The matched control reproduces the existing release placement exactly and isolates the recorder and log-transfer cost. **0/10 for satisfying the flight-recording requirement by itself.** This image measures the savings while omitting the log producer and download path. A separate compliant record path would need its own approval and verification before competition use.
