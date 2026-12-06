# Phase 10 Configurator handoff fix plan

The Phase 10 capture shows a MAVLink-only UART0 profile with thin-probe diagnostics. The proxy forwarded twelve valid MSP API-version requests and received zero MSP replies. The board continued streaming valid MAVLink and answered a log-list request. Correct the firmware handoff by providing explicitly named, audited artifacts for both protocols. [Phase 10 wire evidence](opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-configurator-connection-forensics) · [UART0 ownership](../../src/platform/ARIES/target/ARIESV3/target.h#L285)

## Build and stage the profile matrix

Use the existing `ARIES_FLIGHT_MODE` and `ARIES_PROBE_DEBUG` flags. Keep `ARIES_DEV_LOGGING=0` for all four builds. The probe flag controls diagnostics. The profile flag selects the UART0 protocol. Preserve the current `LEAN_MSP` profile and default BENCH behavior. [Build flag definitions](../../src/platform/ARIES/mk/ARIES.mk#L59) · [Profile source exclusions](../../src/platform/ARIES/target/ARIESV3/target.mk#L139)

| Profile | Probe | Filename stem for both `.bin` and `.elf` | Host client |
| --- | --- | --- | --- |
| `BENCH` | `0` | `betaflight_ARIESV3_bench` | Betaflight Configurator over MSP |
| `BENCH` | `1` | `betaflight_ARIESV3_bench_thin_probe` | Betaflight Configurator over MSP with diagnostic heartbeat |
| `MAVLINK_ONLY` | `0` | `betaflight_ARIESV3_mavlink_only` | pymavlink |
| `MAVLINK_ONLY` | `1` | `betaflight_ARIESV3_mavlink_only_thin_probe` | pymavlink with diagnostic heartbeat |

1. Build each profile and probe combination from clean outputs or an isolated build directory. The target uses shared output names, so archive the pair before starting the next combination. Verify the produced ELF and the freshly generated binary from the same invocation. For the first Configurator retest, prioritize the clean BENCH pair. The probe variant provides timing and health evidence when requested. [Prior build matrix](opt_phase_10_spi3_flight_logger_and_signoff.md#L94)

   Example for clean BENCH, from the repository root.

   ```sh
   make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 clean
   make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH ARIES_PROBE_DEBUG=0 ARIES_DEV_LOGGING=0 -j4
   ```

2. For each pair, stage the exact binary under `obj/main/betaflight_ARIESV3.bin` for the audit and pass the paired ELF to `build_verify.sh`. Run the existing ELF invariant suite on that build. Record the entry point, exact binary and SRAM sizes, headroom, opcode counts, flags, branch and revision. Require the `0x00202000` entry, at most `247808` bytes of SRAM use, zero RVC, zero hardware M-extension opcodes for the RV32I profile, and zero double-precision helpers. Check the full symbol table for double-precision conversions and comparisons in addition to the audit script's arithmetic check. [Build verifier](../../src/test/unit/aries/build_verify.sh) · [ELF invariant suite](../../src/test/unit/aries_elf_invariants_unittest.py)

3. Check linked protocol handlers on the same ELF. BENCH needs MSP processing and CLI entry. MAVLink-only needs the heartbeat sender and Phase 10 log service. Check probe presence independently. Compare each binary byte-for-byte with the result of RISC-V objcopy on its ELF. The test patterns accept normal compiler suffixes. If LTO changes a marker, use an equivalent linked-symbol or map assertion with the same protocol specificity. [Artifact assertions](../../src/test/unit/aries_phase10_artifact_unittest.py)

4. Stage all four pairs in `tempfiles/phase_10/` with the exact names in the matrix and a single `SHA256SUMS` covering both files of every pair. Keep the shared generic name under `obj/main/` for build verification. Archive superseded generic and probe-only aliases outside the phase handoff folder so every flashable choice in that folder identifies its protocol. Publish or update the manifest after the pairs are in place. Update the Phase 10 handoff links so the Configurator instructions point directly to the BENCH pair and the MAVLink instructions point directly to the MAVLink pair. [Current hardware handoff](opt_phase_10_spi3_flight_logger_and_signoff.md#L146)

## Regression and acceptance checks

Run these on the host. The preprocessor matrix checks that clean and thin-probe configurations keep the same UART0 owner. The replay checks that continuous MAVLink responses to an MSP request never count as the required API reply. Its positive fixture uses the actual split Phase 9 BENCH API response. The artifact suite checks the real staged directory and reports missing pairs, ambiguous names, mismatched binaries, wrong linked protocols, missing probes, and invalid hashes.

```sh
python -m unittest src.test.unit.aries_phase8_bench_unittest.BenchProfileTest -v
python -m unittest src.test.unit.aries_com_proxy_unittest -v
python -m unittest src.test.unit.aries_phase10_artifact_unittest -v
```

The artifact suite defaults to `tempfiles/phase_10/`. Set `ARIES_PHASE10_ARTIFACT_DIR` to verify a private staging directory first. Use `RISCV_TOOLCHAIN_PATH` for the RISC-V binutils directory if the toolchain is outside the existing search paths. The currently staged folder fails the new artifact contract by inspection. The source-level profile and replay checks exercise the intended behavior before packaging.

## User-run bench retest

1. Verify the host copy against `SHA256SUMS`, close the proxy before flashing, and record the selected basename, hash, and flasher result. For Configurator, select `betaflight_ARIESV3_bench.bin` first. After the flasher releases COM9, start the proxy at 115200 and connect Configurator manually to `ws://127.0.0.1:5761`. [Host flashing procedure](../../Flash_GUIDE.md)
2. Look for `24 4D 3C 00 01 01` on TX and a checksum-valid `$M>` command-1 reply on RX. Confirm the Configurator advances to firmware and board identity and loads configuration. Save both logs. If needed, repeat on the BENCH thin probe and check that `[HBHEX]` does not prevent MSP decoding. If an audited BENCH image still fails, use the trace to distinguish a silent UART from valid MSP or traffic from another profile before changing firmware. [Working Phase 9 wire trace](../../tempfiles/betaflight_logs_phase9.log#L244)
3. On the separately named MAVLink-only release image, rerun the heartbeat and read-only log-list test. Verify the target is `1:1` and the list request receives a valid reply. A zero-count list proves the exchange. Logger readiness, durable recording, and download require a committed log and readback. Keep the clean MAVLink artifact for the production soak, since the thin probe emits ASCII diagnostic messages between frames. [Phase 10 log workflow](opt_phase_10_spi3_flight_logger_and_signoff.md#L150) · [Observed log-list result](../../tempfiles/phase10.log#L2604)

The handoff is verified when all four staged pairs pass the checks and the corresponding host captures show MSP discovery on BENCH and MAVLink discovery with log-list exchange on MAVLink-only. Record that result against the actual flashed hashes in the Phase 10 log.
