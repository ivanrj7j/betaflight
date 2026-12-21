# Batch 7 · Stack use, false sharing, and thrashing

## 1. Scope and baseline

This batch reviewed the ARIESV3 execution stack and interrupt frames, stack diagnostics and scheduler cost, and repeated work during SPI0 IMU failure. It also checked for cache-line false sharing in the audited interrupt and foreground paths. The baseline was `optimization/m10-gps-betaflight-test` at `2f1c0919d`. The December 18 combined bench ELF is identical to the staged `combined_fixed.elf`. The ELF places `_enoinit` at `0x00232eb8`, `_sstack` at `0x00232ee0`, and `_estack` at `0x00234ee0`. These ranges provide an 8,192-byte stack and 40 bytes of SRAM padding above retained configuration. The linker assertions verify layout and reservation size. [Bench build](../../../logs/dev/phase_10_ina219_shared_i2c0.md#L42) · [Linker layout](../../../src/platform/ARIES/link/aries_v3.ld#L121-L164)

## 2. Findings

### RT7-01 · High · ARIES stack and interrupt integration · The arming warning margin is smaller than one normal interrupt call chain

`taskStackCheck()` latches its low-water flag when fewer than 256 watermark bytes remain. It runs at a nominal 10 Hz, and the disarmed arming-status path reads the last latched result. ARIES trap entry subtracts 128 bytes from the interrupted context's `sp` and writes registers before calling C. It performs no stack-boundary check before those writes. The C handler and UART1 callback continue using that stack. In the archived ELF, the ordinary UART1 receive path has the following simultaneous frame sizes when the CRSF callback has entered, before its own calls. [Stack threshold and latch](../../../src/main/drivers/stack_check.c#L33-L37) · [Watermark scan and latch](../../../src/main/drivers/stack_check.c#L68-L100) · [Task rate](../../../src/main/fc/tasks.c#L450-L464) · [Disarmed arming branch](../../../src/main/fc/core.c#L389-L405) · [Low-water arming gate](../../../src/main/fc/core.c#L470-L487) · [Trap prologue](../../../src/platform/ARIES/startup.S#L132-L182) · [C dispatch](../../../src/platform/ARIES/system.c#L406-L425) · [UART1 callback dispatch](../../../src/platform/ARIES/serial_uart_aries.c#L422-L436) · [UART1 ISR wrapper](../../../src/platform/ARIES/serial_uart_aries.c#L469-L486) · [CRSF callback registration](../../../src/main/rx/crsf.c#L708-L723)

| Active frame | Bytes | Archived ELF evidence |
| --- | ---: | --- |
| `trap_entry` | 128 | Stack adjustment at `0x00202140` |
| `handle_trap` | 32 | `__riscv_save_4` at `0x00227ba4` retains 32 bytes |
| `thejas32_uart1_isr` | 32 | 16 bytes in `__riscv_save_0` plus a 16-byte frame |
| `uartIrqHandler` | 48 | `__riscv_save_10` at `0x00227b88` retains 48 bytes |
| `uartIngestRxByte` | 0 | Tail transfer to the registered callback at `0x00204ef8` |
| `crsfDataReceive` | 64 | `__riscv_save_12` at `0x00227b78` retains 64 bytes |
| **Total** | **304** | **48 bytes larger than the 256-byte warning margin** |

If an interrupt arrives while the live foreground stack has only the nominal warning margin left, this receive path can move `sp` below `_sstack`. Deeper foreground or interrupt callees can then overwrite the adjacent retained-SRAM region. The linker gap is ordinary SRAM padding. The first interrupt frame uses the current `sp` before the fatal-trap path can stop motor output, so a stack fault during entry can also prevent that handler from being reached. The ELF establishes the insufficient numerical margin for this path. Actual foreground peak depth and a physical overflow remain unverified. This is a residual issue in the RUN-4 arming guard. [Linker padding](../../../src/platform/ARIES/link/aries_v3.ld#L133-L163) · [Emergency stop inside the C panic path](../../../src/platform/ARIES/system.c#L313-L322) · [Earlier RUN-4 work](../../../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md#L286-L289)

### RT7-02 · Medium · ARIES thin probe · Reported stack use misses deeper foreground and interrupt frames

The thin probe initializes `minSpSeen` to `_estack` and updates it only when `ariesProbeTickMain()` samples `sp` from `TASK_MAIN`. Its `debug[1]` and heartbeat stack fields derive from that single sampling site. IRQ handlers and other foreground tasks can use deeper frames and return before `TASK_MAIN` reads `sp`. Timer 2 reads its own `sp` for the freeze dump, without adding it to the minimum. `debug[7]` checks only the first 32-bit stack watermark word. An intact word can coexist with a small remaining margin and does not validate the reported peak. In the archive, the normal sample is a single `mv a5,sp` at `0x00215ac0` inside `taskMain`. [Probe initialization](../../../src/platform/ARIES/aries_probe.c#L67-L75) · [Only foreground sampling site](../../../src/main/fc/tasks.c#L174-L185) · [Reported stack use and canary](../../../src/platform/ARIES/aries_probe.c#L284-L324) · [Heartbeat encoding](../../../src/platform/ARIES/aries_probe.c#L163-L184) · [Separate freeze sample](../../../src/platform/ARIES/aries_probe.c#L50-L64)

This affects stack headroom estimates made from the probe. The shared `STACKCHECK` task reads the memory watermark and therefore has different coverage. Both results can appear healthy while the live interrupt margin is smaller than the probe suggests. The specific runtime peak remains unmeasured. [Shared stack scan](../../../src/main/drivers/stack_check.c#L68-L99)

### RT7-03 · Medium · Shared stack checker · Every check rescans the unchanged watermark from the bottom of the stack

The shared checker resets its cursor to `stackLowMem` and scans one byte at a time until the first changed byte. It repeats that uninterrupted scan on every scheduled check even if the low-water mark has not changed. The archived loop at `0x00206f34` through `0x00206f90` executes five instructions per untouched byte, including one load. With 4,096 untouched bytes, the traversal alone executes 20,480 instructions. A 125 µs gyro interval at 100 MHz contains 12,500 core cycles. That scan cannot fit in one interval at one instruction per cycle, even before accounting for task overhead or interrupts. The bounds depend on the actual watermark and configuration. [Byte-wise scan](../../../src/main/drivers/stack_check.c#L68-L90) · [Stack-check rate and priority](../../../src/main/fc/tasks.c#L450-L465) · [100 MHz system clock](../../../src/platform/ARIES/system.c#L39) · [Configured gyro sample rate](../../../src/main/drivers/accgyro/gyro_sync.c#L98-L107)

The scheduler uses the estimated scan runtime before admitting the task, and its age handling reduces the estimate after repeated deferral. When the measured scan is larger than the available inter-gyro windows, the task can be deferred beyond the nominal 100 ms check period. If it is eventually admitted on a reduced estimate and the watermark is unchanged, the same long scan runs again and can delay the next gyro release. This is recurring work from the stack checker. The generic admission and deferral mechanisms were reported in Batches 1 and 2. The elapsed silicon scan time and observed dispatch frequency remain unmeasured. [Scheduler learns runtime](../../../src/main/scheduler/scheduler.c#L458-L472) · [Admission and aging](../../../src/main/scheduler/scheduler.c#L795-L817) · [Age-based estimate reduction](../../../src/main/scheduler/scheduler.c#L850-L857) · [Earlier scheduler findings](01_INTERRUPTS_AND_TIMING.md) · [Contention findings](02_PROGRESS_AND_CONTENTION.md)

### RT7-04 · Medium · ARIES SPI0 · A persistent controller fault repeats polling and reset at the gyro sample rate

Each failed SPI0 byte waits for a fresh 1,000-iteration limit and then runs the read-drain and controller reset sequence. The polled engine releases chip select and sets `transferFailed`. The next scheduled gyro read clears the previous failure when it claims the bus and repeats the same wait and reset if the controller is still stuck. The accelerometer shares the same controller and also submits synchronous reads. There is no retained failure backoff or recovery cadence between these reads. The archived SPI0 `BUSY` loop has five instructions per iteration before the reset call, or approximately 5,000 instructions for that single wait. The source's 1,000-cycle comment describes a tighter limit than this emitted polling loop. [Wait and reset](../../../src/platform/ARIES/bus_spi_aries.c#L48-L49) · [Controller reset sequence](../../../src/platform/ARIES/bus_spi_aries.c#L76-L96) · [Wait branches](../../../src/platform/ARIES/bus_spi_aries.c#L189-L222) · [New SPI claim clears failure](../../../src/main/drivers/bus_spi.c#L499-L513) · [Polled failure path](../../../src/main/drivers/bus_spi.c#L623-L640) · [IMU sample submission](../../../src/main/drivers/accgyro/accgyro_mpu.c#L221-L243) · [Gyro sample submission](../../../src/main/drivers/accgyro/accgyro_mpu.c#L312-L331)

If a controller fault persists after successful IMU detection, the nominal 8 kHz gyro task can repeatedly spend a significant part of its release on a timeout and controller reset without acquiring a sample. The scheduler runs gyro sampling before the filter, PID, and receiver check. Host coverage demonstrates individual timeout recovery, and the ELF establishes the work per polling loop. The timing and recurrence of a persistent fault remain unmeasured on hardware. [Gyro task and rate](../../../src/main/fc/tasks.c#L647-L657) · [Real-time dispatch order](../../../src/main/scheduler/scheduler.c#L592-L605) · [Existing repeated timeout and recovery case](../../../src/test/unit/aries_spi_hw_unittest.cc#L900-L936)

### RT7-05 · High · Shared gyro processing · The gyro averaging path counts a failed read as another sample

The SPI read returns `false` on transfer failure, and `gyroUpdateSensor()` returns before updating its axes. `gyroUpdate()` still treats that sensor as an active contributor whenever calibration is complete. It aggregates the sensor's previous axes, increments `sampleCount` in the averaging path or advances the downsampling filter, and `taskGyroSample()` advances the PID/filter cadence. A persistent fault can repeatedly feed the previous angular rate into control processing, while a transient fault can overweight the previous sample in the averaging window. This is downstream of the SPI0 recovery behavior in RT7-04 and applies to shared gyro callers with a failed read. [Checked gyro read](../../../src/main/drivers/accgyro/accgyro_mpu.c#L312-L335) · [Failed sensor read](../../../src/main/sensors/gyro.c#L394-L402) · [Fusion and downsampling](../../../src/main/sensors/gyro.c#L424-L459) · [Average consumer](../../../src/main/sensors/gyro_filter_impl.c#L34-L44) · [PID and filter cadence](../../../src/main/fc/core.c#L1600-L1625)

An isolated host run using the production `gyroUpdate()` accepted a successful read followed by a forced `false` result. The failed invocation advanced `sampleCount` from one to two and doubled the sum with the previous sample. The check reproduces the shared averaging behavior. It does not measure the downstream flight response. [Existing virtual gyro fixture](../../../src/test/unit/sensor_gyro_unittest.cc#L116-L152)

## 3. Verification and boundaries

- **False sharing.** No cache-line false sharing was identified in the audited ARIESV3 paths. Foreground and handlers share a single CPU, and the audited peripheral paths have no active DMA handoff. UART producer and consumer indices can interfere through timing and shared-state logic, as recorded in Batch 3. They do not have separate CPU cache owners. [Single-core firmware context](../../../src/platform/ARIES/system.c#L21-L29) · [UART ring findings](03_SHARED_STATE_AND_ATOMICITY.md) · [DMA path review](05_GPIO_BUS_AND_DMA.md#3-verification-and-audit-boundaries)
- **Stack evidence.** The archived ELF confirms the 8 KiB reservation, proportional scan cost, and the concrete 304-byte interrupt chain. This is a frame calculation for one compiled path. Maximum total stack consumption across startup, CLI, telemetry, flight tasks, and interrupts remains unmeasured.
- **Tests.** Thirteen existing host suites passed, totaling **150 tests**. Four targeted archived ELF invariant checks passed. The separate temporary gyro check reproduced the failed-sample behavior. The audit updated documentation and did not produce a new firmware build or silicon capture.

```sh
make -C src/test -j4 test_aries_startup_unittest test_aries_silicon_runtime_edge_unittest \
    test_aries_target_config_unittest test_aries_m10_gps_probe_unittest \
    test_aries_scheduler_integration_unittest test_scheduler_unittest \
    test_aries_phase6_i2c_sensors_unittest test_aries_uart_hw_unittest \
    test_aries_m10_gps_startup_unittest test_aries_m10_gps_bench_unittest
make -C src/test -j4 test_aries_spi_hw_unittest test_aries_imu_pipeline_integration_unittest
make -C src/test test_sensor_gyro_unittest
cmp obj/main/betaflight_ARIESV3.elf tempfiles/phase_10/combined_fixed.elf
riscv32-esp-elf-nm -n obj/main/betaflight_ARIESV3.elf
riscv32-esp-elf-objdump -d obj/main/betaflight_ARIESV3.elf
```

## 4. Hardware dependency and design assessment

| Finding | Dependency | Score | Rationale |
| --- | --- | --- | --- |
| RT7-01 | ARIES stack and interrupt integration | 4/10 | The linker and watermark make headroom observable. The configured warning margin is smaller than the verified interrupt path. |
| RT7-02 | ARIES diagnostic probe | 4/10 | Sampling `sp` is inexpensive. The sampling site does not observe deeper task or ISR frames. |
| RT7-03 | Shared stack checker and scheduler | 4/10 | Scanning the watermark provides a history of touched bytes. Repeating the full unchanged prefix can exceed the gyro scheduling window. |
| RT7-04 | ARIES polled SPI0 recovery | 4/10 | Individual waits terminate and release the bus. Each scheduled read can repeat recovery immediately during a persistent fault. |
| RT7-05 | Shared gyro processing | 4/10 | The driver reports read failure. The caller still feeds the old sample into the next processing step. |
