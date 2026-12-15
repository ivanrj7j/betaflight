# Evaluation Node 22 · Receiver processing without a gyro

## 1. Executive summary and traceability

The ARIES receiver-only trial exposed a missing scheduler path. The board reported no detected gyro and returned 1,145 identical `MSP_RC` replies with startup values. In the staged probe image, a clear `gyroEnabled` flag bypasses the only `rxFrameCheck()` call. The defect predates the ER8 integration. The proxy verified UART0 MSP traffic and left raw UART1 input for that run unverified. The separate standalone capture verified the ER8 protocol, wiring and stick movement. [Receiver-only handoff](../../logs/dev/phase_10_er8_receiver_only_scheduler_handoff.md), [standalone bench](../../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture)

## 2. Decision scoring

| Decision | Score | Rationale |
| :--- | :--- | :--- |
| Read actual MSP payloads and match the build ID | 10/10 | Checksum-valid frames and the staged ELF identify a scheduler blocker under the measured bench conditions. |
| Use separate decoder and MSP tests for this integration | 7/10 | They verify captured CRSF conversion and wire encoding, but bypass the scheduler and therefore miss receiver-only startup. |
| Add a bounded no-gyro RX dispatch path | 10/10 | Added `schedulerServiceRxAndFailsafe()` (`2 ms` `!gyroEnabled` cadence + periodic failsafe check) and verified both host regression (`4/4` `aries_rx_no_gyro_scheduler_unittest`, `13/13` `scheduler_unittest`) and `5m12.8s` physical silicon capture ([`com9_20261215_191402_proxy.log`](../../tempfiles/com9_20261215_191402_proxy.log): `76,557` CRSF frames / `76,399` consumed, `1,659` live `MSP_RC` replies, `u1Err=0`). |

## 3. Deep-dive critique

### What went wrong

`tasksInit()` enables the RX task regardless of sensor presence. `scheduler()` checks for new frames only in the gyro branch. The event-driven RX task has no data-ready signal in a gyro-less boot even if UART1 and the decoder have accepted a valid packet. An MSP channel count of 16 can appear without current controls. [Task initialization](../../src/main/fc/tasks.c#L634), [scheduler RX call](../../src/main/scheduler/scheduler.c#L583), [task readiness](../../src/main/rx/rx.c#L795)

### What could be improved

Test the captured bytes through the normal ISR, scheduler, channel processing and MSP route with the same sensor configuration used on the bench. Preserve the gyro-driven path and failsafe guard. Keep UART byte counts and valid-frame counts separate from UART error counters in any follow-up probe. [Regression and bench instructions](../../logs/dev/phase_10_er8_receiver_only_scheduler_handoff.md#instructions-for-the-junior-agent)

### What worked

The standalone logger established a physical signal baseline independent of the flight scheduler. The full-image proxy established that the Receiver tab polled continuously and accurately reflected the static data returned by the firmware. Comparing these paths located the publication blocker without changing the receiver wiring or guessing a new baud rate. [Standalone capture](../../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture), [first RC reply](../../tempfiles/com9_20261215_183707_proxy.log#L3372)

## 4. Physical Verification Update & Bench Gyro-State Disclosure

- **Capture Verified (`com9_20261215_191402_proxy.log`, Build `Dec 15 2026 19:09:11`, `ARV3`)**: Over `5m12.8s` post-reboot (`ms=2012..314811`), `[RX1]` climbed cleanly from `rx=8906 crsf=335 task=336` to **`rx=2034036 crsf=76557 task=76399`** (`u1Err=0`, `0` `[BAD CRC]`/`[T2FRZ]`/`[TRAP]`). All **`1,659` `MSP_RC` replies** streamed live stick ranges (`CH1..CH4`: `989..2012 us`) and AUX switches (`CH5..CH8`: `1000..2000 us`) across all `16` channels.
- **Note for Future Agents (Gyro Disabled / Absent in This Bench Context)**: This physical capture intentionally ran with **no active gyro / gyro disabled on the bench (`sensors = 0x0000`, `cycleTime = 0`, `ARMING_DISABLED_NO_GYRO` set across all `1,355` `MSP_STATUS`/`MSP_STATUS_EX` replies)** to exercise the no-gyro scheduler path (`!gyroEnabled`). Hardware drivers and `target.h` still retain `USE_GYRO` and `1 kHz` PID scheduling (`if (gyroEnabled)`) when an IMU is attached; full IMU-attached `1 kHz` soak, TX-off RX-loss failsafe, and outdoor M10 GNSS coexistence remain separate physical follow-ups. [Phase verification log](../../logs/dev/phase_10_er8_betaflight_integration.md#8-physical-hardware-verification-com9_20261215_191402_proxylog--gyro-disabled-bench-disclosure)
