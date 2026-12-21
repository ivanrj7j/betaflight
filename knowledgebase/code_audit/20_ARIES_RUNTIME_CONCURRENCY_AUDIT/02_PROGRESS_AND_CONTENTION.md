# Batch 2 · Progress and resource contention

## 1. Scope and baseline

Static audit of ARIESV3 on `optimization/m10-gps-betaflight-test` at `2f1c0919d`. The review traced cooperative task selection, UART transmission and CLI ownership, shared I²C0 admission, and MAVLink queue service. It considered deadlocks, livelocks, starvation, priority inversion, convoy effects, and busy waits. [Batch 1 timing baseline](01_INTERRUPTS_AND_TIMING.md) · [Shared I²C0 verification history](../../../logs/dev/phase_10_ina219_shared_i2c0.md)

## 2. Findings

### RT2-01 · High on M10 builds with CLI · GPS passthrough can wait on its own TX service

GPS passthrough enters a dedicated forwarding loop that takes over the foreground. The ARIES target enables GPS in the opt-in M10 profile, and `USE_GPS` alone includes the GPS CLI command and the shared forwarding loop. The loop reads a byte from one side, spins until the destination TX ring has space, and only then calls `serialWrite()`. If the ring becomes full, the per-write TX drain is unreachable and normal `TASK_MAIN` and `TASK_SERIAL` drains cannot run. The UART can finish bytes already in hardware while its software tail stays fixed. An RX interrupt on the *destination* UART can opportunistically drain its ring, but a quiet destination need not generate one. [Target GPS gate](../../../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) · [CLI entry](../../../src/main/cli/cli.c#L4453-L4463) · [GPS handoff](../../../src/main/io/gps.c#L3052-L3078) · [Forwarding loop](../../../src/main/io/serial.c#L727-L787)

A faster UART2 GPS stream can fill the quiet UART0 host TX ring if it supplies enough data to exceed the bridge's drain rate. At that point the forward loop also stops reading the reverse direction, so it cannot process its serial escape without TX first making progress. Incoming host bytes may incidentally release the wait through RX interrupt handling. This is a self-blocking progress dependency conditional on backpressure and the absence of such service. Existing GPS bench success establishes ordinary reception. The passthrough unit test hardcodes available TX space. [UART drain and disabled TX interrupt](../../../src/platform/ARIES/serial_uart_aries.c#L304-L342) · [RX opportunistic drain](../../../src/platform/ARIES/serial_uart_aries.c#L454-L464) · [Per-write drain](../../../src/main/drivers/serial_uart.c#L490-L510) · [Scheduled drains](../../../src/main/fc/tasks.c#L162-L165) · [Serial task drain](../../../src/main/fc/tasks.c#L205-L217) · [Host escape test and stub](../../../src/test/unit/io_serial_unittest.cc#L124) · [Escape assertion](../../../src/test/unit/io_serial_unittest.cc#L168-L178)

### RT2-02 · Medium · Serial drain waits can monopolize the cooperative foreground

`serialWriteBufBlocking()` spins when the transmit ring is full. `waitForSerialPortToFinishTransmitting()` polls TX and busy-waits for 1 ms between attempts on ARIES. Both depend on the ring making progress and have no elapsed-time or attempt limit. CLI output uses the first path. MSP post-processing and the optional MAVLink reboot path use the second. A full ring and a transmitter that never reports ready can therefore hold the foreground indefinitely. Ordinary backpressure can already delay unrelated tasks for as long as the foreground call waits. [Blocking write](../../../src/main/drivers/serial.c#L136-L155) · [TX completion wait](../../../src/main/io/serial.c#L703-L713) · [Busy wait implementation](../../../src/platform/ARIES/system.c#L216-L226) · [CLI writer](../../../src/main/cli/cli.c#L9068-L9081) · [MSP post-processing](../../../src/main/msp/msp_serial.c#L594-L597) · [MAVLink reboot](../../../src/main/telemetry/mavlink.c#L1032-L1046)

The blocking write explicitly asks the scheduler to ignore execution time when it hits backpressure. The measured wall time is still added to total execution time, but does not raise the task's runtime estimate or maximum used to evaluate its scheduling behavior. Repeat invocations can therefore be admitted using an estimate that excludes the earlier stalls. The existing ARIES host test changes the mocked transmitter from blocked to ready. A permanent hardware-ready failure was not observed in this audit. [Backpressure annotation](../../../src/main/drivers/serial.c#L140-L149) · [Scheduler estimate and accounting](../../../src/main/scheduler/scheduler.c#L434-L477) · [Backpressure test](../../../src/test/unit/aries_rx_crsf_unittest.cc#L1806)

### RT2-03 · Medium · A rejected task can hold up smaller runnable tasks

The first scheduler scan can select an oversized `TASK_SERIAL` regardless of fit. On every eighth pass, the same first-pass exception applies to other tasks. After selection, the scheduler recomputes remaining time and rejects the chosen task if it no longer fits. It does not reconsider the next eligible task during that pass. A task can therefore win selection, remain unexecuted, and defer tasks that would fit. For example, an aged serial task with dynamic priority 7 and a 160 µs estimate displaces a due `TASK_MAIN` with priority 5 and a 15 µs estimate in an 85 µs window. With a 5 µs guard, the final check rejects serial while main could have run. [Task setup](../../../src/main/fc/tasks.c#L450-L455) · [Priority values](../../../src/main/scheduler/scheduler.h#L70-L78) · [Defer mask](../../../src/main/scheduler/scheduler.h#L35-L47) · [Selection](../../../src/main/scheduler/scheduler.c#L768-L789) · [Final fit check](../../../src/main/scheduler/scheduler.c#L795-L815)

While the oversized task remains the winner, repeated passes can lose usable time before the next gyro deadline. The estimate can eventually shrink through age-based relaxation, after which the task may run in a slot that its actual duration exceeds. The report establishes the head-of-line deferral in source. Duration and recurrence depend on task load. [Age-based relaxation](../../../src/main/scheduler/scheduler.c#L850-L858)

### RT2-04 · Medium on the INA219 bench profile · Shared I²C0 has no fair handoff

The fix at the audited revision makes INA219 poll I²C0 before trying its due read. It can now retire a completed sibling transfer and claim the free bus during its own visit. When its poll still returns busy, the due request stays private to INA219. The driver only admits an immediate start on an idle controller and stores no waiting request or owner priority. If the compass makes the next poll that completes the transaction, it can start its next status read, data read, or trigger in that same visit. An order where INA219 always arrives before completion and the compass always performs the completing poll can therefore postpone INA219 repeatedly. [INA219 retry](../../../src/platform/ARIES/ina219_aries.c#L83-L104) · [I²C admission and polling](../../../src/platform/ARIES/bus_i2c_aries.c#L578-L629) · [Compass task](../../../src/main/sensors/compass.c#L596-L617) · [IST8310 rearm](../../../src/main/drivers/compass/compass_ist8310.c#L153-L197)

Each transaction has a timeout, but the time a due INA219 read spends waiting for admission has no guaranteed bound. After 250 ms without a valid sample, the INA219 path reports a stale reading and zero millivolts at its API. This is a residual scheduling risk, distinct from the original missing-poll fault. The combined bench pass for the existing fix still stands. The residual arrival order has not been observed on silicon. [Stale threshold and sample status](../../../src/platform/ARIES/ina219_aries.c#L107-L118) · [Threshold definition](../../../src/platform/ARIES/ina219_aries.c#L5-L9) · [Original fix and acceptance](../../../logs/dev/phase_10_ina219_shared_i2c0.md)

### RT2-05 · Medium on MAVLink profiles · Urgent replies wait behind bulk TX frames

MAVLink reserves queue space for urgent replies, but both traffic classes append to the same FIFO. The flush examines only the first frame and stops if the UART has too little room for that whole frame. A short command acknowledgement behind a queued log-data frame therefore waits even if the acknowledgement alone would fit. When the software FIFO remains nonempty after the flush, the telemetry handler returns before running the periodic scheduler, including heartbeat production. Log work is serviced before that check. Under sustained TX backpressure this can delay command replies and suppress heartbeat production while queue service continues. The optional dual-USB profile can also reduce the room visible to MAVLink by reserving UART0 space for MSP. [Queue admission and service](../../../src/main/telemetry/mavlink.c#L206-L256) · [ACK enqueue](../../../src/main/telemetry/mavlink.c#L409-L415) · [Log-data enqueue](../../../src/main/telemetry/mavlink_log.c#L357-L379) · [Conditional telemetry service](../../../src/main/telemetry/mavlink.c#L1736-L1779) · [Heartbeat schedule entry](../../../src/main/telemetry/mavlink.c#L1567) · [MSP reserve](../../../src/main/io/serial_usb_mux.c#L59-L66)

## 3. Verification and limits

Eight existing host suites passed, covering **140 tests**. The tests exercise the serial escape with available space, finite UART backpressure, scheduler task selection, modeled shared I²C0 progress, and both MAVLink paths. The findings use source traces and the two-task fit check above. No hardware measurements were made for this batch. The review established conditional self-blocking and starvation paths. A separate circular-lock deadlock or sustained livelock remains unverified.

```sh
make -C src/test -j4 test_io_serial_unittest test_aries_rx_crsf_unittest \
    test_scheduler_unittest test_aries_scheduler_integration_unittest \
    test_aries_ina219_battery_unittest test_aries_phase6_i2c_sensors_unittest \
    test_aries_phase8_mavlink_unittest test_aries_dual_usb_mavlink_unittest
```

## 4. Progress design assessment

| Design decision | Score | Source-level rationale |
| --- | --- | --- |
| Use polled TX during GPS passthrough | 2/10 | The forwarded write polls, but the full-buffer wait can prevent that write from running. |
| Poll TX in blocking serial helpers | 4/10 | Polling gets past transient backpressure. The waits have no independent bound and hold the cooperative foreground. |
| Rank background work before the final fit check | 4/10 | Aging increases access for deferred tasks, but the late rejection can discard a slot that fits another task. |
| Poll I²C0 before INA219 admission | 6/10 | A due client can retire its sibling's transfer. There is no reserved handoff for a client whose poll encounters an in-progress transfer. |
| Reserve MAVLink FIFO capacity for urgent replies | 5/10 | It protects admission capacity. FIFO order can still place bulk traffic ahead of control replies. |
