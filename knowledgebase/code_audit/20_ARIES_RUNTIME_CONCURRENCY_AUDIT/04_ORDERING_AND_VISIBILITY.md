# Batch 4 · Ordering and visibility

## 1. Scope and baseline

Static audit of ARIESV3 on `optimization/m10-gps-betaflight-test` at `2f1c0919d`, including the receiver portability comments. This batch covers ISR-to-foreground visibility, compiler reordering, and cases where the software advances before the peripheral or protocol has finished the previous operation. I reviewed the archived December 18 combined ELF alongside current source. The ELF and binary in `obj/main/` matched the staged `combined_fixed` files, and the binary checksum matched the recorded build. This is evidence of emitted instruction order for that artifact. It is separate from a fresh build or hardware timing measurement. [Recorded build](../../../logs/dev/phase_10_ina219_shared_i2c0.md#L42)

## 2. Findings

### RT4-01 · Medium · Shared scheduler · Gyro ISR timing fields have no coherent snapshot

The MPU EXTI callback updates `gyroSyncEXTI`, `gyroLastEXTI`, and `detectedEXTI`. The structure declares them as ordinary fields. Foreground gyro synchronization examines the interrupt count for rate adjustment, reads the timestamp for skew, then uses the count again for phase adjustment. There is no snapshot or interrupt exclusion spanning those reads. An EXTI event between them can cause the scheduler to use a newer timestamp with an older interrupt count. A read of the async count at each source use is also absent from the archived compiler output. The optimizer loaded the count into `s6` at `0x00204268` and reused it for both threshold comparisons, including the later branch at `0x00204320` after the skew calculation. [ISR writer](../../../src/main/drivers/accgyro/accgyro_mpu.c#L139-L157) · [Field declarations](../../../src/main/drivers/accgyro/accgyro.h#L125-L132) · [Rate and skew reads](../../../src/main/scheduler/scheduler.c#L654-L682) · [Phase adjustment](../../../src/main/scheduler/scheduler.c#L707-L715)

This affects gyro phase-lock decisions when the EXTI path is active. For example, an event that crosses the lock threshold while foreground code is evaluating skew can be reflected in the timestamp without triggering the corresponding adjustment on that pass. Magnitude and frequency of the resulting timing variation remain unmeasured. This finding concerns how the scheduler pairs a count and timestamp. RT3-04 covers arithmetic when the count wraps. [Prior wrap finding](03_SHARED_STATE_AND_ATOMICITY.md#rt3-04--high-after-sustained-gyro-exti-operation--shared-scheduler--event-counter-wrap-can-produce-a-zero-gyro-period)

### RT4-02 · Medium · CRSF · Timeout handling can overwrite a newly received link-statistics sample

The serial receive callback records a link-statistics timestamp and updates RSSI and other enabled link metrics. Foreground `crsfCheckRssi()` reads that timestamp, decides it has expired, then publishes zeros or minimum values. If fresh statistics arrive after the timeout decision but before those stores, the timeout path resumes and can overwrite the ISR's newer values while leaving its newer timestamp intact. That yields an apparently recent sample with stale fallback metrics until another statistics frame is applied. The timestamp is also an ordinary ISR-shared field. Even a fresh load at the timeout check leaves the check and subsequent stores interruptible. The effect is on reported link metrics, which follow a separate path from CRSF stick-frame acceptance and RX failsafe. [ISR dispatch](../../../src/main/rx/crsf.c#L460-L470) · [Statistics publication](../../../src/main/rx/crsf.c#L237-L268) · [Foreground timeout writes](../../../src/main/rx/crsf.c#L319-L339) · [Foreground caller](../../../src/main/rx/crsf.c#L518-L525) · [RSSI storage](../../../src/main/rx/rx.c#L1118-L1139)

### RT4-03 · Medium on M10 builds using UBX baud detection · An old response can be attributed to a new UART rate

`gpsUpdate()` takes an RX byte count and can stop consuming the ring at its CPU budget. In the same task invocation, the UBX detection state can advance to a new baud rate. ARIES reconfiguration drains the hardware receive register but preserves the software RX ring when RX remains enabled. The UBX parser retains its partial-frame state across the rate change as well. A late `MON-VER` reply received at the previous rate can therefore be decoded from buffered bytes after the switch. Its `platformVersion` update satisfies the detection branch at the new rate, before that branch issues a new `MON-VER` poll. Firmware can proceed with the wrong rate as its detected link state. [Budgeted UART receive](../../../src/main/io/gps.c#L1537-L1569) · [Detection and version poll](../../../src/main/io/gps.c#L1044-L1088) · [Baud advance](../../../src/main/io/gps.c#L1090-L1110) · [Rate setter](../../../src/main/io/gps.c#L421-L427) · [ARIES reconfiguration](../../../src/platform/ARIES/serial_uart_aries.c#L243-L251) · [RX retained on reconfiguration](../../../src/platform/ARIES/serial_uart_aries.c#L272-L296) · [Parser state](../../../src/main/io/gps.c#L2425) · [Version update](../../../src/main/io/gps.c#L2716-L2732)

The fixed-baud, receive-only M10 profile with automatic configuration off skips this baud-detection path at boot and after signal loss. The finding concerns a profile or configuration that enters the sweep. It does not identify the cause of the previously recorded fixed-baud UART2 dropouts. [M10 startup bypass](../../../src/main/io/gps.c#L497-L505) · [M10 recovery bypass](../../../src/main/io/gps.c#L1649-L1661) · [Existing fixed-baud test](../../../src/test/unit/aries_m10_gps_startup_unittest.cc#L86-L114)

### RT4-04 · Medium · ARIES I²C · Error recovery releases software ownership before STOP is acknowledged

`ariesI2cAbort()` clears TX and issues STOP, then immediately publishes the error and sets `busy = false`. A following `i2cReadBuffer()` may then be admitted and issue START as soon as TX FIFO empty is observed, without requiring `STPS` from the prior STOP. The INA219 shared-bus retry provides a direct path in a single foreground call. `i2cBusy()` can abort a timed-out sibling, report idle, and be followed immediately by the INA219 read submission. The register-write helper fences CPU I/O accesses. That orders the STOP command write but does not wait for the controller to report STOP progress. Normal completion checks `STPS`, and the VEGA BSP also polls that status after issuing STOP. [Abort and busy publication](../../../src/platform/ARIES/bus_i2c_aries.c#L133-L167) · [New START gate](../../../src/platform/ARIES/bus_i2c_aries.c#L187-L198) · [Normal STOP gate](../../../src/platform/ARIES/bus_i2c_aries.c#L313-L330) · [Polling contract](../../../src/platform/ARIES/bus_i2c_aries.c#L615-L630) · [INA219 handoff](../../../src/platform/ARIES/ina219_aries.c#L83-L104) · [Fenced MMIO write](../../../src/platform/ARIES/include/platform/bsp_thejas32.h#L266-L270) · [VEGA SDK STOP check](../../../lib/vega-sdk/vega-sdk/bsp/drivers/i2c/i2c.c#L147-L162)

The source establishes premature software release when `STPS` has not arrived. Whether the controller queues, ignores, or otherwise mishandles the subsequent START in that state remains a silicon question. The ordinary STOP path in the host simulator sets `STPS` as part of the register-write hook, which can hide the handoff window. [Host STOP hook](../../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L182-L203)

## 3. Verification and overlap with prior batches

- **CRSF mailbox compiler order.** Batch 8 already counts the race between CRSF frame publication and decode. In the archived ELF, `crsfFrameStatus` loads the frame type at `0x0020984c` before clearing `crsfFrameDone` at `0x00209850`, despite the opposite order in C. Payload reads follow. If the IRQ publishes a newer frame between those instructions, the foreground can erase its ready flag while retaining the previous type. This is additional evidence for RX8-02. The producer in this ELF still calls `memcpy` before storing the ready flag. [Batch 8 mailbox finding](08_RECEIVER_LATENCY_AND_FAILSAFE.md#rx8-02--high--the-crsf-isr-can-overwrite-a-frame-while-foreground-code-decodes-it) · [Source producer and flag](../../../src/main/rx/crsf.c#L423-L431) · [Source consumer](../../../src/main/rx/crsf.c#L518-L532)
- **H19 and UART ordering.** The existing ARIES H19 interrupt-mask paths put a fence before restoring `INTR_EN`. The UART software ring publishes TX payload before its producer index on ARIES. The separate UART capacity races in Batch 3 remain possible with volatile indices because they involve multiple observations. This batch claims no observed weak-memory reordering on hardware. [H19 release](../../../src/platform/ARIES/include/platform/platform.h#L106-L116) · [TX producer fence](../../../src/main/drivers/serial_uart.c#L492-L501) · [Batch 3 ring findings](03_SHARED_STATE_AND_ATOMICITY.md)
- **Host result.** Nine existing suites passed, totaling **139 tests**. The read-only ELF check corroborates compiler behavior for the archived image. The newly documented interleavings and hardware consequences remain unverified on silicon. No firmware or test code changed in this batch.

```sh
make -C src/test -j4 test_aries_rx_crsf_unittest test_rx_crsf_unittest \
    test_aries_scheduler_integration_unittest test_scheduler_unittest \
    test_aries_atomics_unittest test_aries_phase6_i2c_sensors_unittest \
    test_aries_m10_gps_startup_unittest test_aries_m10_gps_bench_unittest \
    test_aries_uart_hw_unittest
riscv32-esp-elf-objdump -d --disassemble=main obj/main/betaflight_ARIESV3.elf
riscv32-esp-elf-objdump -d --disassemble=crsfFrameStatus obj/main/betaflight_ARIESV3.elf
riscv32-esp-elf-objdump -d --disassemble=crsfDataReceive obj/main/betaflight_ARIESV3.elf
```

## 4. Ordering design assessment

| Design decision | Score | Rationale |
| --- | --- | --- |
| Read gyro count and timing separately from the ISR | 4/10 | The clock and count are available cheaply. The reader has no common observation boundary for them. |
| Clear CRSF link metrics after a foreground timeout check | 4/10 | It handles stale statistics, but the decision can outlive a fresh ISR publication. |
| Change the UART rate without closing out the previous UBX stream | 4/10 | It avoids a full port reopen, while old bytes and parser state can survive the rate transition. |
| Publish I²C abort immediately after ordering the STOP write | 4/10 | It returns an error promptly, while allowing another owner to submit before peripheral acknowledgment. |
