# Evaluation Node 21 · CRSF receiver restart

## 1. Executive summary and file traceability

The ER8's verified CRSF frames pass through the ARIES UART1 interrupt and the existing Betaflight receiver path. The host tests reproduce two restart defects in the CRSF provider. A queued RC frame survives a second `crsfRxInit()`, and an incomplete frame can be completed by its suffix after a second `crsfRxInit()`. The software handover tests also specify four cases for a new disarmed selection entry point, which is pending implementation. [CRSF source](../../src/main/rx/crsf.c#L659), [receiver tests](../../src/test/unit/aries_rx_crsf_unittest.cc), [test plan](../../logs/dev/phase_10_er8_betaflight_integration_unit_test_plan.md)

The physical captures establish the input format and UART1 settings. The CRSF restart failures were reproduced on the host. [Standalone bench](../../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture), [VEGA UART reference](../../lib/vega-sdk/vega-sdk/bsp/drivers/uart/uart.c), [STM32 UART reference](../../src/platform/STM32/serial_uart_ll.c), [ESP32 UART reference](../../src/platform/ESP32/serial_uart_esp32.c)

## 2. Decision and action scoring

| Decision or action | Score | Rationale |
| :--- | :--- | :--- |
| Reuse generic serial RX for the ER8 | 10/10 | Captured ER8 and independently generated CRSF frames reach the same configured mapping and validation path. |
| Test complete and partial frame restart separately | 10/10 | The tests isolate the queued-frame flag and write position with different wire sequences. The incomplete-frame test stays inside the inter-byte timeout. |
| Specify handover through existing provider callbacks | 9/10 | An eight-channel fixture exercises the same processing with a different input and count. The runtime handover entry point and hardware checks are pending. |

## 3. Deep-dive critique

### What went wrong

`crsfRxInit()` initializes the runtime callbacks and channel defaults. `crsfFrameDone` and the function-static `crsfFramePosition` retain values from the retired session. In the complete-frame case the first status read reports frame complete despite receiving zero new bytes. In the partial-frame case the old suffix finishes the retired frame. Both can expose stale controls during receiver reinitialization. [Frame assembly](../../src/main/rx/crsf.c#L360), [frame status](../../src/main/rx/crsf.c#L514)

### What could be improved

Reset protocol-session state as part of provider initialization. Coordinate the reset with quiescing UART1 and invalidating the shared receiver state. A disarmed change should validate ownership first, retain the arm guard through normal recovery, and allow an explicit retry after a failed open. [Implementation and bench guide](../../logs/dev/phase_10_er8_betaflight_integration_guide.md)

### What worked

The real UART1 receive handler and common mapping passed the replay of captured stick movements. The M10 UART0 harness validated MSP channel readback and interleaved GPS reads. The real failsafe harness checked the recovery guard with parsed CRSF input through the configured delay. [Host test plan](../../logs/dev/phase_10_er8_betaflight_integration_unit_test_plan.md#6-test-coverage-by-boundary)
