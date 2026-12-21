# Evaluation 29 — ARIES object-by-object link audit

## 1. Scope and method

The lean combined Configurator, MAVLink, holds, waypoint navigation and RTL comparison passes 185 firmware objects to the linker. The profile keeps CLI and Blackbox off, the current bench sensors and RC, and SPI3 recording. This pass will omit each object from a fresh link response file, retain the stock linker limits, and check load bytes, SRAM placement and missing references. The existing image is over budget. Any diagnostic ELF is for attribution only. Firmware and build sources remain untouched. [Driver audit](28_EVAL_ARIES_LINKED_HARDWARE_DRIVERS.md) · [Reference build](27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md)

## 2. Opportunity ledger

- Generic hardware drivers that contribute no linked output are candidates for exclusion from this profile's source list. A compile-time exclusion saves SRAM only if the linked image changes.
- A whole-object removal can pass symbol resolution while dropping a linker-registered parameter group or initializer. Compare layout and retained behavior before treating a smaller image as a valid replacement.
- Keep one-object measurements separate from a combined omission. Dropping several inputs can change LTO layout and symbol reachability.
- The startup object is an explicit dependency even when GNU ld emits a map and substitutes an entry address. Omitting it causes the linker to lose `_start` and garbage-collect the firmware. This is rejected as a missing entry point.

The reference also extracts 52 toolchain archive members beyond the 185 project objects. Allocated output rows attribute **14,560 B** to 25 `libm` members, **6,432 B** to 22 `libgcc` members, and **400 B** to five `libc` members. These members are selected by references. The way to remove an unwanted math member is to eliminate all of its callers while retaining numerical behavior, rather than excluding the archive member from resolution. [Math call-site audit](27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md#4-source-changes-to-evaluate-next)

The first dependency results confirm that neither battery-driver object can currently be removed outright. With the selected features, the ADC object supplies `adcGetValue`, `adcInit`, `adcIsChannelValid` and `ariesAdcUpdate`; INA219 supplies its initialization, update and sample paths. Hard-disabling an unused battery backend and its consumers is the route to the driver audit's measured saving. `cli/settings.o` is also a current dependency despite the disabled CLI, because MSP uses `lookupTables`. Separate that numeric validation dependency before removing the object. [Driver feature A/B](28_EVAL_ARIES_LINKED_HARDWARE_DRIVERS.md#2-initial-measurements) · [MSP catalog trace](27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md#3-measured-flag-experiments)

The first changed placements show that omitting the local `common/strtol.o` and `common/string_light.o` makes the image larger (`640 B` and `208 B`, respectively). The link can replace a local helper with a toolchain implementation. A successful link alone does not make an object a useful cut.

`fc/faults.o` is the first source-verified positive cut. Omitting it saves **208 B**, equal to its entire `systemFaultAction` symbol. That function is deliberately marked `used` for STM32 assembly fault handlers. The ARIES interrupt entry calls its separate `handle_trap` implementation, and the reference disassembly shows no external call into `systemFaultAction`. Any source-list change should be ARIES-specific and checked for retained `trap_entry`, `handle_trap` and motor shutdown. [Generic handler](../../src/main/fc/faults.c#L37) · [ARIES trap call](../../src/platform/ARIES/startup.S#L181)

LTO-aware `nm` reports 44 input objects without globally defined symbols. This is useful for triage, while image equality after omission provides stronger evidence because it also covers anonymous code, localized definitions, and linker-retained sections. Example feature objects with byte-identical omissions include `drivers/dma.o`, `drivers/usb_descriptor.o`, `flight/dyn_notch_filter.o`, and `rx/rc_stats.o`. The recorder, its task, mission execution, and the RC waypoint-capture object all produce unresolved live references when removed under the current flags.

Omitting `pg/rcdevice.o` saves **112 B**. `USE_RCDEVICE` is disabled on ARIES, but this file registers the RunCam Device parameter group unconditionally. The link loses its 28-byte registry entry, 40 bytes of runtime storage and 44 bytes of reset code. An ARIES-specific omission should be accompanied by a saved-configuration migration and serial configuration regression check because it removes a persisted parameter group. [Unconditional registration](../../src/main/pg/rcdevice.c#L28) · [ARIES exclusion](../../src/platform/ARIES/target/ARIESV3/target.h#L176)

`pg/serial_uart.o` saves **128 B**. It supplies UART TX/RX DMA option configuration, while this target's UART backend still provides all live device and resource paths. `pg/vcd.o` saves **96 B** by dropping video-system configuration when OSD is off. As with `pg/rcdevice.o`, these are persisted configuration removals and need saved-config and Configurator checks if implemented. [UART DMA options](../../src/main/pg/serial_uart.c#L40) · [Video-system group](../../src/main/pg/vcd.c#L40)

## 3. Reproduction and verification limits

The reference uses `ARIES_FLIGHT_MODE=BENCH_DUAL_USB`, `ARIES_INA219_VBAT=1`, `ARIES_M10_GPS_BENCH=1`, `ARIES_BENCH_CLI=0`, `ARIES_NAV=1`, `ARIES_PROBE_DEBUG=0`, `ARIES_DEV_LOGGING=0`, and the existing trim flags with one MSP port and five waypoint slots. The C compiler produced each object under the same flags. The linker command and response file came from this exact profile. The controlled comparison changes only which object paths are included in the response file. `--noinhibit-exec` preserves diagnostics and allows inspection after the normal cap rejects a candidate. The script continues to use the stock linker script, assertions, and normal section garbage collection. No diagnostic ELF is a firmware release.

Image comparisons use exact raw load bytes and matching addresses and sizes of `.text`, `.rodata`, `.pg_registry`, `.pg_resetdata`, `.data`, `.bss`, `.noinit`, and `.stack`. SRAM figures are `_end - 0x00202000`, including alignment. Missing entry and unresolved references are failures even when the linker emits diagnostics. Byte-identical omissions apply to these exact flags. A hardware slot, target selection, or future option can make one of the objects necessary.

## 4. Final results

| Outcome | Object count | Result |
| --- | ---: | --- |
| Same image and layout on omission | 56 | Removing all 56 together leaves load bytes, monitored section layout and the `265,904 B` footprint identical. Useful for build-list cleanup. |
| Less SRAM with a diagnostic link | 4 | `fc/faults.o` (`208 B`), `pg/serial_uart.o` (`128 B`), `pg/rcdevice.o` (`112 B`), and `pg/vcd.o` (`96 B`) individually. Some associated configuration should be migrated and verified with the installed Configurator. |
| Greater SRAM with a diagnostic link | 2 | `common/strtol.o` adds `640 B` when omitted, and `common/string_light.o` adds `208 B`. Keep the smaller local implementations. |
| Missing dependency | 123 | 122 omissions cause unresolved references. The startup omission loses `_start` and most of the program. |

Dropping the four positive candidates **together saves 480 B** and places the image at **265,424 B**, still **17,616 B over**. The 56 bit-identical omissions also leave that smaller candidate unchanged when applied together with the four positive cuts. The individual deltas add to `544 B`. Alignment and LTO reduce their observed combined effect by `64 B`.

The three parameter-group omissions shrink `.pg_registry` from `1,316 B` to `1,232 B`. Check saved settings migration and configuration round-trips before implementing the source-list cuts. The combined attribution artifact retains the ARIES trap entry, trap handler, PWM emergency stop, Configurator MSP, telemetry task and flight recorder. It uses the original `8,192 B` retained store and stack and disassembles to zero compressed instructions. The stock cap still rejects it. This was a link-only audit with no firmware, Makefile, or flash image changes.

Removing the four verified candidates is a small follow-up. The larger work is cutting functionality within required objects, for example preserving the numeric lookup bounds in MSP while removing the CLI text catalog from the CLI-off build. [Higher-value source opportunities](27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md#4-source-changes-to-evaluate-next)

## 5. Per-object results

Paths are relative to the target object directory. Positive numbers are bytes of SRAM saved on omission. Dependency examples are the first three unresolved references reported for the trial.

<details>
<summary>All 185 project object files</summary>

| Object | SRAM saved | Result |
| --- | ---: | --- |
| `ARIES/adc_aries.o` | — | Unresolved dependency (`adcGetValue`, `adcInit`, `adcIsChannelValid`) |
| `ARIES/bus_i2c_aries.o` | — | Unresolved dependency (`ariesI2cGetLastSeq`, `ariesI2cQuerySeq`, `ariesI2cRequestTurn`) |
| `ARIES/bus_spi_aries.o` | — | Unresolved dependency (`spiCalculateDivider`, `spiInitDevice`, `spiPinConfigure`) |
| `ARIES/exti_aries.o` | — | Unresolved dependency (`EXTIConfig`, `EXTIEnable`, `EXTIHandlerInit`) |
| `ARIES/ina219_aries.o` | — | Unresolved dependency (`ariesIna219GetSample`, `ariesIna219Init`, `ariesIna219Update`) |
| `ARIES/io_aries.o` | — | Unresolved dependency (`IOConfigGPIO`, `IOGetByTag`, `IOHi`) |
| `ARIES/pwm_motor_aries.o` | — | Unresolved dependency (`motorPwmDevInit`) |
| `ARIES/serial_uart_aries.o` | — | Unresolved dependency (`serialUART`, `uartPinConfigure`, `uartPollRx`) |
| `ARIES/spi3_flash_aries.o` | — | Unresolved dependency (`ariesSpi3FlashInit`, `ariesSpi3FlashTransfer`) |
| `ARIES/startup.o` | — | Missing `_start`. Diagnostic placement is invalid. |
| `ARIES/stub_drivers.o` | — | Unresolved dependency (`debugInit`, `dmaGetDataLength`, `timerInit`) |
| `ARIES/system.o` | — | Unresolved dependency (`SystemCoreClock`, `clockMicrosToCycles`, `delay`) |
| `build/build_config.o` | — | Unresolved dependency (`getMcuTypeName`) |
| `build/debug.o` | — | Unresolved dependency (`debug`, `debugMode`, `debugModeNames`) |
| `build/version.o` | — | Unresolved dependency (`buildDate`, `buildKey`, `buildTime`) |
| `cli/settings.o` | — | Unresolved dependency (`lookupTables`) |
| `common/bitarray.o` | — | Unresolved dependency (`bitArrayClr`, `bitArrayGet`, `bitArraySet`) |
| `common/crc.o` | — | Unresolved dependency (`crc16_ccitt_update`, `crc8_calc`, `crc8_update`) |
| `common/encoding.o` | 0 | Identical load bytes and section layout |
| `common/explog_approx.o` | 0 | Identical load bytes and section layout |
| `common/filter.o` | — | Unresolved dependency (`filterGetNotchQ`, `nullFilterApply`, `pt1FilterApply`) |
| `common/gps_conversion.o` | 0 | Identical load bytes and section layout |
| `common/maths.o` | — | Unresolved dependency (`acos_approx`, `applyDeadband`, `atan2_approx`) |
| `common/printf.o` | — | Unresolved dependency (`tfp_sprintf`) |
| `common/printf_serial.o` | 0 | Identical load bytes and section layout |
| `common/pwl.o` | 0 | Identical load bytes and section layout |
| `common/sensor_alignment.o` | — | Unresolved dependency (`buildAlignmentFromStandardAlignment`, `buildRotationMatrixFromAngles`) |
| `common/stopwatch.o` | 0 | Identical load bytes and section layout |
| `common/streambuf.o` | — | Unresolved dependency (`sbufBytesRemaining`, `sbufPtr`, `sbufReadData`) |
| `common/string_light.o` | -208 | Larger diagnostic link |
| `common/strtol.o` | -640 | Larger diagnostic link |
| `common/time.o` | 0 | Identical load bytes and section layout |
| `common/typeconversion.o` | — | Unresolved dependency (`a2i`, `i2a`, `li2a`) |
| `common/vector.o` | — | Unresolved dependency (`applyRotationMatrix`, `buildRotationMatrix`, `matrixVectorMul`) |
| `config/config.o` | — | Unresolved dependency (`changePidProfile`, `changePidProfileFromCellCount`, `currentPidProfile`) |
| `config/config_eeprom.o` | — | Unresolved dependency (`initEEPROM`, `isEEPROMStructureValid`, `isEEPROMVersionValid`) |
| `config/config_streamer.o` | — | Unresolved dependency (`config_streamer_finish`, `config_streamer_flush`, `config_streamer_init`) |
| `config/feature.o` | — | Unresolved dependency (`featureConfigReplace`, `featureConfig_System`, `featureDisableImmediate`) |
| `drivers/accgyro/accgyro_mpu.o` | — | Unresolved dependency (`mpuAccReadSPI`, `mpuDetect`, `mpuGyroInit`) |
| `drivers/accgyro/accgyro_spi_icm426xx.o` | — | Unresolved dependency (`icm426xxSpiAccDetect`, `icm426xxSpiDetect`, `icm426xxSpiGyroDetect`) |
| `drivers/accgyro/gyro_sync.o` | — | Unresolved dependency (`gyroSetSampleRate`) |
| `drivers/barometer/barometer_bmp388.o` | — | Unresolved dependency (`bmp388Detect`) |
| `drivers/buf_writer.o` | 0 | Identical load bytes and section layout |
| `drivers/bus.o` | — | Unresolved dependency (`busBusy`, `busDeviceRegister`, `busReadRegisterBuffer`) |
| `drivers/bus_i2c_busdev.o` | — | Unresolved dependency (`i2cBusBusy`, `i2cBusDeviceRegister`, `i2cBusReadRegisterBuffer`) |
| `drivers/bus_spi.o` | — | Unresolved dependency (`spiBusDeviceRegister`, `spiDevice`, `spiDeviceByInstance`) |
| `drivers/bus_spi_config.o` | — | Unresolved dependency (`spiPreinit`) |
| `drivers/compass/compass_ist8310.o` | — | Unresolved dependency (`ist8310Detect`) |
| `drivers/dma.o` | 0 | Identical load bytes and section layout |
| `drivers/dshot.o` | — | Unresolved dependency (`validateAndfixMotorOutputReordering`) |
| `drivers/io.o` | — | Unresolved dependency (`IOGetOwner`, `IOInit`, `IOIsFreeOrPreinit`) |
| `drivers/io_preinit.o` | — | Unresolved dependency (`ioPreinitByIO`, `ioPreinitByTag`) |
| `drivers/light_led.o` | — | Unresolved dependency (`ledInit`, `ledSet`, `ledToggle`) |
| `drivers/motor.o` | — | Unresolved dependency (`checkMotorProtocolEnabled`, `isMotorProtocolEnabled`, `motorConvertFromExternal`) |
| `drivers/pin_pull_up_down.o` | 0 | Identical load bytes and section layout |
| `drivers/pwm_output.o` | — | Unresolved dependency (`analogInitEndpoints`) |
| `drivers/resource.o` | 0 | Identical load bytes and section layout |
| `drivers/serial.o` | — | Unresolved dependency (`isSerialTransmitBufferEmpty`, `serialBeginWrite`, `serialEndWrite`) |
| `drivers/serial_impl.o` | 0 | Identical load bytes and section layout |
| `drivers/serial_pinconfig.o` | — | Unresolved dependency (`serialPinConfig_System`) |
| `drivers/serial_uart.o` | — | Unresolved dependency (`uart0RxBuffer`, `uart0TxBuffer`, `uart1RxBuffer`) |
| `drivers/stack_check.o` | — | Unresolved dependency (`stackCheckIsLow`, `taskStackCheck`) |
| `drivers/timer_common.o` | 0 | Identical load bytes and section layout |
| `drivers/usb_descriptor.o` | 0 | Identical load bytes and section layout |
| `drivers/vtx_common.o` | 0 | Identical load bytes and section layout |
| `fc/board_info.o` | 0 | Identical load bytes and section layout |
| `fc/controlrate_profile.o` | — | Unresolved dependency (`changeControlRateProfile`, `controlRateProfiles_SystemArray`, `currentControlRateProfile`) |
| `fc/core.o` | — | Unresolved dependency (`AccInflightCalibrationActive`, `AccInflightCalibrationMeasurementDone`, `AccInflightCalibrationSavetoEEProm`) |
| `fc/dispatch.o` | — | Unresolved dependency (`dispatchIsEnabled`, `dispatchProcess`) |
| `fc/faults.o` | +208 | Smaller diagnostic link |
| `fc/init.o` | — | Unresolved dependency (`initPhase1`, `initPhase2`, `initPhase3`) |
| `fc/rc.o` | — | Unresolved dependency (`getMaxRcDeflectionAbs`, `getMaxRcRate`, `getRcDeflection`) |
| `fc/rc_controls.o` | — | Unresolved dependency (`armingConfig_System`, `calculateThrottleStatus`, `clearWasLastDisarmUserRequested`) |
| `fc/rc_modes.o` | — | Unresolved dependency (`IS_RC_MODE_ACTIVE`, `analyzeModeActivationConditions`, `isAirmodeEnabled`) |
| `fc/runtime_config.o` | — | Unresolved dependency (`armingFlags`, `disableFlightMode`, `enableFlightMode`) |
| `fc/stats.o` | 0 | Identical load bytes and section layout |
| `fc/tasks.o` | — | Unresolved dependency (`getTask`, `taskUpdateRxMainInProgress`, `tasksInit`) |
| `flight/alt_hold_multirotor.o` | — | Unresolved dependency (`altHoldGetClimbRateCmS`, `altHoldInit`, `altHoldSetEmergencyDescent`) |
| `flight/aries_logger.o` | — | Unresolved dependency (`ariesLoggerEraseAllLogs`, `ariesLoggerFlushPendingClose`, `ariesLoggerIsBusy`) |
| `flight/aries_logger_task.o` | — | Unresolved dependency (`ariesLoggerTaskStep`) |
| `flight/autopilot_multirotor.o` | — | Unresolved dependency (`altitudeControl`, `autopilotAltitudeControlAvailable`, `autopilotAngle`) |
| `flight/dyn_notch_filter.o` | 0 | Identical load bytes and section layout |
| `flight/failsafe.o` | — | Unresolved dependency (`failsafeCheckDataFailurePeriod`, `failsafeConfig_System`, `failsafeInit`) |
| `flight/flight_plan_capture.o` | — | Unresolved dependency (`flightPlanCaptureUpdate`) |
| `flight/flight_plan_nav.o` | — | Unresolved dependency (`flightPlanNavClearStagedPlan`, `flightPlanNavDisengage`, `flightPlanNavEngage`) |
| `flight/gps_rescue_multirotor.o` | — | Unresolved dependency (`gpsRescueGetMaxAltitudeCm`, `gpsRescueInit`, `gpsRescueIsConfigured`) |
| `flight/imu.o` | — | Unresolved dependency (`attitude`, `canUseGPSHeading`, `getCosTiltAngle`) |
| `flight/mixer.o` | — | Unresolved dependency (`getMotorMixRange`, `mixTable`, `mixerGetRcThrottle`) |
| `flight/mixer_init.o` | — | Unresolved dependency (`getMotorCount`, `initEscEndpoints`, `isFixedWing`) |
| `flight/pid.o` | — | Unresolved dependency (`crashRecoveryModeActive`, `pidConfig_System`, `pidController`) |
| `flight/pid_init.o` | — | Unresolved dependency (`pidInit`, `pidInitConfig`, `pidInitFilters`) |
| `flight/pos_hold_multirotor.o` | — | Unresolved dependency (`isAutopilotInControl`, `posHoldInit`, `posHoldUpdateCheck`) |
| `flight/position.o` | — | Unresolved dependency (`getAltitudeAccelerationControl`, `getAltitudeCmControl`, `getAltitudeDerivativeControl`) |
| `flight/position_estimator.o` | — | Unresolved dependency (`positionEstimatorEnableXY`, `positionEstimatorGetAltitudeCm`, `positionEstimatorGetEstimate`) |
| `flight/position_filter.o` | — | Unresolved dependency (`kalmanInit`, `kalmanPredict`, `kalmanUpdateAcceleration`) |
| `flight/position_nav.o` | — | Unresolved dependency (`positionNavApproachSpeedMps`, `positionNavClearTarget`, `positionNavGetActiveCommand`) |
| `io/beeper.o` | — | Unresolved dependency (`beeper`, `beeperConfirmationBeeps`, `beeperSilence`) |
| `io/gps.o` | — | Unresolved dependency (`GPS_directionToHome`, `GPS_distance2d`, `GPS_distanceToHome`) |
| `io/serial.o` | — | Unresolved dependency (`baudRates`, `closeSerialPort`, `determinePortSharing`) |
| `io/serial_feature_map.o` | — | Unresolved dependency (`serialDefaultPortBaud`, `serialDropConflictingAssignments`, `serialResetFeatureAssignments`) |
| `io/serial_resource.o` | — | Unresolved dependency (`serialResourceIndex`, `serialType`) |
| `io/serial_usb_mux.o` | — | Unresolved dependency (`ariesUsbMuxPoll`, `ariesUsbMuxSetPhysicalPort`, `ariesUsbMuxView`) |
| `io/statusindicator.o` | — | Unresolved dependency (`warningLedDisable`, `warningLedFlash`, `warningLedUpdate`) |
| `main.o` | — | Unresolved dependency (`main`) |
| `msp/msp.o` | — | Unresolved dependency (`mspDescriptorAlloc`, `mspFcProcessCommand`, `mspFcProcessReply`) |
| `msp/msp_box.o` | — | Unresolved dependency (`findBoxByBoxId`, `findBoxByPermanentId`, `initActiveBoxIds`) |
| `msp/msp_build_info.o` | — | Unresolved dependency (`sbufWriteBuildInfoFlags`) |
| `msp/msp_serial.o` | — | Unresolved dependency (`mspSerialAllocatePorts`, `mspSerialInit`, `mspSerialIsConfiguratorActive`) |
| `pg/adc.o` | — | Unresolved dependency (`adcConfig_System`) |
| `pg/alt_hold_multirotor.o` | — | Unresolved dependency (`altHoldConfig_System`) |
| `pg/alt_hold_wing.o` | 0 | Identical load bytes and section layout |
| `pg/autopilot.o` | — | Unresolved dependency (`autopilotConfig_System`) |
| `pg/autopilot_wing.o` | 0 | Identical load bytes and section layout |
| `pg/beeper.o` | 0 | Identical load bytes and section layout |
| `pg/beeper_dev.o` | 0 | Identical load bytes and section layout |
| `pg/board.o` | 0 | Identical load bytes and section layout |
| `pg/bus_i2c.o` | — | Unresolved dependency (`i2cConfig_SystemArray`) |
| `pg/bus_quadspi.o` | 0 | Identical load bytes and section layout |
| `pg/bus_spi.o` | — | Unresolved dependency (`spiPinConfig_SystemArray`) |
| `pg/can.o` | 0 | Identical load bytes and section layout |
| `pg/dashboard.o` | 0 | Identical load bytes and section layout |
| `pg/displayport_profiles.o` | 0 | Identical load bytes and section layout |
| `pg/dronecan.o` | 0 | Identical load bytes and section layout |
| `pg/dronecan_dna.o` | 0 | Identical load bytes and section layout |
| `pg/dyn_notch.o` | 0 | Identical load bytes and section layout |
| `pg/flash.o` | 0 | Identical load bytes and section layout |
| `pg/flight_plan.o` | — | Unresolved dependency (`flightPlanConfig_System`) |
| `pg/gimbal.o` | 0 | Identical load bytes and section layout |
| `pg/gps.o` | — | Unresolved dependency (`gpsConfig_System`, `pgResetTemplate_gpsConfig`) |
| `pg/gps_lap_timer.o` | 0 | Identical load bytes and section layout |
| `pg/gps_rescue_multirotor.o` | — | Unresolved dependency (`gpsRescueConfig_System`) |
| `pg/gps_rescue_wing.o` | 0 | Identical load bytes and section layout |
| `pg/gyrodev.o` | — | Unresolved dependency (`gyroDeviceConfig_SystemArray`) |
| `pg/launch_wing.o` | 0 | Identical load bytes and section layout |
| `pg/max7456.o` | 0 | Identical load bytes and section layout |
| `pg/mco.o` | 0 | Identical load bytes and section layout |
| `pg/motor.o` | — | Unresolved dependency (`motorConfig_System`) |
| `pg/msp.o` | — | Unresolved dependency (`mspConfig_System`) |
| `pg/osd_nav_map.o` | 0 | Identical load bytes and section layout |
| `pg/pg.o` | — | Unresolved dependency (`pgLoad`, `pgReset`, `pgResetAll`) |
| `pg/pilot.o` | — | Unresolved dependency (`pilotConfig_System`) |
| `pg/pin_pull_up_down.o` | 0 | Identical load bytes and section layout |
| `pg/pinio.o` | 0 | Identical load bytes and section layout |
| `pg/piniobox.o` | 0 | Identical load bytes and section layout |
| `pg/pos_hold_multirotor.o` | — | Unresolved dependency (`posHoldConfig_System`) |
| `pg/pos_hold_wing.o` | 0 | Identical load bytes and section layout |
| `pg/rcdevice.o` | +112 | Smaller diagnostic link |
| `pg/rpm_filter.o` | 0 | Identical load bytes and section layout |
| `pg/rx.o` | — | Unresolved dependency (`rxConfig_System`) |
| `pg/rx_pwm.o` | 0 | Identical load bytes and section layout |
| `pg/rx_spi.o` | 0 | Identical load bytes and section layout |
| `pg/rx_spi_cc2500.o` | 0 | Identical load bytes and section layout |
| `pg/rx_spi_expresslrs.o` | 0 | Identical load bytes and section layout |
| `pg/scheduler.o` | — | Unresolved dependency (`schedulerConfig_System`) |
| `pg/sdcard.o` | 0 | Identical load bytes and section layout |
| `pg/sdio.o` | 0 | Identical load bytes and section layout |
| `pg/serial_uart.o` | +128 | Smaller diagnostic link |
| `pg/stats.o` | 0 | Identical load bytes and section layout |
| `pg/timerio.o` | 0 | Identical load bytes and section layout |
| `pg/timerup.o` | 0 | Identical load bytes and section layout |
| `pg/usb.o` | 0 | Identical load bytes and section layout |
| `pg/vcd.o` | +96 | Smaller diagnostic link |
| `pg/vtx_io.o` | 0 | Identical load bytes and section layout |
| `pg/vtx_table.o` | 0 | Identical load bytes and section layout |
| `rx/crsf.o` | — | Unresolved dependency (`crsfRxBind`, `crsfRxDeinit`, `crsfRxInit`) |
| `rx/rc_stats.o` | 0 | Identical load bytes and section layout |
| `rx/rx.o` | — | Unresolved dependency (`calculateRxChannelsAndUpdateFailsafe`, `getRssi`, `isRxReceivingSignal`) |
| `rx/rx_bind.o` | — | Unresolved dependency (`getRxBindSupported`, `startRxBind`) |
| `scheduler/scheduler.o` | — | Unresolved dependency (`getAverageSystemLoadPercent`, `getTaskDeltaTimeUs`, `rescheduleTask`) |
| `sensors/acceleration.o` | — | Unresolved dependency (`acc`, `accUpdate`) |
| `sensors/acceleration_init.o` | — | Unresolved dependency (`accHasBeenCalibrated`, `accInit`, `accInitFilters`) |
| `sensors/barometer.o` | — | Unresolved dependency (`baroInit`, `baroIsCalibrated`, `baroPreInit`) |
| `sensors/battery.o` | — | Unresolved dependency (`batteryConfig_System`, `batteryInit`, `batteryProfiles_SystemArray`) |
| `sensors/boardalignment.o` | — | Unresolved dependency (`alignSensorViaMatrix`, `alignSensorViaRotation`, `boardAlignment_System`) |
| `sensors/compass.o` | — | Unresolved dependency (`compassConfig_System`, `compassEnabledAndCalibrated`, `compassInit`) |
| `sensors/current.o` | — | Unresolved dependency (`currentMeterADCInit`, `currentMeterADCRead`, `currentMeterADCRefresh`) |
| `sensors/gyro.o` | — | Unresolved dependency (`activePidLoopDenom`, `gyro`, `gyroConfig_System`) |
| `sensors/gyro_init.o` | — | Unresolved dependency (`firstEnabledGyro`, `getGyroDetectedFlags`, `gyroActiveDev`) |
| `sensors/initialisation.o` | — | Unresolved dependency (`detectedGyros`, `detectedSensors`, `sensorsAutodetect`) |
| `sensors/sensors.o` | — | Unresolved dependency (`lookupTableAccHardware`, `lookupTableBaroHardware`, `lookupTableMagHardware`) |
| `sensors/voltage.o` | — | Unresolved dependency (`supportedVoltageMeterCount`, `voltageIsStable`, `voltageMeterADCInit`) |
| `telemetry/mavlink.o` | — | Unresolved dependency (`checkMAVLinkTelemetryState`, `handleMAVLinkTelemetry`, `initMAVLinkTelemetry`) |
| `telemetry/mavlink_log.o` | — | Unresolved dependency (`mavLogHandleMessage`, `mavLogInit`, `mavLogReset`) |
| `telemetry/mavlink_mission.o` | — | Unresolved dependency (`mavMissionHandleMessage`, `mavMissionInit`, `mavMissionUpdate`) |
| `telemetry/telemetry.o` | — | Unresolved dependency (`telemetryCheckRxPortShared`, `telemetryCheckState`, `telemetryConfig_System`) |

</details>
