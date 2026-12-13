# Bench validation plan

This plan describes future validation; none of the physical tests below are claimed as complete. Retain `FC_MODE=HARDWARE` blocking until all its conditions are satisfied. A separate sensor-only bench target can be designed without enabling propulsion.

## Stage 1: sensors and pin configuration

1. Identify exact IMU and barometer breakout models and their schematics. Confirm 3.3 V supply/logic, pin sequence, onboard pull-ups and IMU orientation. J5/J6 currently express desired interfaces rather than guaranteed module compatibility.
2. In MCUXpresso Config Tools select the actual MCU/package and board revision. Verify P1_5/LPUART2_TXD and P1_4/LPUART2_RXD; SPI on P2_12/P2_13/P2_16 with P2_6 chip select; P1_8/P1_9 I²C; P1_10 ADC; and GPIO choices P2_5, P2_4, P3_15. Save pin and peripheral configuration evidence. Net labels are not a substitute for this step.
3. Connect sensors to host headers using the [pin map](connector_pinout.md), with propulsion disconnected. For example J5-3/4/5/6 map to host J2-12/8/10/6, J5-7 to J1-10, J6 SDA/SCL to J2-18/20, 3.3 V to J3-8 and ground to J3-12/14. Check physical connector orientation before wiring.
4. Design `sensor_hal_hw.c` to satisfy `SENSOR_HAL_Acquire(sensor_sample_t *)`: bounded bus transactions, device identity checks, explicit sensor setup, calibration/compensation, timestamps, units matching existing consumers and a failure result on stale/invalid data. Read the existing HIL conversion and attitude-estimation code before choosing scale or axis conventions. Do not guess register constants or data-ready behavior.
5. Verify stationary acceleration magnitude, rotation sign/axis consistency, gyro bias, valid pressure/temperature compensation, sample cadence and recovery from disconnection. Pressure-derived relative altitude requires a reference and filtering; raw pressure does not directly produce reliable absolute altitude. Report through the actual available serial port; COM5 was the earlier bench port, not a universal setting.

## Stage 2: shield review and assembly preparation

The synced schematic, PCB, and BOM match across all 38 references; J1–J4 values and footprints are aligned, and D2 is BAT85 in a DO-35 footprint. KiCad 10 GUI DRC was verified on 2026-12-13 with 0 errors, 0 unconnected pads, and 0 footprint errors at 0.25 mm minimum clearance, plus the Q1-specific 0.20 mm rule. The flat Gerber package is prepared for prototype fabrication. Run and record schematic ERC, then independently review the exports and fabricator constraints. Acquire module-specific dimensional drawings. Validate fit, header alignment, nylon M3 standoffs at H1–H4 (especially near J15), and access to the host USB/debug connectors. Capture measured sensor results and retain clear design documentation.

## Stage 3: actuator bench validation, then mechanical integration

Verify P3_8–P3_11 in Config Tools and configure FlexPWM submodules 1/2 with independent A/B outputs. Review shared resources with the existing RGB visualizer. First measure unloaded signals with suitable test equipment: frequency, pulse widths, startup states, independent changes and disarm/failsafe behavior. Implement `actuator_hal_hw.c` only with the independent physical interlock required by `actuator_hal.h`, and validate that interlock independently of the normal control loop.

Keep propellers removed for all desk ESC tests. High-current battery-to-ESC paths remain off the shield. Use the external regulated 5 V UBEC; verify actual rail voltage after D1. Do not treat D1 as proof of USB back-feed protection. Confirm signal-level and protocol compatibility with the selected ESCs before applying commands. Buy/select the frame and propulsion hardware only after interface requirements are known; the earlier F450/3S suggestion is not validated against a measured thrust, mass or power budget here.

A flight or tethered-hover test is a later milestone requiring successful bench acceptance, correct motor order/direction, sensor orientation, mechanical checks and a suitable test procedure. No flight acceptance is established by this PCB review or the repository's HIL results.
