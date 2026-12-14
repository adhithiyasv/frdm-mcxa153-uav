# Rev A shield bring-up

The Rev A fabrication package has been submitted, but the board has not been assembled or bench-tested. Record measurements and board revision as each check is done. Keep ESCs and propellers disconnected throughout bring-up.

## Before assembly

- [ ] Check the fabricated board against the [schematic](schematic.pdf), [BOM](BOM.csv), [Gerbers](gerber.zip), and [full pin map](PINOUT.md); confirm connector gender, pin-1 orientation, stack height, and mounting-hole clearance against the actual FRDM revision.
- [ ] Verify breakout pin order and 3.3 V tolerance for the external IMU at J5 and barometer at J6/J15. Check for additional I2C pull-ups and sensor address conflicts.
- [ ] Confirm D2 BAT85 manufacturer, package, polarity, leakage, and current ratings. Confirm Q1's exact manufacturer pin order, D1/D2/D4 polarity, and C2 polarity.
- [ ] Review the current [ERC](reports/erc.json) and [DRC](reports/drc_with_schematic.json) reports and check their warnings against the physical board; zero errors do not approve assembly.

## Unpowered checks

- [ ] Inspect soldering, component values/orientation, and clearance under the board. Use nonconductive M3 mounting hardware where the frame requires it.
- [ ] Check for shorts from SYS-5V and 3.3 V to ground; allow capacitors to charge while measuring resistance.
- [ ] Verify GND continuity at J2-14, J3-12/14, and J7–J10 pin 3. Verify J7–J10 pin 2 is NC and isolated from power and ground.
- [ ] Verify J13-1 routes through R3 to the ADC node, R4 returns that node to ground, C1 connects from the node to ground, and the node reaches J4-2.
- [ ] Check J12-1 through D1 to SYS-5V and confirm that the host's 3.3 V rail is the source for LDO-3V3.

## Power and sensor checks

- [ ] With the host, receivers, sensors, and ESCs disconnected, apply current-limited regulated 5 V to J12-1 (+) and J12-2 (GND). Record input current and the measured SYS-5V voltage after D1 under the actual load.
- [ ] Power down before connecting the FRDM board. Check its exact schematic/revision before using USB and UBEC together; the shield's series diode is not proof of USB isolation.
- [ ] Measure 3.3 V at J3-8 under load. Check the sensor modules' supply and logic compatibility.
- [ ] Confirm I2C addresses and pressure readings, then IMU identity, axis signs, sample timing, and stale-data behavior. Verify total bus pull-up resistance with all connected modules.
- [ ] Test J13 only with a current-limited source inside a separately established ADC-safe range. The divider ratio is 1:6; a fully charged 4S pack (16.8 V) would produce 2.8 V ideally. Validate ADC off-state injection and define the permitted battery range before connecting a pack.

## Firmware and actuator checks

- [ ] Verify P1_4/P1_5 and P3_31 mux assignments, plus P3_8–P3_11 FlexPWM channel ownership, for the exact MCU package. Account for the RGB visualizer's existing FlexPWM use.
- [ ] Verify receiver UART2 direction and signal levels at J11; keep the HIL transport on its separate LPUART0 connection.
- [ ] Confirm that J14 is only a GPIO arm request. Implement and independently test a physical actuator inhibit before hardware-mode control is considered.
- [ ] If actuator firmware is later added, scope each unloaded ESC signal through startup, arm, disarm, reset, and stale/failsafe conditions. Prove independent channel control before connecting ESC signal wires.
- [ ] Keep propulsion current between the battery and ESCs, outside the shield. Revisit the [hardware safety gate](../../docs/HARDWARE_SAFETY_GATE.md) before any powered actuator test.
