# Shield bring-up checklist

Use the schematic, [pin map](PINOUT.md) and exact component datasheets. Keep motors disconnected and propellers removed for every desk test. Do not enable `FC_MODE=HARDWARE` from the current repository: its independent actuator interlock and physical drivers have not been validated.

## Before assembly

- [ ] Match J1–J4 mating gender, pin-1 orientation, stack height, board clearance and mounting holes to the actual FRDM board. The BOM's female host sockets may not mate directly with the host's female sockets.
- [ ] Confirm the selected BAT85 manufacturer, leakage/current ratings, and DO-35 package against D2's ADC-clamp role before soldering.
- [ ] Confirm exact IMU and barometer breakout pin order and 3.3 V tolerance against J5/J6; check onboard I²C pull-ups.
- [ ] Run and record schematic ERC for the synced schematic. The retained ERC JSON is a Dec 12 historical CLI snapshot; J1–J4 schematic values and footprints now match the PCB/BOM.
- [ ] Check C2 polarity, D1/D2/D4 cathode bands, D3 polarity and the chosen Q1 manufacturer's TO-92 pin order.
- [ ] Use nylon M3 standoffs/screws at H1–H4; take particular care near J15. Hand-solder Q1's `TO-92_Inline` 1.27 mm pitch carefully to avoid bridges.

## Unpowered shield

- [ ] Inspect joints and polarity. Check SYS-5V–GND and 3.3 V–GND for shorts with a meter; allow for capacitor charging in resistance readings.
- [ ] Verify ground continuity at J2-14, J3-12/14 and each ESC connector's pin 3. Verify J7–J10 pin 2 stays isolated from power and ground.
- [ ] Confirm J13-1 reaches the divider upper resistor and J4-2 reaches its midpoint. Check R3/R4 values and relevant continuity against the schematic.

## Power and sensors

- [ ] With the host, receivers, sensors and ESCs disconnected, apply a current-limited regulated 5 V source to J12-1 (+) and J12-2 (GND). Observe current and D3, and **measure** SYS-5V after D1; its exact value depends on the selected diode and load.
- [ ] Disconnect power before attaching the host. Review the exact FRDM schematic/revision before applying UBEC and USB simultaneously: D1 alone does not prove USB isolation.
- [ ] Confirm the host's 3.3 V rail at J3-8 under the selected sensors' load. Do not supply raw LiPo to the host VIN or SYS-5V.
- [ ] Test I²C sensor identity and pressure readings, then SPI IMU identity, axis signs and data-ready timing. Confirm sampling units and stale-sensor handling.
- [ ] For J13 battery sensing, use a current-limited test source and confirm the expected `V_ADC = V_BAT/6`. Define the permitted battery range and ADC off-state behavior before connecting a pack.

## Actuator development

- [ ] Verify the P1_5 UART2 mux and P3_8–P3_11 FlexPWM A/B configurations with MCUXpresso Config Tools for the selected MCU package. Reconcile FlexPWM use with the existing RGB visualizer.
- [ ] Inspect unloaded output startup, disarm and failsafe states with suitable test equipment. Confirm each channel can be controlled independently before attaching ESC signal lines.
- [ ] Implement and verify an independent physical actuator inhibit. J14/R5 alone provide a GPIO arming request.
- [ ] Keep battery-to-ESC propulsion current outside the shield. Confirm actual ESC signal protocol and receiver logic levels before connection.
