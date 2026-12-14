# Component functions

All 38 footprint references are covered below. Component values and footprints are cross-checked against the current schematic and PCB; functional descriptions are inferred from connectivity and have not been confirmed on assembled hardware. Connectors named after sensors are interfaces to external modules, not sensor ICs.

## Battery monitor

R3=100 kΩ and R4=20 kΩ scale the J13 input by 1/6, so a fully charged 4S pack at 16.8 V gives 2.8 V at the ADC node ideally and draws 140 µA through the divider. C1=100 nF with the divider's 16.67 kΩ Thevenin resistance gives about 1.67 ms time constant and a 95.5 Hz pole. D2 (BAT85) clamps toward LDO-3V3 but does not define a safe input range; it may inject current when the 3.3 V rail is off. Establish the permitted battery range and check MCU ADC injection limits before use.

| Reference | PCB value | Function and interaction |
|---|---|---|
| C1 | 100nF | 100 nF capacitor from the battery ADC node to ground. Forms a low-pass with R3 || R4 to suppress fast voltage noise; also affects settling time and ADC acquisition behavior. |
| C2 | 220 µF / 16V | Polarized 220 µF / 16 V bulk capacitor on SYS-5V. Buffers local supply disturbances with C3. Its 16 V rating applies to its own rail and does not specify allowable battery voltage at J13. |
| C3 | 100nF | 100 nF SYS-5V bypass capacitor. Provides a local high-frequency supply-current return complementary to C2. Ground-path inductance and actual placement still matter. |
| C4 | 100nF | 100 nF capacitor across LDO-3V3 and ground near the IMU interface. Supplements external-module decoupling; it does not replace the sensor manufacturer’s local bypass requirements. |
| C5 | 100nF | 100 nF capacitor across LDO-3V3 and ground near the I²C interface region. Supplements 3.3 V rail bypassing for attached modules. |
| D1 | 1N5819 | 1N5819 series Schottky diode, anode at J12 input and cathode at SYS-5V. Provides a directional input path and reverse-polarity blocking in this branch, with a load-dependent voltage drop. It is not regulation, a fuse, or complete multi-source power isolation. |
| D2 | BAT85 | BAT85 DO-35 Schottky upper clamp diode, anode at the battery ADC node and cathode at LDO-3V3. Can conduct into the 3.3 V rail during overvoltage or with that rail off. It is not a precision 3.3 V clamp; verify leakage, injection limits, and off-state behavior against the selected BAT85 manufacturer. |
| D3 | LED | 3 mm LED from the R6 output to ground. Indicates SYS-5V presence. LED color/forward voltage is not specified and must be selected before calculating exact current. |
| D4 | 1N4148 | 1N4148 diode across J16: cathode at SYS-5V, anode at the switched collector. Provides a flyback-current path if the external load is inductive. Verify current and energy suitability for the actual load. |
| H1 | Mechanical_MountingHole | 3.2 mm NPTH M3 mounting hole for mechanical fixing. No electrical net. Use nylon M3 standoffs/screws, especially near J15; check underside clearance and mating-header alignment. |
| H2 | Mechanical_MountingHole | 3.2 mm NPTH M3 mounting hole for mechanical fixing. No electrical net. Use nylon M3 hardware; check underside clearance and mating-header alignment. |
| H3 | Mechanical_MountingHole | 3.2 mm NPTH M3 mounting hole for mechanical fixing. No electrical net. Use nylon M3 hardware; check underside clearance and mating-header alignment. |
| H4 | Mechanical_MountingHole | 3.2 mm NPTH M3 mounting hole for mechanical fixing. No electrical net. Use nylon M3 hardware; check underside clearance and mating-header alignment. |
| J1 | SSQ-108-03-T-D | 16-position host interface carrying UART2, GPIO and other named MCU signals. Routes receiver UART and buzzer/IMU-interrupt GPIO to the host; unused pads are retained from the template. |
| J2 | SSQ-110-03-T-D | 20-position host interface carrying SPI1, I²C0, arming GPIO, ground and analog signals. Connects J5, J6/J15 and J14 to the host. Net labels require checking against the exact host revision. |
| J3 | SSQ-108-03-T-D | 16-position host interface carrying the four ESC signals and power rails. SYS-5V uses pad 10, LDO-3V3 pad 8 and ground pads 12/14. Supplies the shield from the host 3.3 V rail; no regulator exists on this shield. |
| J4 | SSQ-106-03-T-D | 12-position host interface including the battery ADC input at pad 2. Other analog/GPIO pads remain available but their presence does not mean firmware support. |
| J5 | IMU_ICM42688P | Seven-pin socket for an external ICM-42688-P IMU breakout: 3.3 V, ground, SPI clock, MCU data-out, MCU data-in, chip-select and interrupt. The sensor IC itself is absent from the PCB; module pin order and 3.3 V compatibility must be verified. Intended to provide acceleration and angular velocity for attitude estimation. |
| J6 | BARO_BMP388 | Four-pin socket for an external BMP388 pressure-sensor breakout: 3.3 V, ground, SDA and SCL. Intended for pressure-based altitude estimation. The BMP388 IC is not populated on this PCB; verify breakout voltage, address configuration and its pull-ups. |
| J7 | ESC_M1 | Motor 1 ESC signal connector: pad 1 P3_8/PWM0-A1, pad 2 intentionally unused, pad 3 ground. Sends only a logic command; no motor-power path or ESC power stage is present. |
| J8 | ESC_M2 | Motor 2 ESC signal connector: pad 1 P3_9/PWM0-B1, pad 2 unused, pad 3 ground. Shares PWM submodule 1 with J7 according to the labels; independent-channel configuration needs validation. |
| J9 | ESC_M3 | Motor 3 ESC signal connector: pad 1 P3_10/PWM0-A2, pad 2 unused, pad 3 ground. Intended for an external ESC logic input. |
| J10 | ESC_M4 | Motor 4 ESC signal connector: pad 1 P3_11/PWM0-B2, pad 2 unused, pad 3 ground. Shares PWM submodule 2 with J9 according to the labels. Motor numbering is not proof of physical Quad-X position or rotation direction. |
| J11 | RX_ELRS | ELRS receiver connector: SYS-5V, ground, MCU RX and MCU TX. Receiver TX must connect to pad 3 (MCU RX), receiver RX to pad 4. Verify receiver supply and UART logic levels. This is a separate intended UART2 interface from the firmware HIL UART0 transport. |
| J12 | PWR_UBEC_5V | External regulated 5 V UBEC input. Pad 1 feeds D1 anode; pad 2 is ground. The UBEC is external, not implemented on this shield. This connector is not a direct battery input. |
| J13 | VBAT_SENSE | Battery-voltage measurement input: pad 1 feeds R3, pad 2 ground. Carries the sense signal into the divider, not propulsion current. The 4S example above is a calculation, not a defined operating range. |
| J14 | ARM_SWITCH | Arming-request switch connector. Closing an external switch connects 3.3 V to P3_15; R5 pulls the input low when open. This does not physically inhibit ESC outputs or satisfy the firmware requirement for an independent hardware interlock. |
| J15 | I2C_AUX | General I²C expansion connector with the same 3.3 V, ground, SDA and SCL nets as J6. Shares R1/R2 and bus bandwidth; additional devices must have compatible voltage, distinct addresses and suitable total pull-up resistance. |
| J16 | BUZZER_5V | Two-pin switched-load connector: SYS-5V and Q1 collector. Inferred intended use is a buzzer or other small load. No buzzer element is present; load voltage/current and whether it needs a tone waveform remain unspecified. |
| Q1 | PN2222A | PN2222A NPN low-side switch in `TO-92_Inline`: PCB pad 1 ground/emitter, pad 2 base, pad 3 collector/J16 return. Its 1.27 mm pad pitch calls for careful hand-soldering. R7 controls base drive, R8 defaults it off and D4 clamps inductive flyback. Confirm the exact manufacturer’s lead order against the footprint before assembly. |
| R1 | 4.7k | 4.7 kΩ SDA pull-up to LDO-3V3. Establishes the I²C high level for J6 and J15. Parallel pull-ups on breakout boards change the effective resistance. |
| R2 | 4.7k | 4.7 kΩ SCL pull-up to LDO-3V3. Works with bus capacitance to determine rise time. Verify both pull-ups against the chosen clock rate and module wiring. |
| R3 | 100k | 100 kΩ upper battery-divider resistor between J13 pad 1 and the ADC node. Limits current and works with R4 to reduce sensed battery voltage by a factor of six. |
| R4 | 20k | 20 kΩ lower divider resistor from the ADC node to ground. Establishes the nominal 1/6 ratio and contributes to the source resistance seen by C1 and the ADC. |
| R5 | 10k | 10 kΩ pull-down from the arming GPIO to ground. Keeps an open switch from leaving the request input floating; software debounce and startup handling are still required. |
| R6 | 1k | 1 kΩ series resistor from SYS-5V to D3 anode. Limits power-indicator LED current; nominal current is (VSYS − VF_LED)/1000. D3 is a power indication, not a firmware-controlled status LED. |
| R7 | 1k | 1 kΩ series base resistor from P2_4 GPIO to Q1 base. Limits GPIO/base current when switching the external J16 load. With an assumed 0.7 V base-emitter drop and 3.3 V GPIO, available drive is approximately 2.6 mA before R8 current; this is not a load-current rating. |
| R8 | 10k | 10 kΩ base-emitter pull-down on Q1. Discharges the base and biases the load switch off while its GPIO is high impedance. |
