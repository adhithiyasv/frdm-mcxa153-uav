# FRDM-MCXA153 Rev A shield

Two-layer, 1.6 mm expansion PCB for the FRDM-MCXA153: 38 footprints, 197 track segments, and 5 vias. The prototype fabrication package has been submitted. The board is not assembled and has no regulator, propulsion-power distribution, or independent PWM inhibit.

## Interfaces

| Connector | Purpose and routed interface |
|---|---|
| J5 | External ICM-42688-P breakout; SPI1 intent, 3.3 V, ground, clock/data, chip select, and interrupt. See [PINOUT.md](PINOUT.md) for FRDM header pads. |
| J6, J15 | External BMP388 and auxiliary I2C0 devices; shared SDA/SCL bus and 3.3 V. |
| J7–J10 | Four ESC signal and ground connectors. Centre pin 2 is NC; it is not BEC power. |
| J11 | ELRS receiver power and UART2 signal pins; no level shifter or ELRS decoder is provided by this PCB/firmware. |
| J12 | Regulated external 5 V UBEC input through series 1N5819 D1 to SYS-5V. |
| J13 | 4S battery-measurement tap only; it does not carry propulsion current or power the board. |
| J14 | P3-15 GPIO arm request; it is not an actuator inhibit. |
| J16 | External 5 V buzzer/load, switched low-side by PN2222A Q1; 1N4148 D4 provides the flyback path. |

Use the [full pad map](PINOUT.md) for connector pins and MCU header aliases. The names on the PCB are design intent, not confirmation of MCU alternate-function mux or breakout pin order.

## Power and limits

- J12 must receive regulated 5 V. D1 has a load-dependent forward drop; it does not prove USB-VBUS isolation. The host board supplies the shield's 3.3 V rail.
- J3-16 is marked 5–9 V VIN. Do not connect a 4S pack (16.8 V fully charged) to J3-16, J12, or SYS-5V. Propulsion current stays between the battery and ESCs, off the shield.
- R3=100 kΩ and R4=20 kΩ give `V_ADC = V_BAT / 6`; 16.8 V gives 2.8 V ideally. With C1=100 nF and `R_TH = 16.67 kΩ`, the divider time constant is about 1.67 ms and its ideal pole is about 95.5 Hz. This does not define a supported battery range.
- BAT85 D2 clamps the ADC node toward the 3.3 V rail; it is not a precision clamp and can inject current into an unpowered rail. Confirm the selected diode's leakage and the MCU's injection limits before using the battery tap.
- R1/R2 are 4.7 kΩ I2C pull-ups; include any breakout pull-ups when checking the total bus resistance. The PWM nets and J14 arm request do not provide an independent hardware inhibit.

## KiCad and fabrication

The checked-in KiCad 10.0.7 CLI reports are dated 2026-12-14:

| Check | Result |
|---|---|
| ERC | 0 errors; 97 warnings, including wire-endpoint, label, and symbol/library warnings |
| DRC with schematic | 0 errors; 68 warnings (64 padstack, 4 footprint-library); 0 unconnected items; 0 schematic-parity issues |

The warnings are reported separately from errors; do not treat them as physical validation. No board assembly, rail measurement, sensor test, or ESC test has been completed.

Files: [schematic PDF](schematic.pdf) · [BOM](BOM.csv) · [Gerber ZIP](gerber.zip) · [pin map](PINOUT.md) · [bring-up checklist](BRINGUP_CHECKLIST.md) · [component functions](docs/component_functions.md) · [ERC report](reports/erc.json) · [DRC report](reports/drc_with_schematic.json).
