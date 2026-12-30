# FRDM-MCXA153 shield

The repository's active KiCad project is `hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb` and `.kicad_sch`. Repository documentation calls this the Rev A shield. The KiCad project files do not contain an explicit revision field, so "Rev A" is a documentation label rather than a KiCad revision value.

The board is two-layer and 1.6 mm thick. It has 38 footprints, 197 track segments, 5 vias, 71 named nets, and 16 rule areas.

It is a fabrication design, not an assembled or electrically tested board. It has no onboard 3.3 V regulator, propulsion-power distribution, or independent PWM inhibit.

## Circuit blocks

| Block | Connection |
|---|---|
| J5 | External ICM-42688-P SPI1 breakout |
| J6/J15 | External BMP388 and auxiliary I2C0 |
| J7-J10 | ESC logic and ground; pin 2 is NC |
| J11 | ELRS UART2 receiver interface |
| J12 | External regulated 5 V UBEC input through D1 |
| J13 | Battery voltage divider for P1_10/ADC0-A8 |
| J14 | P3_15 GPIO arm-request switch |
| J16 | 5 V load switched low-side by Q1 |

Use [PINOUT.md](PINOUT.md) for all 103 connector rows.

## Power and components

- J12 accepts only regulated 5 V. D1 is 1N5819; it does not provide USB isolation or regulation.
- R3=100 kohm and R4=20 kohm divide J13 by 1/6. C1=100 nF gives an approximately 95.5 Hz pole with the divider's 16.67 kohm Thevenin resistance.
- A nominal 16.8 V 4S voltage gives 2.8 V at the ADC node, but the permitted battery range and ADC injection limits are not validated.
- D2 BAT85 clamps toward LDO-3V3. It is not a precision clamp and may inject current into an unpowered rail.
- R1/R2 are 4.7 kohm I2C pull-ups. Breakout-board pull-ups increase total bus loading.
- Q1 PN2222A switches J16 low-side; R7 limits base current and R8 holds the base low; D4 provides flyback current for an inductive load.

J3-16 is labeled 5-9 V VIN. It is not a 4S battery input.

## Validation status

KiCad 10.0.7 reports dated 2026-12-14 contain:

| Check | Result |
|---|---|
| ERC | 0 errors, 97 warnings |
| DRC | 0 errors, 68 warnings |
| DRC unconnected items | 0 |
| DRC schematic parity | 0 |

Errors and warnings are separate counts. Neither zero-error result validates an assembled board.

## Safe bring-up sequence

Keep ESCs and propellers disconnected.

1. Compare the fabricated board against the schematic, BOM, Gerbers, and pin map.
2. Check component polarity and shorts before applying power.
3. Apply current-limited 5 V to J12 only after confirming rail and diode orientation.
4. Measure SYS-5V, LDO-3V3, ground, and J13 ADC voltage with the MCU and loads disconnected.
5. Verify breakout voltage and pin order before connecting I2C/SPI modules.
6. Verify MCU mux assignments and FlexPWM channel ownership before actuator firmware.
7. Confirm J14 only requests arming and do not treat it as a hardware inhibit.
8. Follow [Hardware safety gate](../../docs/HARDWARE_SAFETY_GATE.md) before powered actuator tests.

## Files

- [Schematic PDF](schematic.pdf)
- [BOM](BOM.csv)
- [Gerbers](gerber.zip)
- [Pin map](PINOUT.md)
- [ERC report](reports/erc.json)
- [DRC report](reports/drc_with_schematic.json)
