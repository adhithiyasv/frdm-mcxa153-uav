# FRDM-MCXA153 Rev A shield

The Rev A shield is a two-layer, 1.6 mm expansion PCB for the FRDM-MCXA153. It contains 38 footprints, 197 track segments, and 5 vias. The prototype fabrication package exists, but the board is not assembled and has no regulator, propulsion-power distribution, or independent PWM inhibit.

## Interfaces

| Connector | Purpose and routed interface |
|---|---|
| J5 | External ICM-42688-P breakout; SPI1 intent, 3.3 V, ground, clock/data, chip select, and interrupt |
| J6, J15 | External BMP388 and auxiliary I2C0 devices; shared SDA/SCL and 3.3 V |
| J7-J10 | Four ESC signal and ground connectors; centre pin 2 is NC and is not BEC power |
| J11 | ELRS receiver power and UART2 signal pins; no level shifter or ELRS decoder |
| J12 | Regulated external 5 V UBEC input through D1 to SYS-5V |
| J13 | 4S battery-measurement tap only; it does not carry propulsion current |
| J14 | P3-15 GPIO arm request; it is not an actuator inhibit |
| J16 | External 5 V buzzer/load switched by Q1; D4 provides flyback current |

Use the [full pad map](PINOUT.md) for all 103 connector rows and MCU header aliases. The PCB names express design intent; they do not prove the selected MCU mux or breakout pin order.

## Board inventory and constraints

The checked-in [board inventory](reports/board_inventory.json) reports:

| Property | Value |
|---|---|
| Outline bounding box | 91.49 x 54.66 mm |
| Named nets | 71 |
| Copper zones | 1 |
| Rule areas | 16 |
| Copper layers / thickness | 2 / 1.6 mm |

`P1_4` and `P1_5` appear on both J1 and J2. `P3_31` appears on J3 and J4. These aliases must not be treated as independent resources until the exact MCU package mux and peripheral ownership are verified.

The HIL RGB visualization uses `FLEXPWM0` modules `0` and `1`. The proposed ESC signals also use FlexPWM0 resources, and module 1 overlaps the shield's intended ESC pins. A physical implementation requires explicit channel ownership and an independent inhibit.

## Power and limits

- J12 must receive regulated 5 V. D1 has a load-dependent forward drop and does not prove USB-VBUS isolation. The FRDM board supplies the shield's 3.3 V rail.
- J3-16 is labeled 5-9 V VIN. Do not connect a 4S pack at 16.8 V fully charged to J3-16, J12, or SYS-5V.
- R3=100 kohm and R4=20 kohm create `V_ADC = V_BAT / 6`; a 16.8 V pack gives 2.8 V ideally. C1=100 nF and the 16.67 kohm Thevenin resistance give a 1.67 ms time constant and approximately 95.5 Hz pole.
- BAT85 D2 clamps the ADC node toward 3.3 V. It is not a precision clamp and can inject current into an unpowered rail.
- R1/R2 are 4.7 kohm I2C pull-ups. Add breakout pull-ups when checking bus loading.
- The PWM nets and J14 arm request do not provide an independent hardware inhibit.

## KiCad and fabrication

The checked-in KiCad 10.0.7 CLI reports are dated 2026-12-14:

| Check | Result |
|---|---|
| ERC | 0 errors; 97 warnings |
| DRC with schematic | 0 errors; 68 warnings; 0 unconnected items; 0 schematic-parity issues |

Warnings remain separate from errors. No board assembly, rail measurement, sensor test, or ESC test has completed.

## Verified firmware scope

The historical `v0.1.0` evidence combines a Rev A KiCad ERC/DRC pass with virtual 6-DoF HIL control on real MCXA153 silicon. It does not validate the current worktree. The MCU supports up to 96 MHz; this image boots on `BOARD_BootClockFRO12M()` at the on-chip 12 MHz oscillator, and the canonical COM5 capture estimates 12.061 MHz.

The ELF has `m_text` **67,456/130,560 B** Flash, `m_data` **7,832/24,576 B** RAM, and a **`0x1000`** linker stack. ELF SHA-256: `76F59CAD7A56617457567456D9BFBDAFC28A8CCD05751D5A4AC380FF7D41F513`.

The historical Python suite passed **91/91**. Canonical COM5 acceptance passed **13/13** stages over **490** samples, including the MCU-enforced <=5% throttle arm gate, SYNC motor zeroing, and truncated-frame recovery.

Timing is scoped to HIL: `update_hil_motors()` takes **889.016 us mean / 996.0 us max**, while the UART-paced period is **15.114 ms mean / 24.486 ms max** with **337/478** periods above 15 ms. Clock-sync uncertainty is **+/-3.824 ms**.

## Phase 2 status

| Work package | Status | Exit condition |
|---|---|---|
| Physical sensor drivers | Not started | SPI1/I2C0 bring-up, sensor self-tests, and calibration evidence pass |
| ESC PWM ownership | Not started | FlexPWM channels, pin mux, timing, and motor inhibit are verified |
| Independent ESTOP | Not started | Hardware path independently cuts actuator drive and latches safely |
| Battery monitoring | Design only | Divider, clamp, ADC range, leakage, and supply behavior are measured |
| Assembled board validation | Not started | Rail, connector, sensor, receiver, and actuator checks pass |

Files: [schematic PDF](schematic.pdf) · [BOM](BOM.csv) · [Gerber ZIP](gerber.zip) · [pin map](PINOUT.md) · [bring-up checklist](BRINGUP_CHECKLIST.md) · [component functions](docs/component_functions.md) · [ERC report](reports/erc.json) · [DRC report](reports/drc_with_schematic.json).
