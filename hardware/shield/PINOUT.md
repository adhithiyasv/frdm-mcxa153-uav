# Connector pin map

Automatically extracted from the supplied PCB. Net names describe design intent, not independent validation of MCU alternate functions, module pin order, connector mating or continuity. `unconnected-…` nets must remain unused. Directions below use MCU perspective.

## Functional cross-reference

| Connector | Function |
|---|---|
| J5 | External IMU breakout: 1=3.3 V, 2=GND, 3=P2_12/SCK1, 4=P2_13/SDO1, 5=P2_16/SDI1, 6=P2_6/CSI1, 7=P2_5/GPIO interrupt. |
| J6, J15 | BMP388 and auxiliary I2C0: 1=3.3 V, 2=GND, 3=P1_8/SDA0, 4=P1_9/SCL0. J15 shares the J6 bus. |
| J7–J10 | ESC logic signals on pin 1, pin 2 NC, GND on pin 3. The four named PWM pins are not proof of four independent PWM channels. |
| J11 | ELRS UART2: 1=SYS-5V, 2=GND, 3=MCU RX/P1_4, 4=MCU TX/P1_5. Receiver TX goes to pad 3. |
| J12 | Regulated 5 V input: pad 1 goes through D1 to SYS-5V; pad 2 is GND. |
| J13 | Battery-sense input only: pad 1 to the R3/R4 divider, pad 2 to GND; divider output reaches J4-2/P1_10/ADC0-A8. |
| J14 | 3.3 V arm-request switch to P3_15/GPIO. This is not an independent actuator inhibit. |
| J16 | Switched external load: SYS-5V and Q1 collector, with D4 across the inductive-load path. |

Several header aliases refer to the same MCU pin: P1_4/P1_5 appear on both J1 and J2, and P3_31 appears on J3 and J4. Verify the exact MCU package mux and peripheral ownership before treating these as separate resources. J3-16 is labeled 5–9 V VIN; it is not a 4S battery input.

## J1 — SSQ-108-03-T-D

| Pad | PCB net |
|---|---|
| 1 | `/P1-7{slash}GPIO` |
| 2 | `/P1-4{slash}UART2-RXD` |
| 3 | `/P1-6{slash}TRIG2` |
| 4 | `/P1-5{slash}UART2-TXD` |
| 5 | `unconnected-(J1-Pin_5-Pad5)` |
| 6 | `/P2-4{slash}GPIO` |
| 7 | `unconnected-(J1-Pin_7-Pad7)` |
| 8 | `/P3-0{slash}PWM0-A0` |
| 9 | `unconnected-(J1-Pin_9-Pad9)` |
| 10 | `/P2-5{slash}GPIO` |
| 11 | `unconnected-(J1-Pin_11-Pad11)` |
| 12 | `/P3-12{slash}PWM0-X2` |
| 13 | `unconnected-(J1-Pin_13-Pad13)` |
| 14 | `/P3-13{slash}PWM0-X1` |
| 15 | `unconnected-(J1-Pin_15-Pad15)` |
| 16 | `/P3-1{slash}GPIO` |

## J2 — SSQ-110-03-T-D

| Pad | PCB net |
|---|---|
| 1 | `/P1-4{slash}ADC0-A20` |
| 2 | `/P3-15{slash}GPIO` |
| 3 | `/P1-5{slash}ADC0-A21` |
| 4 | `/P3-14{slash}PWM0-X2` |
| 5 | `/P2-3{slash}ADC0-A2` |
| 6 | `/P2-6{slash}CSI1` |
| 7 | `/P2-1{slash}ADC0-A1` |
| 8 | `/P2-13{slash}SDO1` |
| 9 | `/P2-2{slash}ADC0-A4` |
| 10 | `/P2-16{slash}SDI1` |
| 11 | `unconnected-(J2-Pin_11-Pad11)` |
| 12 | `/P2-12{slash}SCK1` |
| 13 | `unconnected-(J2-Pin_13-Pad13)` |
| 14 | `GND` |
| 15 | `unconnected-(J2-Pin_15-Pad15)` |
| 16 | `VDDA_MCU` |
| 17 | `unconnected-(J2-Pin_17-Pad17)` |
| 18 | `/P1-8{slash}SDA0` |
| 19 | `unconnected-(J2-Pin_19-Pad19)` |
| 20 | `/P1-9{slash}SCL0` |

## J3 — SSQ-108-03-T-D

| Pad | PCB net |
|---|---|
| 1 | `/P2-7{slash}TRIG10` |
| 2 | `unconnected-(J3-Pin_2-Pad2)` |
| 3 | `/P3-31{slash}TRIG5` |
| 4 | `VDD-BOARD` |
| 5 | `/P3-11{slash}PWM0-B2` |
| 6 | `/MCU-RESETn` |
| 7 | `/P3-10{slash}PWM0-A2` |
| 8 | `LDO-3V3` |
| 9 | `/P3-9{slash}PWM0-B1` |
| 10 | `SYS-5V` |
| 11 | `/P3-8{slash}PWM0-A1` |
| 12 | `GND` |
| 13 | `/P3-7{slash}PWM0-B0` |
| 14 | `GND` |
| 15 | `/P3-6{slash}PWM0-A0` |
| 16 | `5v-9v` |

## J4 — SSQ-106-03-T-D

| Pad | PCB net |
|---|---|
| 1 | `unconnected-(J4-Pin_1-Pad1)` |
| 2 | `/P1-10{slash}ADC0-A8` |
| 3 | `unconnected-(J4-Pin_3-Pad3)` |
| 4 | `/P1-12{slash}ADC0-A10` |
| 5 | `unconnected-(J4-Pin_5-Pad5)` |
| 6 | `/P1-13{slash}ADC0-A11` |
| 7 | `unconnected-(J4-Pin_7-Pad7)` |
| 8 | `/P2-0{slash}ADC0-A0` |
| 9 | `/P1-11{slash}GPIO` |
| 10 | `/P3-31{slash}ADC0-A12` |
| 11 | `/P3-29{slash}GPIO` |
| 12 | `/P3-30{slash}ADC0-A13` |

## J5 — IMU_ICM42688P

| Pad | PCB net |
|---|---|
| 1 | `LDO-3V3` |
| 2 | `GND` |
| 3 | `/P2-12{slash}SCK1` |
| 4 | `/P2-13{slash}SDO1` |
| 5 | `/P2-16{slash}SDI1` |
| 6 | `/P2-6{slash}CSI1` |
| 7 | `/P2-5{slash}GPIO` |

## J6 — BARO_BMP388

| Pad | PCB net |
|---|---|
| 1 | `LDO-3V3` |
| 2 | `GND` |
| 3 | `/P1-8{slash}SDA0` |
| 4 | `/P1-9{slash}SCL0` |

## J7 — ESC_M1

| Pad | PCB net |
|---|---|
| 1 | `/P3-8{slash}PWM0-A1` |
| 2 | `unconnected-(J7-Pin_2-Pad2)` |
| 3 | `GND` |

## J8 — ESC_M2

| Pad | PCB net |
|---|---|
| 1 | `/P3-9{slash}PWM0-B1` |
| 2 | `unconnected-(J8-Pin_2-Pad2)` |
| 3 | `GND` |

## J9 — ESC_M3

| Pad | PCB net |
|---|---|
| 1 | `/P3-10{slash}PWM0-A2` |
| 2 | `unconnected-(J9-Pin_2-Pad2)` |
| 3 | `GND` |

## J10 — ESC_M4

| Pad | PCB net |
|---|---|
| 1 | `/P3-11{slash}PWM0-B2` |
| 2 | `unconnected-(J10-Pin_2-Pad2)` |
| 3 | `GND` |

## J11 — RX_ELRS

| Pad | PCB net |
|---|---|
| 1 | `SYS-5V` |
| 2 | `GND` |
| 3 | `/P1-4{slash}UART2-RXD` |
| 4 | `/P1-5{slash}UART2-TXD` |

## J12 — PWR_UBEC_5V

| Pad | PCB net |
|---|---|
| 1 | `Net-(D1-A)` |
| 2 | `GND` |

## J13 — VBAT_SENSE

| Pad | PCB net |
|---|---|
| 1 | `Net-(J13-Pin_1)` |
| 2 | `GND` |

## J14 — ARM_SWITCH

| Pad | PCB net |
|---|---|
| 1 | `LDO-3V3` |
| 2 | `/P3-15{slash}GPIO` |

## J15 — I2C_AUX

| Pad | PCB net |
|---|---|
| 1 | `LDO-3V3` |
| 2 | `GND` |
| 3 | `/P1-8{slash}SDA0` |
| 4 | `/P1-9{slash}SCL0` |

## J16 — BUZZER_5V

| Pad | PCB net |
|---|---|
| 1 | `SYS-5V` |
| 2 | `Net-(D4-A)` |
