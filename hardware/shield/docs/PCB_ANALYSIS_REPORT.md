# FRDM-MCXA153 shield — PCB and repository analysis

Review date: 13 December 2026. Source of truth: the synced Rev A project in `hardware/shield/`.

## Conclusion

The current PCB is a routed two-layer shield, not an empty template and not a standalone flight controller. It contains 38 footprints: 16 connectors, eight resistors, five capacitors, four diodes (including one LED), one transistor and four mounting holes. The shield supplies interfaces and passive conditioning; the FRDM board supplies the MCU and 3.3 V regulator, while sensors and propulsion electronics are external.

The intended functions are SPI inertial sensing, I²C pressure sensing/expansion, four ESC logic outputs, an ELRS receiver UART, battery-voltage measurement, an arming-request input, a power LED and a switched auxiliary load. The board has no hardware actuator-inhibit circuit. Repository firmware remains HIL-only, with physical hardware mode blocked at configuration time.

The current shield is a **two-layer add-on board**. The design is prepared for Rev A prototype fabrication; physical fabrication, assembly, and bench validation remain pending.

## Evidence and limits

| Source | Evidence obtained | Limits |
|---|---|---|
| Current `.kicad_pcb` | 38 footprints, 144 pads, placement, routing, two copper layers, 1.6 mm thickness, and 91.44 × 54.61 mm outline | Net labels and routing do not prove MCU mux or module compatibility |
| Current `.kicad_pro` and `.kicad_dru` | 0.25 mm minimum clearance and track width, 0.50 mm copper-to-edge clearance, and Q1-specific 0.20 mm intra-footprint clearance | Project rules do not replace a fabricator's review |
| Current `.kicad_sch` and `BOM.csv` | All 38 references match PCB values and footprints; J1–J4 connector fields align | BOM remains a proposed parts list; verify orderable parts and ratings |
| `gerber.zip` | 12 flat archive entries; all 9 layers; 145 PTH hits; four 3.2 mm NPTH holes; verified board outline | Fabrication files do not establish that a board has been manufactured or electrically tested |
| KiCad 10 GUI DRC result | Verified 2026-12-13: 0 errors, 0 unconnected pads, 0 footprint errors | Physical assembly and electrical operation remain unverified |
| Retained reports and images | Files and timestamps inspected against the current PCB | DRC/ERC CLI JSON snapshots predate the routing update; the three PNG renders were refreshed after it |
| Firmware and CMake configuration | `FC_MODE=HARDWARE` remains blocked; firmware is HIL-only | No physical sensor or actuator validation is claimed |

Exact sensor breakout models, assembled-board photographs, fabricated samples, oscilloscope captures, and a Config Tools export are not available. A current schematic ERC result is also not available. `reports/drc.json`, `drc_with_schematic.json`, and `erc.json` are Dec 12 Linux KiCad CLI snapshots predating the Dec 13 routing update. `board_inventory.json` has a source checksum that does not match the current PCB despite its later timestamp. KiCad CLI is not installed in the current Windows workspace, so these reports have not been regenerated. The retained `3dsideview.png`, `3dtopview.png`, and `pcb.png` PNGs were refreshed on 2026-12-13 after the PCB update. No SVG or placement image is retained in the current package.

## Board facts

| Property | Extracted value |
|---|---|
| Copper layers | F.Cu and B.Cu only |
| Thickness | 1.6 mm |
| Edge bounding box | 91.44 × 54.61 mm (3.60 × 2.15 in); not a full mechanical-fit check |
| Footprints / pads | 38 footprints and 144 pads; complete pad list in `pad_net_map.csv` |
| Routing | 197 track segments, 0 arcs, 5 vias |
| Fabrication archive | 12 flat entries: 9 non-empty Gerber layers, 145 PTH hits, and 4 × 3.2 mm NPTH holes |
| Design rules | 0.25 mm minimum clearance and track width; 0.50 mm copper-to-edge; Q1 local clearance 0.20 mm |

The copper stackup is evidence of the current design, not an impedance-controlled fabrication specification. Ground return continuity and rail current capacity have not been measured or simulated.

## Every component and connection

[Component functions](component_functions.md) explains all 38 references individually, including why each exists and how it interacts with adjacent components. The same table is incorporated into the root README. [Connector pinout](connector_pinout.md) lists every pin of J1–J16, including host-header unused pads. [Inventory CSV](component_inventory.csv) records the actual footprint library IDs and positions; it is **not a procurement-ready BOM**, since manufacturer order codes and tolerances are incomplete.

### Sensor and communications paths

J5 maps to J2's SPI nets: SCK at J2-12, data-out at J2-8, data-in at J2-10 and chip-select at J2-6, with the interrupt routed to J1-10/P2_5. The PCB label `CSI1` should not be mistaken for proof of an SPI instance or chip-select index; validate the actual peripheral configuration. J5 is a generic 1×7 socket, so the ordered breakout must match that exact pin order or use an adapter.

J6 and J15 share SDA at J2-18/P1_8 and SCL at J2-20/P1_9. R1/R2 pull these lines to LDO-3V3. Two identical 4.7 kΩ pull-ups in parallel become 2.35 kΩ; check what is already on the breakout modules. Module power, logic voltage, address strapping, bus rise time and cable length need to be specified. C4/C5 are supplementary rail bypassing; there are no sensor ICs on this PCB.

J11 provides 5 V receiver power but does not level-shift the UART. Its RX/TX labels are from the MCU viewpoint. NXP's quick-start guide identifies P1_5 as LPUART2_TXD; a Config Tools export and functional test are still needed. The existing HIL UART uses LPUART0 on P0_2/P0_3, so support for the receiver does not follow from the working HIL link. The MCU pin is also exposed under a different analog-function net label at J2-3; duplicated host-pin aliases are not separate MCU resources.

### ESC outputs and arming

| ESC | Shield connector / signal pad | Host pad | PCB label |
|---|---|---|---|
| M1 | J7-1 | J3-11 | P3_8 / PWM0-A1 |
| M2 | J8-1 | J3-9 | P3_9 / PWM0-B1 |
| M3 | J9-1 | J3-7 | P3_10 / PWM0-A2 |
| M4 | J10-1 | J3-5 | P3_11 / PWM0-B2 |

All four connectors leave pad 2 unused and use pad 3 as ground. They do not power the ESCs or motors. A/B labels imply paired channels within submodules 1 and 2: verify independent output mode, channel enable, timing, polarity and reset behavior before connecting an ESC. Four routed nets do not establish four independently configured outputs. The onboard RGB visualizer also uses FlexPWM; check shared peripheral/submodule ownership before combining it with physical ESC output code. Do not assign motor positions or rotation directions solely from connector numbers.

J14 closes 3.3 V onto P3_15; R5 makes an open switch read low. No transistor, gate or buffer sits between the PWM pins and J7–J10 to inhibit outputs independently of firmware. Preserve the CMake hardware gate until the required independent interlock is designed and validated. A GPIO arming request alone cannot meet that requirement.

### Power path and FRDM supply considerations

J12-1 → D1 anode → D1 cathode/SYS-5V → J3-10 and the shield's 5 V loads. Ground returns through J12-2. The external source must be a regulated 5 V supply; D1 introduces a load-dependent drop, so SYS-5V will not necessarily be 5.0 V. Verify headroom at the host and attached receiver under load. The shield draws its 3.3 V rail from J3-8; it contains no LDO.

**D1 blocks SYS-5V from feeding backward toward the UBEC input; it does not independently isolate USB VBUS.** The path from SYS-5V to USB is outside this diode. Simultaneous USB/UBEC use must be reviewed against the exact FRDM board schematic/revision and verified appropriately. This review does not claim that the host lacks its own isolation, only that the shield's diode alone does not prove it.

J3-16 is labeled as the 5–9 V VIN path, and the host has unpopulated regulator provisions at J22. NXP's publicly indexed Rev. 1 manual identifies J22 as a DNP 5 V regulator connector; the current manual page advertises Rev. 2.0 behind account access. Check the actual host revision before relying on detailed power routing. A 3S LiPo's full-charge voltage of 12.6 V exceeds the stated 5–9 V VIN range. Do not apply it directly to VIN or SYS-5V. The shield's J13 is a separate measurement input, not a board power input.

Route propulsion current directly between battery and ESCs through appropriately rated wiring/distribution. Use ESC signal and ground connections to the shield; its unused center connector pins do not provide BEC distribution. All desk actuator tests must be conducted with propellers removed, as the user specified.

### Battery monitor calculations

R3 = 100 kΩ, R4 = 20 kΩ:

- `V_ADC = V_BAT × 20/(100+20) = V_BAT/6`.
- `R_TH = 100 kΩ || 20 kΩ = 16.67 kΩ`.
- With C1 = 100 nF, `τ = 1.667 ms` and `f_c ≈ 95.5 Hz`, assuming an ideal source and negligible ADC loading.
- At 12.6 V (a fully charged conventional 3S pack), the ideal ADC input is 2.10 V and divider current is 105 µA.
- With an assumed 3.3 V reference, nominal full scale is 19.8 V at the battery input. At 25.2 V the unclamped divider output would be 4.20 V. These numbers do not establish an approved battery range.

Set resistor tolerances, ADC reference range, acquisition time, leakage budget, calibration and acceptable transient conditions before defining a supported battery specification. The relatively high divider resistance can matter for a sampling ADC and diode leakage.

D2 conducts from the ADC node toward the 3.3 V rail if forward biased. Its clamp voltage depends on current and temperature and lies above that rail, not exactly at 3.3 V. Injection limits, negative excursions and a battery connected while the host is off require review; D2 can inject into an unpowered rail. The current schematic, PCB and BOM specify BAT85 in a DO-35 footprint. Verify the selected manufacturer's leakage, current, and package specifications before procurement.

### Auxiliary load and indication

Q1 sinks current from J16-2; J16-1 supplies SYS-5V. R7 drives its base, R8 pulls it off and D4 provides a flyback path for an inductive load. This topology suggests a buzzer driver, but the PCB only contains a connector. Specify active versus passive buzzer, voltage, load current, transistor saturation and diode pulse capability. Confirm the purchased PN2222A pin order rather than assuming all TO-92 transistors match.

D3/R6 indicate rail power, independently of firmware. C2/C3 provide bulk and high-frequency 5 V bypassing. H1–H4 provide mechanical attachment, not grounding. All header genders, mounting side, stack height, host-board clearances and module overhang need a physical fit check. The inherited SSQ socket-style host entries should not be assumed to mate directly with the FRDM's receptacles without appropriate male/stacking contacts.

## Design-rule results

KiCad 10 GUI DRC was verified on 2026-12-13 with 0 errors, 0 unconnected pads, and 0 footprint errors. The project minimum clearance and track width are each 0.25 mm, and copper-to-edge clearance is 0.50 mm. The `.kicad_dru` file defines a 0.20 mm intra-footprint clearance exception for Q1's `TO-92_Inline` footprint. The project also retains 0.20 mm nominal clearance values in its netclass definitions; those are distinct from the 0.25 mm minimum rule and Q1's explicit local rule.

The retained `drc.json`, `drc_with_schematic.json`, and `erc.json` files are Linux KiCad CLI snapshots from Dec 12, 2026, and predate the Dec 13 routing update. Their violation and warning counts are historical, not current-source results. The board inventory JSON's source checksum does not match the current PCB. The current Windows workspace does not have `kicad-cli`, and a fresh schematic ERC result is not available. Zero DRC errors do not establish circuit completeness, manufacturer acceptance, or physical hardware operation.

## Priority actions

1. Run and record schematic ERC on the synced source; review any findings against the intended circuit and current connectivity.
2. Verify D2's selected BAT85 manufacturer data, select actual module and connector order codes, and validate mechanical mating. Create a procurement BOM with tolerances and ratings.
3. Confirm supply paths against the host schematic, decide the USB/UBEC operating policy and test supply levels under load. Specify battery sensing limits and off-state behavior.
4. Use MCUXpresso Config Tools for the actual MCXA153 package to verify UART2 and all required SPI/I²C/ADC/GPIO functions; configure independent PWM channels, reconcile RGB peripheral usage and retain generated evidence. Config Tools was not run in this review.
5. Implement and test sensors on the bench before enabling physical actuator code; add an independent actuator inhibit consistent with the existing HAL contract.
6. Independently review the flat Gerber archive and fabricator constraints before ordering. The archive is prepared for prototype fabrication; no manufactured-board or assembly acceptance is claimed.

## Repository integration and delivery

The root README preserves existing HIL instructions and safety scope. The Dec 13 KiCad project files were synced from `hardware/fc_shield_rev_a`; J1–J4 schematic connector values and footprints align with the PCB/BOM. The flat `gerber.zip` has been audited against the current board outline and drill requirements. The retained CLI reports predate the current PCB, while the three PNG renders are newer; the inventory report also has a mismatched source checksum. No PCB source, Gerber, BOM, firmware, or CMake safety gate was changed during this documentation update. `.kicad_prl` is excluded as local editor state.

This is a prepared repository review, not a verified fabrication or bench-operation release. The canonical source package is `hardware/shield/`.

## References

- [NXP FRDM-MCXA153 quick-start guide](https://www.nxp.com/docs/en/quick-reference-guide/MCXA153QSG.pdf), header assignments.
- [NXP current UM12012 landing page](https://www.nxp.com/document/preview/user-manual/UM12012), Rev. 2.0 metadata; full current manual requires account access.
- [NXP-hosted indexed Rev. 1 manual](https://www.nxp.jp/docs/en/user-manual/UM12012.pdf), J22 DNP reference. Confirm revision against actual hardware.
- [Vishay 1N5817/18/19 datasheet](https://www.vishay.com/docs/88525/1n5817.pdf), relevant to D1; D2 is BAT85 in a DO-35 footprint.

Electrical-function explanations and calculations above are analysis of the current design; manufacturer links do not certify this shield.
