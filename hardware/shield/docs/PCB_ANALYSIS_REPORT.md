# FRDM-MCXA153 shield — PCB and repository analysis

Review date: 12 December 2026. Repository baseline: `52f0b9011493b29b2c438748991c90c5c34eb39a` on `main`.

## Conclusion

The supplied file is a routed two-layer shield, not an empty template and not a standalone flight controller. It contains 38 footprints: 16 connectors, eight resistors, five capacitors, four diodes (including one LED), one transistor and four mounting holes. The shield supplies interfaces and passive conditioning; the FRDM board supplies the MCU and 3.3 V regulator, while sensors and propulsion electronics are external.

The intended functions are SPI inertial sensing, I²C pressure sensing/expansion, four ESC logic outputs, an ELRS receiver UART, battery-voltage measurement, an arming-request input, a power LED and a switched auxiliary load. The supplied layout has no hardware actuator-inhibit circuit. Repository firmware remains HIL-only, with physical hardware mode blocked at configuration time.

The user's subsequent conversation excerpt explicitly proposes a **two-layer add-on board**, resolving the discrepancy with the older repository README's four-layer goal. This report treats two layers as the current shield plan. A four-layer redesign is not necessary merely to reconcile the old README, and has not been performed.

## Evidence and limits

| Source | Evidence obtained | Limits |
|---|---|---|
| Uploaded `.kicad_pcb` | Embedded footprints, pads, net names, placement, routing, zones and stackup | Net labels and routing do not prove MCU mux or module compatibility |
| Uploaded `.kicad_pro` | Net classes and DRC settings | A project file is not a schematic |
| Subsequently supplied `.kicad_sch` and `BOM.csv` | Source schematic, 152 ERC warnings, proposed values and part functions | BOM claims of tested Gerbers and a physical interlock are not verified |
| Uploaded `.kicad_prl` | Local editor/view state | No circuit definition; deliberately omitted from proposed version control |
| Repository at baseline above | Root README, tracked file inventory, HAL interfaces/implementations, CMake gate, UART and RGB pin code, committed report context | Existing HIL results are repository claims/evidence; not rerun on physical hardware in this review |
| Shared Gemini URL | Title “Gesture-UAV Project Audit” and canonical link | Conversation body could not be retrieved; later user-pasted excerpt is the available conversation evidence |
| User-pasted excerpt | Two-layer plan, 3.3 V sensors, external UBEC, off-board propulsion power, staged bench testing and required pin-mux checks | Power-isolation and sponsorship claims require qualification; not independent test evidence |

A schematic and BOM were supplied subsequently and are now included unchanged. Exact breakout module models, assembled-board photographs, fabricated samples, oscilloscope captures and a Config Tools export were not supplied. ERC and schematic parity were run; pin-mux validation and hardware testing remain incomplete. The original PCB and project files were copied without alteration.

## Board facts

| Property | Extracted value |
|---|---|
| KiCad generator | pcbnew 10.0; file format version 20260206 |
| Copper layers | F.Cu and B.Cu only |
| Thickness | 1.6 mm |
| Stackup entries | 35 µm top copper, 1.51 mm FR4 core, 35 µm bottom copper; mask entries 10 µm each |
| Edge bounding box | Approximately 91.49 × 54.66 mm; not a full mechanical-fit check |
| Footprints / pads | 38 footprints; complete pad list in `pad_net_map.csv` |
| Routing | 204 track segments, 4 vias |
| Named nets | 71, including explicit unused-pad nets |
| Zones | One GND copper zone on B.Cu; 16 rule/keepout areas |
| PCB SHA-256 | `20ead2868d1ae7ec99ae1c5c792e82768e1d6b1b3bea25a9fb3a89998eb83de6` |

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

### Power path and correction to the conversation excerpt

J12-1 → D1 anode → D1 cathode/SYS-5V → J3-10 and the shield's 5 V loads. Ground returns through J12-2. The external source must be a regulated 5 V supply; D1 introduces a load-dependent drop, so SYS-5V will not necessarily be 5.0 V. Verify headroom at the host and attached receiver under load. The shield draws its 3.3 V rail from J3-8; it contains no LDO.

**D1 blocks SYS-5V from feeding backward toward the UBEC input; it does not independently isolate USB VBUS.** The path from SYS-5V to USB is outside this diode. Simultaneous USB/UBEC use must be reviewed against the exact FRDM board schematic/revision and verified appropriately. This review does not claim that the host lacks its own isolation, only that the shield's diode alone does not prove it.

The user's excerpt identifies J3-16 as the 5–9 V VIN path and notes unpopulated host regulator provisions at J22. NXP's publicly indexed Rev. 1 manual identifies J22 as a DNP 5 V regulator connector; the current manual page advertises Rev. 2.0 behind account access. Check the actual host revision before relying on detailed power routing. A 3S LiPo's full-charge voltage of 12.6 V exceeds the stated 5–9 V VIN range. Do not apply it directly to VIN or SYS-5V. The shield's J13 is a separate measurement input, not a board power input.

Route propulsion current directly between battery and ESCs through appropriately rated wiring/distribution. Use ESC signal and ground connections to the shield; its unused center connector pins do not provide BEC distribution. All desk actuator tests must be conducted with propellers removed, as the user specified.

### Battery monitor calculations

R3 = 100 kΩ, R4 = 20 kΩ:

- `V_ADC = V_BAT × 20/(100+20) = V_BAT/6`.
- `R_TH = 100 kΩ || 20 kΩ = 16.67 kΩ`.
- With C1 = 100 nF, `τ = 1.667 ms` and `f_c ≈ 95.5 Hz`, assuming an ideal source and negligible ADC loading.
- At 12.6 V (a fully charged conventional 3S pack), the ideal ADC input is 2.10 V and divider current is 105 µA.
- With an assumed 3.3 V reference, nominal full scale is 19.8 V at the battery input. At 25.2 V the unclamped divider output would be 4.20 V. These numbers do not establish an approved battery range.

Set resistor tolerances, ADC reference range, acquisition time, leakage budget, calibration and acceptable transient conditions before defining a supported battery specification. The relatively high divider resistance can matter for a sampling ADC and diode leakage.

D2 conducts from the ADC node toward the 3.3 V rail if forward biased. Its clamp voltage depends on current and temperature and lies above that rail, not exactly at 3.3 V. Injection limits, negative excursions and a battery connected while the host is off require review; D2 can inject into an unpowered rail. The selected value is `1N5819`, but its footprint is `D_DO-35_SOD27_P7.62mm_Horizontal`; the referenced Vishay part uses DO-41. Resolve the exact part/package combination before procurement, rather than silently substituting a diode.

### Auxiliary load and indication

Q1 sinks current from J16-2; J16-1 supplies SYS-5V. R7 drives its base, R8 pulls it off and D4 provides a flyback path for an inductive load. This topology suggests a buzzer driver, but the PCB only contains a connector. Specify active versus passive buzzer, voltage, load current, transistor saturation and diode pulse capability. Confirm the purchased PN2222A pin order rather than assuming all TO-92 transistors match.

D3/R6 indicate rail power, independently of firmware. C2/C3 provide bulk and high-frequency 5 V bypassing. H1–H4 provide mechanical attachment, not grounding. All header genders, mounting side, stack height, host-board clearances and module overhang need a physical fit check. The inherited SSQ socket-style host entries should not be assumed to mate directly with the FRDM's receptacles without appropriate male/stacking contacts.

## Design-rule results

Command run with KiCad CLI 10.0.8, using the matching project file:

```sh
kicad-cli pcb drc --refill-zones --format json --exit-code-violations \
  -o hardware/shield/reports/drc.json \
  hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
```

| Result | Count | Meaning |
|---|---:|---|
| Error-severity violations | 0 | No configured geometric errors reported |
| Unconnected items | 0 | No missing connections reported for existing net assignments |
| `padstack` warnings | 64 | Header pad negative paste margin eliminates paste openings; review as through-hole assembly intent |
| `lib_footprint_issues` warnings | 38 | Footprint libraries not registered in this environment; library comparison unavailable |

Zone filling was performed in memory, without `--save-board`; original sources remain unchanged. DRC exit status is nonzero because warnings were included. The raw report is retained in `../reports/drc.json`. Configured default net clearance is 0.2 mm; some global minima, including minimum track width and clearance, are zero. Establish fabrication-specific minima rather than interpreting zero errors as manufacturer acceptance. After the schematic arrived, ERC returned 0 errors and 152 warnings: 51 symbol-library issues, 40 unconnected wire endpoints, 34 footprint-link issues, 24 isolated-pin labels and 3 local/global label duplicates. The separate `drc_with_schematic.json` run additionally found 4 header symbol/footprint mismatches because J1–J4 symbols have blank footprint fields. Review the endpoint/label warnings against the intended netlist; zero errors does not mean the circuit is complete. No hardware acceptance is implied.

## Priority actions

1. Resolve the supplied schematic ERC warnings and the four header footprint-field mismatches; register the missing libraries and compare intentional labels against actual connectivity.
2. Resolve D2's package, select actual module and connector order codes, and validate mechanical mating. Create a procurement BOM with tolerances and ratings.
3. Confirm supply paths against the host schematic, decide the USB/UBEC operating policy and test supply levels under load. Specify battery sensing limits and off-state behavior.
4. Use MCUXpresso Config Tools for the actual MCXA153 package to verify UART2 and all required SPI/I²C/ADC/GPIO functions; configure independent PWM channels, reconcile RGB peripheral usage and retain generated evidence. Config Tools was not run in this review.
5. Implement and test sensors on the bench before enabling physical actuator code; add an independent actuator inhibit consistent with the existing HAL contract.
6. Close DRC warnings in a configured KiCad installation, validate fabrication constraints and then review manufacturing output. No fabrication-ready release is declared here.

## Repository integration and delivery

The updated root README preserves existing HIL instructions and reported results, adds all component descriptions and links to hardware evidence, and reconciles the two-layer plan. No firmware, pin configuration, CMake gate, source schematic or source PCB routing was changed. New files are under `hardware/shield/`; its README describes each directory and reproduction steps. `.kicad_prl` stays local. No photos were available, so real KiCad SVG plots and a clearly labeled coordinate-derived annotation image are supplied.

This is a prepared repository update, not a remote GitHub publication. Review the included patch or copy the overlay into a checkout at the recorded baseline. The conversation's suggestion that a schematic plus bench video is an “exact” sponsorship milestone is not treated as a verified NXP/fabricator requirement; any application criteria must be checked separately.

## References

- [Repository baseline](https://github.com/adhithiyasv/frdm-mcxa153-uav/tree/52f0b9011493b29b2c438748991c90c5c34eb39a).
- [User-supplied Gemini link](https://share.gemini.google/xMryeBJZx0i4); body inaccessible, supplemented by the pasted excerpt in this conversation.
- [NXP FRDM-MCXA153 quick-start guide](https://www.nxp.com/docs/en/quick-reference-guide/MCXA153QSG.pdf), header assignments.
- [NXP current UM12012 landing page](https://www.nxp.com/document/preview/user-manual/UM12012), Rev. 2.0 metadata; full current manual requires account access.
- [NXP-hosted indexed Rev. 1 manual](https://www.nxp.jp/docs/en/user-manual/UM12012.pdf), J22 DNP reference. Confirm revision against actual hardware.
- [Vishay 1N5817/18/19 datasheet](https://www.vishay.com/docs/88525/1n5817.pdf), DO-41 package and diode characteristics.

Electrical-function explanations and calculations above are analysis of the supplied board; manufacturer links do not certify this shield design.
