# FRDM-MCXA153 shield hardware

Two-layer Rev A development shield. The fabrication package is prepared for prototype manufacturing; physical fabrication, assembly, and operation remain unverified. Start with the [component functions](docs/component_functions.md), [pinout](PINOUT.md), [BOM](BOM.csv) and [bring-up checklist](BRINGUP_CHECKLIST.md).

## Fabrication status

| Item | Retained result |
|---|---|
| Copper / thickness | 2 layers / 1.6 mm |
| Board outline | 91.44 mm x 54.61 mm (3.60 in x 2.15 in) |
| Footprints / track segments / vias | 38 / 197 / 5 |
| BOM | `BOM.csv`, 32 CSV data rows |
| Flat fabrication archive | `gerber.zip`: 12 root-level entries, all 9 layers, 145 PTH hits, 4 × 3.2 mm NPTH mounting holes |
| KiCad 10 GUI DRC | Verified 2026-12-13: 0 errors, 0 unconnected pads, 0 footprint errors |
| Rule settings | 0.25 mm minimum clearance and track width; 0.50 mm copper-to-edge; Q1 local intra-footprint clearance 0.20 mm |
| Schematic parity / ERC | All 38 references match PCB values and footprints, including J1–J4; no current ERC result is available |

The flat Gerber archive is prepared for Rev A prototype fabrication. This does not claim the board has been manufactured, assembled, or electrically accepted. The DRC/ERC JSON snapshots in `reports/` predate the Dec 13 routing update; the KiCad 10 GUI DRC result above is the current verification record. See [the analysis report](docs/PCB_ANALYSIS_REPORT.md) for rule and provenance details.


## Files and placement

| Repository path | Purpose |
|---|---|
| `README.md` at repository root | Updated project overview with all 38 component roles |
| `hardware/shield/*.kicad_pcb`, `*.kicad_pro`, `*.kicad_sch`, `*.kicad_dru` | Dec 13 source project synced from `hardware/fc_shield_rev_a`; schematic connector metadata is aligned to the PCB/BOM |
| `hardware/shield/gerber.zip` | Flat Rev A fabrication archive with 9 Gerber layers and PTH/NPTH drill files |
| `hardware/shield/BOM.csv` | Supplied proposed parts list; verify packages, ratings and connector fit before ordering |
| `hardware/shield/docs/PCB_ANALYSIS_REPORT.md` | Detailed technical notes and calculations |
| `hardware/shield/docs/component_functions.md` | Individual component explanations |
| `hardware/shield/PINOUT.md` | Every connector pad and net |
| `hardware/shield/BRINGUP_CHECKLIST.md` | Practical assembly and test sequence |
| `hardware/shield/docs/component_inventory.csv` | Footprint inventory, not a procurement BOM |
| `hardware/shield/docs/pad_net_map.csv` | Exact pad-level connectivity data |
| `hardware/shield/docs/BENCH_VALIDATION_PLAN.md` | Staged plan for future sensor, actuator, and mechanical validation |
| `hardware/shield/ALTIUM_EMBEDDED_MODELS/` | Embedded STEP models for `SSQ-106-03-T-D`, `SSQ-108-03-T-D`, and `SSQ-110-03-T-D` |
| `hardware/shield/images/` | Refreshed Dec 13 PNG renders: isometric, top, and routed PCB views |
| `hardware/shield/reports/` | Historical CLI JSON snapshots; not evidence for the current routed source |
| `hardware/shield/scripts/` | Reproducible inventory and annotation generation |

The schematic and BOM agree with the PCB for all 38 references: D2 is BAT85, J15 is I2C_AUX, J16 is BUZZER_5V, and Q1 is PN2222A in `TO-92_Inline`. Verify every orderable part and footprint before purchase. Local `.kicad_prl` editor state is intentionally excluded. Embedded footprints allow viewing the PCB, but footprint-library comparison needs the actual libraries installed/configured.

## Reproduce the evidence

From repository root, use a Python interpreter that can import KiCad's `pcbnew` module. Matplotlib is needed only for the annotated placement image. These scripts regenerate inventory and placement outputs; they do not update the fabrication archive.

```sh
python3 hardware/shield/scripts/export_inventory.py
python3 hardware/shield/scripts/render_placement.py
kicad-cli pcb drc --refill-zones --format json --exit-code-violations -o hardware/shield/reports/drc.json hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
kicad-cli pcb export svg --layers F.Cu,F.SilkS,Edge.Cuts --fit-page-to-board --exclude-drawing-sheet --mode-single -o hardware/shield/images/pcb-top.svg hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
kicad-cli pcb export svg --layers B.Cu,B.SilkS,Edge.Cuts --fit-page-to-board --exclude-drawing-sheet --mode-single -o hardware/shield/images/pcb-bottom.svg hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
```

Bottom SVG uses top-view coordinates, not a mirrored underside photograph. DRC warnings produce a nonzero exit code. The commands do not intentionally save or reroute the PCB; do not add `--save-board` if preserving the source. The `reports/` DRC/ERC JSON files are Linux KiCad CLI snapshots from Dec 12, 2026, before the Dec 13 routing update. The board inventory JSON has a source checksum that does not match the current PCB, despite its later file timestamp. `kicad-cli` is not installed in the current Windows workspace, so these snapshots have not been regenerated here. The retained `3dsideview.png`, `3dtopview.png`, and `pcb.png` PNGs were refreshed on 2026-12-13 after the PCB update and are newer than the PCB. No SVG or placement image is retained in the current package.

KiCad 10 GUI DRC was verified on 2026-12-13 with 0 errors, 0 unconnected pads, and 0 footprint errors at 0.25 mm minimum clearance, with a 0.20 mm Q1 intra-footprint rule in `.kicad_dru`. The project rule file also sets 0.25 mm minimum track width and 0.50 mm copper-to-edge clearance. No current schematic ERC result is available. The Gerber archive is prepared for prototype fabrication, but physical fabrication, soldering, and bench bring-up remain pending. `FC_MODE=HARDWARE` remains intentionally gated until hardware bring-up and the independent actuator inhibit are verified.
