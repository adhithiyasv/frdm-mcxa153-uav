# FRDM-MCXA153 shield hardware

Two-layer development shield; physical operation unverified. Start with the [component functions](docs/component_functions.md), [pinout](PINOUT.md), [BOM](BOM.csv) and [bring-up checklist](BRINGUP_CHECKLIST.md).

## Fabrication status

| Item | Retained result |
|---|---|
| Copper / thickness | 2 layers / 1.6 mm |
| Board outline | 91.44 mm x 54.61 mm (3.60 in x 2.15 in) |
| Footprints / tracks / vias | 38 / 204 / 4 |
| BOM | `BOM.csv`, 33 CSV data rows |
| DRC / ERC | Not rerun on the Dec 13 source: `kicad-cli` is unavailable; retained JSON predates the current source |
| Schematic parity | J1-J4 value and footprint fields now match the PCB/BOM; ERC has not been rerun |

This package is not ready for unsolicited fabrication. The retained DRC/ERC JSON and warning counts describe an earlier source revision and are not evidence for the synced Dec 13 board. See `docs/PCB_ANALYSIS_REPORT.md`; regenerate reports with a compatible KiCad installation before relying on them.


## Files and placement

| Repository path | Purpose |
|---|---|
| `README.md` at repository root | Updated project overview with all 38 component roles |
| `hardware/shield/*.kicad_pcb`, `*.kicad_pro`, `*.kicad_sch`, `*.kicad_dru` | Dec 13 source project synced from `hardware/fc_shield_rev_a`; schematic connector metadata is aligned to the PCB/BOM |
| `hardware/shield/BOM.csv` | Supplied proposed parts list; verify packages, ratings and connector fit before ordering |
| `hardware/shield/docs/PCB_ANALYSIS_REPORT.md` | Detailed technical notes and calculations |
| `hardware/shield/docs/component_functions.md` | Individual component explanations |
| `hardware/shield/PINOUT.md` | Every connector pad and net |
| `hardware/shield/BRINGUP_CHECKLIST.md` | Practical assembly and test sequence |
| `hardware/shield/docs/component_inventory.csv` | Footprint inventory, not a procurement BOM |
| `hardware/shield/docs/pad_net_map.csv` | Exact pad-level connectivity data |
| `hardware/shield/docs/BENCH_VALIDATION_PLAN.md` | Staged bench plan based on the supplied conversation |
| `hardware/shield/images/` | Actual KiCad SVG plots and an annotated placement PNG |
| `hardware/shield/reports/` | Machine-readable inventory and DRC evidence |
| `hardware/shield/scripts/` | Reproducible inventory and annotation generation |

The source `.kicad_sch` and its separately supplied `BOM.csv` are included. Local `.kicad_prl` editor state is intentionally excluded. The BOM describes intended parts; verify every orderable part and footprint before purchase. Embedded footprints allow viewing the PCB, but footprint-library comparison needs the actual libraries installed/configured.

## Reproduce the evidence

From repository root, use a Python interpreter that can import KiCad's `pcbnew` module (the review used `/usr/bin/python3` on Linux). Matplotlib is needed only for the annotated placement image.

```sh
python3 hardware/shield/scripts/export_inventory.py
python3 hardware/shield/scripts/render_placement.py
kicad-cli pcb drc --refill-zones --format json --exit-code-violations -o hardware/shield/reports/drc.json hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
kicad-cli pcb export svg --layers F.Cu,F.SilkS,Edge.Cuts --fit-page-to-board --exclude-drawing-sheet --mode-single -o hardware/shield/images/pcb-top.svg hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
kicad-cli pcb export svg --layers B.Cu,B.SilkS,Edge.Cuts --fit-page-to-board --exclude-drawing-sheet --mode-single -o hardware/shield/images/pcb-bottom.svg hardware/shield/FRDM-MCXA153__Shield_Template.kicad_pcb
```

Bottom SVG uses top-view coordinates, not a mirrored underside photograph. DRC warnings produce a nonzero exit code. The commands do not intentionally save or reroute the PCB; do not add `--save-board` if preserving the submitted source. The report records environment-specific library warnings. Re-running in another installation may change those counts.

The schematic ERC reports 0 errors and 152 warnings (51 symbol libraries, 40 wire endpoints, 34 footprint links, 24 isolated labels, 3 local/global labels). PCB DRC reports 0 errors, 0 unconnected items and 102 warnings; schematic parity adds 4 header footprint-field warnings. Review the raw JSON in `reports/`. No physical-driver implementation, manufacturing output or flight-ready release is included. Existing firmware hardware-mode restrictions remain unchanged.
