#!/usr/bin/env python3
"""Export board evidence using the Python interpreter bundled with KiCad.
Run from any directory; does not modify the PCB. Not a schematic/ERC checker.
"""
import csv
import hashlib
import json
from pathlib import Path
import pcbnew

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'FRDM-MCXA153__Shield_Template.kicad_pcb'
board = pcbnew.LoadBoard(str(SOURCE))
def key(ref):
    return (ref.rstrip('0123456789'), int(''.join(c for c in ref if c.isdigit()) or 0))
def mm(v):
    return round(v / 1e6, 4)
footprints = []
for fp in sorted(board.GetFootprints(), key=lambda fp: key(fp.GetReference())):
    pads = []
    for p in sorted(fp.Pads(), key=lambda p: key(p.GetNumber())):
        pads.append(dict(number=p.GetNumber(), net=p.GetNetname(), x_mm=mm(p.GetPosition().x), y_mm=mm(p.GetPosition().y)))
    footprints.append(dict(reference=fp.GetReference(), value=fp.GetValue(), footprint=str(fp.GetFPID().GetLibNickname()) + ':' + str(fp.GetFPID().GetLibItemName()), x_mm=mm(fp.GetPosition().x), y_mm=mm(fp.GetPosition().y), pads=pads))
box = board.GetBoardEdgesBoundingBox()
data = dict(source=SOURCE.name, sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(), copper_layers=board.GetCopperLayerCount(), thickness_mm=mm(board.GetDesignSettings().GetBoardThickness()), footprint_count=len(footprints), track_segments=sum(t.GetClass()=='PCB_TRACK' for t in board.GetTracks()), vias=sum(t.GetClass()=='PCB_VIA' for t in board.GetTracks()), named_nets=board.GetNetCount()-1, copper_zones=sum(not z.GetIsRuleArea() for z in board.Zones()), rule_areas=sum(z.GetIsRuleArea() for z in board.Zones()), outline_bbox_mm=[mm(box.GetX()),mm(box.GetY()),mm(box.GetWidth()),mm(box.GetHeight())], footprints=footprints)
(ROOT/'reports').mkdir(exist_ok=True)
(ROOT/'reports/board_inventory.json').write_text(json.dumps(data,indent=2)+'\n')
with (ROOT/'docs/component_inventory.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['Reference','Value','Footprint','X_mm','Y_mm','Pads'])
    for f in footprints: writer.writerow([f[k] for k in ['reference','value','footprint','x_mm','y_mm']]+[len(f['pads'])])
with (ROOT/'docs/pad_net_map.csv').open('w',newline='') as stream:
    writer=csv.writer(stream);writer.writerow(['Reference','Pad','Net','X_mm','Y_mm'])
    for f in footprints:
        for p in f['pads']:writer.writerow([f['reference'],p['number'],p['net'],p['x_mm'],p['y_mm']])
lines=['# Connector pin map','', 'Automatically extracted from the supplied PCB. Net names describe design intent, not independent validation of MCU alternate functions, module pin order, connector mating or continuity. `unconnected-…` nets must remain unused. Directions below use MCU perspective.','']
for f in footprints:
    if not f['reference'].startswith('J'):continue
    lines += [f"## {f['reference']} — {f['value']}",'','| Pad | PCB net |','|---|---|']
    lines += [f"| {p['number']} | `{p['net']}` |" for p in f['pads']]
    lines += ['']
(ROOT/'docs/connector_pinout.md').write_text('\n'.join(lines))
print(json.dumps({k:v for k,v in data.items() if k!='footprints'},indent=2))
