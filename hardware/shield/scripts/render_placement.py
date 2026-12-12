#!/usr/bin/env python3
"""Render a coordinate-derived placement guide, not a PCB fabrication plot."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[1]
d=json.loads((ROOT/'reports/board_inventory.json').read_text())
fig=plt.figure(figsize=(16,11),facecolor='#f6f8fc')
ax=fig.add_axes([.055,.28,.89,.61]);ax.set_facecolor('#eff5f0')
x,y,w,h=d['outline_bbox_mm']; ax.add_patch(Rectangle((x,y),w,h,fill=False,edgecolor='#788497',ls='--',lw=1.4))
colors={'J':'#176985','R':'#a36420','C':'#5d43ab','D':'#b03154','Q':'#b03154','H':'#657080'}
for f in d['footprints']:
 ref=f['reference'];pads=f['pads'];xs=[p['x_mm'] for p in pads];ys=[p['y_mm'] for p in pads]
 color=colors[ref[0]]
 if ref.startswith('H'):
  ax.scatter(xs,ys,s=150,facecolor='white',edgecolor=color,lw=2)
 else:
  ax.plot(xs,ys,'-',color=color,alpha=.45,lw=3)
  ax.scatter(xs,ys,s=22,color=color,zorder=3)
  if pads:ax.scatter([xs[0]],[ys[0]],s=38,facecolor='white',edgecolor=color,marker='s',zorder=4)
 cx=(min(xs)+max(xs))/2;cy=min(ys)
 dy=-1.3
 if ref in ['D1','R6','C3','Q1','R8','C1']:dy=3.0;cy=max(ys)
 ax.text(cx,cy+dy,ref,fontsize=9,fontweight='bold',color=color,ha='center',va='center',bbox=dict(facecolor='white',edgecolor='none',alpha=.85,pad=1))
ax.set_xlim(x-3,x+w+3);ax.set_ylim(y+h+4,y-4);ax.set_aspect('equal');ax.set_xlabel('KiCad X (mm)');ax.set_ylabel('KiCad Y (mm; downward)');ax.grid(alpha=.14)
fig.text(.06,.95,'FRDM-MCXA153 • shield placement guide',fontsize=25,weight='bold',color='#142a44')
fig.text(.06,.916,'38 footprints • 2 copper layers • top view • square marker = first numbered pad',fontsize=12,color='#47576b')
fig.text(.06,.225,'HOST & SENSORS',fontsize=12,weight='bold',color='#176985')
fig.text(.06,.195,'J1–J4  Host headers\nJ5  SPI IMU module socket\nJ6  I²C barometer socket\nJ15  Shared I²C expansion',fontsize=11,linespacing=1.65,va='top')
fig.text(.38,.225,'CONTROL & OUTPUTS',fontsize=12,weight='bold',color='#176985')
fig.text(.38,.195,'J7–J10  ESC signal + ground\nJ11  Receiver UART\nJ14 / R5  Arming-request input\nJ16 / Q1 / R7 / R8 / D4  Switched load',fontsize=11,linespacing=1.65,va='top')
fig.text(.72,.225,'POWER & MEASUREMENT',fontsize=12,weight='bold',color='#176985')
fig.text(.72,.195,'J12 / D1  UBEC input\nJ13 / R3 / R4 / C1 / D2  Battery sense\nD3 / R6  Power LED\nC2–C5  Rail bypassing',fontsize=11,linespacing=1.65,va='top')
fig.text(.06,.035,'Extracted pad locations; lines join pads within each footprint, not electrical nets. Dashed box is outline bounding box.\nNo assembled-board photograph was supplied. See pcb-top.svg for the actual KiCad copper/silkscreen plot.',fontsize=10,color='#47576b')
fig.savefig(ROOT/'images/pcb-annotated.png',dpi=170)
plt.close(fig)
