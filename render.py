"""Renders (closed / open / section) via OpenSCAD's preview renderer.
Writes assembly-coordinate meshes to out/_asm and PNGs to out/renders."""
import os
import subprocess

from build123d import Pos, export_stl

from feeder import Params, build_all, servo_dummy, at_angle, hand

OUT = "out"
ASM = f"{OUT}/_asm"
REN = f"{OUT}/renders"
os.makedirs(ASM, exist_ok=True)
os.makedirs(REN, exist_ok=True)

p, parts = build_all()
meshes = {
    "body": parts["funnel_body"],
    "servo": servo_dummy(p),
    "pin": Pos(*p.stop_pin_xy, -p.stop_pin_below) * parts["stop_pin"],
    "gate_closed": parts["gate_arm"],
    "gate_open": at_angle(p, parts["gate_arm"], p.swing_deg),
}
for k, v in meshes.items():
    v = hand(p, v)
    export_stl(v, f"{ASM}/{k}.stl", tolerance=0.03, angular_tolerance=0.2)

COL = {"body": "[0.93,0.93,0.90]", "lid": "[0.62,0.64,0.68]", "servo": "[0.20,0.35,0.75]",
       "pin": "[0.9,0.3,0.2]", "gate_closed": "[0.45,0.47,0.50]", "gate_open": "[0.45,0.47,0.50]",
       "horngate_closed": "[0.45,0.47,0.50]", "horn": "[0.95,0.95,0.95]"}


def scene(name, items, cut=None, eye="190,230,130", centre="20,40,40", lid=True):
    lines = []
    for it in items:
        if it == "lid" and not lid:
            continue
        lines.append(f'color({COL[it]}) import("_asm/{it}.stl");')
    body = "\n".join(lines)
    if cut:
        body = f"difference(){{ union(){{ {body} }} {cut} }}"
    # drop-path ghost (outlet projection, 100 mm)
    ghost = (f'%translate([0,{p.y_o},-100]) cylinder(r={p.r0},h=100,$fn=96);'
             if name != "section" else "")
    src = f"{body}\n{ghost}\n"
    fn = f"{OUT}/_{name}.scad"
    open(fn, "w").write(src)
    subprocess.run(["openscad", "-o", f"{REN}/{name}.png", "--imgsize=1600,1200",
                    f"--camera={eye},{centre}", "--projection=p", "--autocenter",
                    "--viewall", "--colorscheme=Tomorrow", fn],
                   check=True, capture_output=True)


base = ["body", "servo", "pin"]
scene("closed", base + ["gate_closed"])
scene("open", base + ["gate_open"])
scene("closed_from_below", base + ["gate_closed"], eye="150,190,-150", centre="20,40,0")
scene("open_from_below", base + ["gate_open"], eye="150,190,-150", centre="20,40,0")
scene("back", base + ["gate_closed"], eye="120,-220,90", centre="10,40,50")
print("renders ->", REN)

# ---- true 2D section through the outlet axis (plane Y = y_o), matplotlib ----
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
import trimesh
import numpy as np

fig, axes = plt.subplots(1, 2, figsize=(16, 10), gridspec_kw={"width_ratios": [1.3, 1]})
cols = {"body": "#d9d6cc", "servo": "#3a5bbf", "gate_closed": "#555a60",
        "pin": "#d9482b"}
for ax, (xlim, ylim, ttl) in zip(axes, [((-50, 62), (-12, 122), "Section Y = outlet axis (closed)"),
                                         ((-22, 52), (-9, 14), "Detail: rim, gate plate, hub, servo")]):
    for k, c in cols.items():
        m = trimesh.load(f"{ASM}/{k}.stl")
        sec = m.section(plane_origin=[0, p.y_o, 0], plane_normal=[0, 1, 0])
        if sec is None:
            continue
        for ent in sec.discrete:
            pts = ent[:, [0, 2]]
            ax.add_patch(MPoly(pts, closed=True, fc=c, ec="k", lw=0.4))
    ax.axhline(0, color="#999", lw=0.6, ls="--")
    ax.axvline(0, color="#c33", lw=0.6, ls="-.")
    ax.axvline(p.pivot_off, color="#33c", lw=0.6, ls="-.")
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal"); ax.set_title(ttl)
    ax.set_xlabel("X [mm] (0 = outlet axis)"); ax.set_ylabel("Z [mm] (0 = rim datum)")
    ax.grid(alpha=0.25)
ax = axes[1]
ax.annotate(f"gap {p.gate_gap} mm", xy=(8, -0.4), xytext=(8, 5), arrowprops=dict(arrowstyle="->"))
ax.annotate(f"disc R {p.disc_r:.1f} (outlet R {p.r0})", xy=(-p.disc_r, -1.7), xytext=(-20, -7.5),
            arrowprops=dict(arrowstyle="->"))
ax.annotate(f"hub gap {p.hub_gap} mm", xy=(p.pivot_off - 2, p.gear_z), xytext=(22, 9),
            arrowprops=dict(arrowstyle="->"))
from feeder import hopper_cavity
from build123d import Box as _B, Align as _A
_v = (hopper_cavity(p) & Pos(0, p.y_o, 0) * _B(200, 200, p.hopper_h,
      align=(_A.CENTER, _A.CENTER, _A.MIN))).volume / 1000
axes[0].text(-45, p.hopper_h + 3, f"usable {_v:.0f} mL (rim to top edge)", fontsize=9)
fig.tight_layout()
fig.savefig(f"{REN}/section_outlet.png", dpi=110)
print("section ->", f"{REN}/section_outlet.png")
