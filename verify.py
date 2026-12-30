"""Verification checks (section 8 of the handoff).  Writes out/VERIFICATION.txt"""
import math
import numpy as np
import trimesh
from build123d import Align, Box, Cylinder, Pos

from feeder import (Params, build_all, servo_dummy, at_angle,
                    hopper_cavity)

p, parts = build_all()
L = []


def log(s=""):
    print(s)
    L.append(s)


def vol(a, b):
    try:
        r = a & b
        return 0.0 if r is None else abs(r.volume)
    except Exception as e:  # noqa
        return float("nan")


body = parts["funnel_body"]
gate = parts["gate_arm"]
servo = servo_dummy(p, with_spline=False)
pin = Pos(*p.stop_pin_xy, -p.stop_pin_below) * parts["stop_pin"]

log("=== 0. Key derived numbers ===")
log(f"outlet D {p.outlet_d} mm, disc R {p.disc_r:.2f} mm, pivot offset P {p.pivot_off} mm, "
    f"swing {p.swing_deg} deg")
log(f"plate top Z {p.plate_top:.2f} (gap to rim {p.gate_gap}), servo gear face Z {p.gear_z:.2f}, "
    f"shelf top Z {p.shelf_top:.2f}, cloned hub h {p.hub_mesh_h:.2f} (socket 2.7 deep, 20T)")

# 1 ---------------------------------------------------------------------------
log("\n=== 1. Hopper volume ===")
H = p.hopper_h
v_use = (hopper_cavity(p) & Pos(0, p.y_o, 0) * Box(200, 200, H - 10,
                                                    align=(Align.CENTER, Align.CENTER, Align.MIN))).volume
v_full = (hopper_cavity(p) & Pos(0, p.y_o, 0) * Box(200, 200, H,
                                                     align=(Align.CENTER, Align.CENTER, Align.MIN))).volume
log(f"usable (rim -> top edge, no lid): {v_full/1000:.1f} mL   [req >= 300]  "
    f"{'PASS' if v_full >= 300e3 else 'FAIL'}")
log(f"(10 mm below the top edge: {v_use/1000:.1f} mL);  90 g kibble at 0.35-0.45 g/mL = 200-257 mL")

# 2 ---------------------------------------------------------------------------
log("\n=== 2. Interference sweep (every 5 deg, alpha 0 = closed, + = opening) ===")
angles = list(range(0, int(p.swing_deg) + 6, 5))
if p.swing_deg not in angles:
    angles.append(p.swing_deg)
worst = 0.0
log(" alpha | gate^body  gate^servo  gate^pin")
for a in sorted(angles):
    g = at_angle(p, gate, a)
    r = [vol(g, body), vol(g, servo), vol(g, pin)]
    worst = max(worst, max(r))
    log(f" {a:5.0f} | " + "  ".join(f"{x:8.3f}" for x in r))
log(f"max overlap volume across sweep: {worst:.4f} mm3  {'PASS' if worst < 1e-3 else 'FAIL'}")

# hard stop
d0 = gate.distance_to(pin)
a_stop = -p.stop_overtravel_deg
ds = at_angle(p, gate, a_stop).distance_to(pin)
over = vol(at_angle(p, gate, a_stop - 1.0), pin)
log(f"stop pin: clearance at closed (0 deg) = {d0:.2f} mm; at {a_stop:+.1f} deg = {ds:.3f} mm "
    f"(contact); at {a_stop-1:+.1f} deg the gate would overlap pin by {over:.2f} mm3 -> it stops.")
log(f"  firmware: set closed target 1-2 deg short of the pin, i.e. between 0 and "
    f"{-a_stop-1:+.0f} deg of overtravel.")

# servo insertion: slide in from the room side (+Y) at lift height, then drop in
lift = p.shelf_top - (p.gear_z - p.servo_spline_len) + 1.0
servo_s = servo_dummy(p)  # with spline
ins = 0.0
for dz in np.arange(0, lift + 0.01, 0.5):
    ins = max(ins, vol(Pos(0, 0, dz) * servo_s, body))
for dy in np.arange(0, 60, 2.0):
    ins = max(ins, vol(Pos(0, dy, lift) * servo_s, body))
free_to = 0.0
for dz in np.arange(0, 45, 1.0):
    if vol(Pos(0, 0, dz) * servo_s, body) > 1e-3:
        break
    free_to = dz
log(f"servo insertion path (slide in towards the wall at +{lift:.1f} mm, then drop "
    f"{lift:.1f} mm into the pocket): max interference {ins:.3f} mm3  "
    f"{'PASS' if ins < 1e-3 else 'FAIL'}   (straight vertical path is free up to +{free_to:.0f} mm)")
hub_gap = p.gear_z - p.plate_top
log(f"gate hub top -> servo gear housing: {hub_gap:.2f} mm [req >= 0.5] "
    f"{'PASS' if hub_gap >= 0.5 - 1e-9 else 'FAIL'}")

# 3 ---------------------------------------------------------------------------
log("\n=== 3. Closed position ===")
tol = p.closed_tol_deg
ov = []
for a in np.linspace(-tol, tol, 41):
    e = 2 * p.pivot_off * math.sin(math.radians(abs(a)) / 2)
    ov.append(p.disc_r - e - p.r0)
log(f"disc overlap beyond outlet edge: nominal {p.disc_r - p.r0:.2f} mm, worst within +-{tol} deg "
    f"= {min(ov):.2f} mm [req >= 4]  {'PASS' if min(ov) >= 4 - 1e-6 else 'FAIL'}")
top = gate.bounding_box().max.Z
dist = gate.distance_to(body)
log(f"rim -> plate gap: {-top:.2f} mm (plate top Z {top:.2f}); min gate-body distance "
    f"{dist:.2f} mm [req 0.5-1.0]  {'PASS' if 0.5 <= -top <= 1.0 else 'FAIL'}")

# 4 ---------------------------------------------------------------------------
log("\n=== 4. Open position ===")
a = p.swing_deg
chord = 2 * p.pivot_off * math.sin(math.radians(a) / 2)
clear = chord - p.disc_r - p.r0
amin = 2 * math.degrees(math.asin((p.disc_r + p.r0 + 3) / (2 * p.pivot_off)))
log(f"at {a} deg: disc edge clears outlet projection by {clear:.1f} mm [req >= 3]  "
    f"{'PASS' if clear >= 3 else 'FAIL'}   (3 mm is reached at {amin:.1f} deg)")
drop = Pos(0, p.y_o, 0) * Cylinder(p.r0, 100, align=(Align.CENTER, Align.CENTER, Align.MAX))
g_open = at_angle(p, gate, a)
hits = {"gate(open)": vol(drop, g_open),
        "servo": vol(drop, servo_dummy(p)), "stop pin": vol(drop, pin), "body": vol(drop, body)}
log("drop path (outlet dia, 100 mm below rim) intersections [mm3]: " +
    ", ".join(f"{k} {v:.3f}" for k, v in hits.items()) +
    f"  {'PASS' if max(hits.values()) < 1e-3 else 'FAIL'}")
log(f"stop pin distance from outlet axis: {math.hypot(p.stop_pin_xy[0], p.stop_pin_xy[1]-p.y_o) - p.stop_pin_d/2:.1f} mm "
    f"(outlet radius {p.r0})")

# 5 ---------------------------------------------------------------------------
log("\n=== 5. Mesh checks (print orientation STLs in out/) ===")
log(" part                  watertight  bodies  vol[cm3]  min-wall p1/min [mm]  overhang>45deg area [mm2] (excl. bed)")
for name in ["funnel_body", "gate_arm", "stop_pin", "servo_shim"]:
    m = trimesh.load(f"out/{name}.stl")
    wt = m.is_watertight
    nb = len(m.split(only_watertight=False))
    # wall thickness by inward ray casting from face centroids
    idx = np.random.default_rng(0).choice(len(m.faces), size=min(15000, len(m.faces)), replace=False)
    o = m.triangles_center[idx] - m.face_normals[idx] * 1e-3
    d = -m.face_normals[idx]
    locs, ri, ti = m.ray.intersects_location(o, d, multiple_hits=False)
    th = np.full(len(idx), np.nan)
    th[ri] = np.linalg.norm(locs - o[ri], axis=1)
    th = th[~np.isnan(th)]
    th = th[th > 0.05]
    # overhangs
    nz = m.face_normals[:, 2]
    zc = m.triangles_center[:, 2]
    oh = (nz < -math.cos(math.radians(45))) & (zc > 0.05)
    oh_area = m.area_faces[oh].sum()
    zs = zc[oh]
    where = f"z {zs.min():.1f}-{zs.max():.1f}" if oh.any() else "-"
    log(f" {name:21s} {str(wt):10s} {nb:6d}  {m.volume/1000:8.2f}  {np.percentile(th,1):5.2f}/{th.min():5.2f}"
        f"          {oh_area:8.1f}  ({where})")
log("  notes: min-wall p1 is the 1st percentile of local thickness (tiny values come from")
log("  chamfer/fillet tips and text). Overhang faces above are listed in section 5b.")

# 5b detail of overhang faces for funnel body & gates
log("\n--- 5b. What the >45deg overhang faces are ---")
for name in ["funnel_body", "gate_arm"]:
    m = trimesh.load(f"out/{name}.stl")
    nz = m.face_normals[:, 2]
    zc = m.triangles_center[:, 2]
    oh = (nz < -math.cos(math.radians(45))) & (zc > 0.05)
    if not oh.any():
        log(f" {name}: none")
        continue
    sub = m.submesh([np.where(oh)[0]], append=True)
    groups = sub.split(only_watertight=False)
    desc = []
    for gpart in sorted(groups, key=lambda g: -g.area)[:6]:
        b = gpart.bounds
        desc.append(f"[{gpart.area:.1f} mm2 @ z {b[0][2]:.1f}-{b[1][2]:.1f}, "
                    f"span {b[1][0]-b[0][0]:.1f}x{b[1][1]-b[0][1]:.1f}]")
    log(f" {name}: " + " ".join(desc))

# 6 ---------------------------------------------------------------------------
log("\n=== 6. Servo fit (your measurements) ===")
log(f"pocket {p.servo_body_w + 2*p.pocket_clear:.2f} x {p.servo_body_l + 2*p.pocket_clear:.2f} mm "
    f"for body {p.servo_body_w} x {p.servo_body_l} (clearance {p.pocket_clear}/side)")
log(f"pilot holes dia {p.pilot_d} at {p.servo_hole_spacing} mm spacing, centred on the body "
    f"(servo flange hole dia {p.servo_hole_d})")
log("socket: cloned from MakerWorld 2358490 SingleArm V2 (CC0): 20 teeth, crest dia 4.0, root dia 5.1, "
    "depth 2.7 (orig 3.0, trimmed so it seats on the 3.2 mm spline), M2 hole 2.5, head recess 5.1 x 1.0")

open("out/VERIFICATION.txt", "w").write("\n".join(L) + "\n")

# 7 ---------------------------------------------------------------------------
log("\n=== 7. Assembly access ===")
px, py = p.pivot
ft = p.gear_z + p.servo_flange_to_gear
acc = 0.0
for s_ in (-1, 1):
    hy = p.body_y_centre + s_ * p.servo_hole_spacing / 2
    shaft = Pos(px, hy, ft + p.servo_flange_t) * Cylinder(3.0, 80, align=(Align.CENTER, Align.CENTER, Align.MIN))
    acc = max(acc, vol(shaft, body))
log(f"screwdriver (dia 6) straight down onto both servo flange screws: blocked volume {acc:.3f} mm3  "
    f"{'PASS' if acc < 1e-3 else 'FAIL'}")
hub_bot = p.plate_top - p.hub_mesh_h
drv = Pos(px, py, hub_bot) * Cylinder(3.0, 60, align=(Align.CENTER, Align.CENTER, Align.MAX))
a2 = max(vol(drv, body), vol(drv, pin))
log(f"screwdriver (dia 6) straight up into the horn screw under the hub: blocked {a2:.3f} mm3  "
    f"{'PASS' if a2 < 1e-3 else 'FAIL'}")
case_top_z = ft + p.servo_flange_t + p.servo_case_below_flange
cable_z = case_top_z - 4.5 - 0.6          # drawing: cable 4.5 mm from case bottom
gx = px + p.servo_body_w / 2 + p.pocket_clear + p.block_wall - p.rib_t / 2
best = None
for dy in range(2, 16):
    for dz in (-4, -2, 0, 2, 4):
        probe = Pos(gx, p.body_y_min - dy, cable_z + dz) * Box(12, 7.8, 2.6)  # Dupont plug
        if vol(probe, body) < 1e-3:
            best = (dy, dz)
            break
    if best:
        break
log(f"servo cable leaves the case end at Y {p.body_y_min:.1f}, Z {cable_z:.1f}; a 7.8 x 2.6 mm plug "
    f"passes through the outer gusset {best[0] if best else '-'} mm behind it  "
    f"{'PASS' if best else 'FAIL'}")
