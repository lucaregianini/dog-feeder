"""Lay every part out on ONE build plate (separate objects) -> out/plate_all.3mf
Uses the print-oriented STLs written by feeder.py.  Bed default 256 x 256."""
import sys
import numpy as np
import trimesh

BED = float(sys.argv[1]) if len(sys.argv) > 1 else 256.0
GAP = 6.0
# (name, x, y) = min corner of each part's footprint on the plate
rows = [["funnel_body", "gate_arm"], ["stop_pin", "servo_shim"]]

meshes, placed = {}, []
y = 0.0
for row in rows:
    x, row_h = 0.0, 0.0
    for n in row:
        m = trimesh.load(f"out/{n}.stl")
        (x0, y0, z0), (x1, y1, _) = m.bounds
        m.apply_translation([x - x0, y - y0, -z0])
        meshes[n] = m
        x += (x1 - x0) + GAP
        row_h = max(row_h, y1 - y0)
    y += row_h + GAP

allb = np.array([m.bounds for m in meshes.values()])
lo, hi = allb[:, 0].min(0), allb[:, 1].max(0)
shift = [(BED - (hi[0] - lo[0])) / 2 - lo[0], (BED - (hi[1] - lo[1])) / 2 - lo[1], 0]
scene = trimesh.Scene()
for n, m in meshes.items():
    m.apply_translation(shift)
    scene.add_geometry(m, node_name=n, geom_name=n)
size = hi - lo
print(f"plate footprint {size[0]:.0f} x {size[1]:.0f} mm on a {BED:.0f} mm bed "
      f"-> {'fits' if size[0] <= BED - 4 and size[1] <= BED - 4 else 'DOES NOT FIT'}")
scene.export("out/plate_all.3mf")
trimesh.util.concatenate(list(meshes.values())).export("out/plate_all.stl")
