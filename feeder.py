"""
SG90-gated dog-feeder funnel -- parametric model (build123d).

Coordinate system (assembly / "in use"):
  X  along the wall (servo side = +X)
  Y  out of the wall (wall surface = Y 0, backplate occupies Y 0..bp_t)
  Z  up.  Z = 0 is the DATUM: the flat bottom plane of funnel_body
      (spout rim, servo block, backplate edge, webs all end here).
  The outlet axis is the vertical line X = 0, Y = y_o.
  The gate plate slides in the slot just below the datum (Z < 0);
  everything of the body is above it.  Nothing but the gate plate, the
  servo hub and the stop pin ever goes below the datum.

Run:  python feeder.py        -> writes STL + STEP into ./out
"""
from __future__ import annotations

import math
import numpy as np
from dataclasses import dataclass, field, asdict

from build123d import (
    Align, Axis, Box, Circle, Cylinder, Cone, Line, Plane, Polygon, Pos, Rot,
    ThreePointArc, Text, Compound, Solid,
    extrude, fillet, make_face, make_hull, revolve, offset, export_stl,
    export_step, Location, Mode,
)

# ============================================================================
# PARAMETERS  -- every dimension lives here (mm / degrees)
# ============================================================================
@dataclass
class Params:
    # ---- SG90 servo: measured by hand (2026-09-29) on top of the vendor
    #      drawing (case 24.0, flange bottom 17.0, gear top 28.0, spline 3.2) ---
    servo_body_l: float = 22.5       # body length (along flanges)
    servo_body_w: float = 11.8       # body width
    servo_shaft_off: float = 5.9     # shaft centre -> nearest body end
    servo_flange_len: float = 32.2   # overall length incl. flanges
    servo_flange_t: float = 2.5      # flange thickness
    servo_hole_spacing: float = 27.6 # flange hole centre spacing
    servo_hole_d: float = 2.0        # flange hole diameter (info only)
    # heights measured from the flange face that points at the output shaft
    # ("flange top" when the servo stands shaft-up)
    servo_flange_to_gear: float = 8.5    # flange top -> top of gear housing
    servo_flange_to_case: float = 4.5    # flange top -> top of rectangular case
    servo_case_below_flange: float = 17.0  # flange bottom -> case bottom
    servo_spline_len: float = 3.2    # gear-housing top -> spline tip
    servo_spline_od: float = 4.6
    servo_boss2_d: float = 5.0       # small secondary gear bump
    servo_boss2_off: float = 6.3     # its centre, from shaft towards body

    # ---- spline socket (measured from MakerWorld "sg90 servo arm" mesh) ----
    spline_teeth: int = 24           # reference arm = 24 (15 deg pitch)
    spline_r_crest: float = 2.172    # socket tooth crest radius (innermost)
    spline_r_root: float = 2.662     # socket tooth root radius (outermost)
    spline_offset: float = 0.00      # extra radial clearance vs reference
    socket_tip_clear: float = 0.15   # spline tip -> socket floor
    socket_mouth_chamfer: float = 0.4
    hub_gap: float = 0.5             # hub top face -> servo gear housing (>=0.5)
    hub_d: float = 7.5               # cloned CC0 hub (MakerWorld 2358490, SingleArm V2)
    hub_mesh: str = "ref/servo_hub_v2_cc0.stl"  # z 0..hub_mesh_h, socket mouth on top
    hub_mesh_h: float = 4.7          # 5.0 original, socket trimmed 0.3 (3.2 spline)
    hub_mouth_chamfer: float = 0.3
    # ---- v3 head (2026-10-03): parametric 20T socket, no bridge -------------
    hub_style: str = "param"         # "param" (v3) or "clone" (v1/v2 mesh)
    h20_teeth: int = 20
    h20_r_crest: float = 2.014       # measured from the CC0 hub
    h20_r_root: float = 2.555
    h20_clear: float = 0.05          # extra radial clearance (v2 print was too tight)
    h20_depth: float = 2.4           # straight toothed depth (shaft seats at ~2.7)
    h20_mouth: float = 0.5           # 45 deg lead-in at the socket mouth
    h20_screw_d: float = 2.5
    h20_cbore_d: float = 5.2         # horn-screw head recess
    h20_cb_floor: float = 4.6        # mouth -> recess floor
    h20_floor_t: float = 1.2         # recess depth (below the floor)
    h20_hub_d: float = 8.5
    hub_floor: float = 1.2           # material between socket and counterbore
    screw_hole_d: float = 2.3        # M2 retention screw clearance
    screw_cbore_d: float = 4.4
    screw_cbore_depth: float = 1.0

    # ---- stock horn (fallback gate); defaults = reference single arm -------
    horn_hub_d: float = 8.0
    horn_total_h: float = 4.06
    horn_arm_t: float = 2.1
    horn_tip_r: float = 1.05
    horn_len: float = 19.0           # centre -> tip end
    horn_gear_gap: float = 0.5       # horn hub top -> gear housing
    horn_screw_radii: tuple = (8.7, 15.05)   # which horn holes to use
    horn_screw_d: float = 2.2        # M2 clearance in gate plate

    # ---- hopper -------------------------------------------------------------
    # v2 (2026-09-30): v1's 29 mm outlet arched with 13 mm kibble.  Outlet is
    # now ~4.3x the kibble size and the cone steeper (20 deg) for mass flow.
    outlet_d: float = 66.0           # v2b: 5x the 13 mm kibble
    spout_h: float = 5.0             # straight spout above the rim
    cone_half_angle: float = 20.0    # from vertical
    hopper_top_d: float = 80.0       # inner diameter of cylindrical part
    hopper_h: float = 85.0           # rim (datum) -> top edge (~400 mL)
    fillet_spout_cone: float = 10.0  # internal transition radii
    fillet_cone_cyl: float = 20.0
    wall_t: float = 1.25             # = 3 perimeters of 0.42 mm

    # ---- backplate ---------------------------------------------------------
    bp_t: float = 2.0
    bp_min_h: float = 95.0
    bp_corner_r: float = 8.0
    bp_half_w: float = 33.0          # main plate half width (66 wide)
    bp_margin_right: float = 3.0     # beyond servo block on the +X side
    tape_recess: float = 0.0
    tape_recess_inset: float = 2.0
    hopper_wall_gap: float = 20.0    # v2: hopper stands 20 mm off the backplate
    rib_xs: tuple = (-28.0, 0.0, 28.0)  # standoff ribs
    rib_t: float = 2.0
    ear_top: float = 84.0            # servo-side backplate ear height

    # ---- handedness ---------------------------------------------------------
    mirror: bool = True              # v2: servo on the RIGHT (seen from the room)

    # ---- gate / kinematics -----------------------------------------------------
    pivot_off: float = 60.0          # P: outlet axis -> servo shaft (along +X)
    gate_gap: float = 0.9            # rim -> plate top (shim down if bigger)
    shim_t: float = 0.6              # optional flange shims (raise servo)
    plate_t: float = 1.6
    overlap_min: float = 4.0         # disc beyond outlet radius, guaranteed
    closed_tol_deg: float = 2.0      # overlap still >= min within +-this
    swing_deg: float = 89.0          # closed -> open (slider 1 -> 100)
    arm_w: float = 12.0
    rib_w: float = 2.5
    rib_h: float = 3.0
    disc_chamfer: float = 0.6        # top-edge chamfer (spatula edge)

    # ---- hard stop (closed side) ---------------------------------------------
    stop_overtravel_deg: float = 2.0  # stop contact past nominal closed
    stop_pin_d: float = 2.8           # printed pin (or M3 screw into 2.8 hole)
    stop_hole_d: float = 3.0
    stop_pin_below: float = 3.25      # protrusion below datum
    stop_lug_d: float = 7.5
    stop_lug_h: float = 10.0

    # ---- servo block -------------------------------------------------------
    pocket_clear: float = 0.25        # per side
    block_wall: float = 4.0
    pilot_d: float = 1.7
    pilot_depth: float = 7.0
    web_t: float = 3.0
    gusset_h: float = 72.0

    # ---- cable clips -----------------------------------------------------------
    clip_z: tuple = ()               # wall cable clips (off: cable exits sideways)
    clip_h: float = 8.0
    cable_slot_w: float = 4.8        # passes a 3-pin Dupont plug turned upright
    cable_slot_h: float = 10.5
    cable_slot_yz: tuple = (None, 24.0)  # (unused in v2: cable exits via a gusset diamond)
    gusset_diamond: float = 20.0
    # ---- lightening lattice (v2b) ---------------------------------------------
    lat_s: float = 12.0              # diamond diagonal
    lat_w: float = 2.4               # web between diamonds
    rib_margin: float = 3.0          # solid edge kept along ribs/gusset
    bp_lattice: bool = True
    bp_pad_h: float = 18.0           # solid tape pads at top and bottom of backplate
    bp_ear_pad: float = 12.0         # solid pad at the top of the servo ear
    bp_strip_half: float = 4.5       # solid strip half-width under each rib/gusset
    bp_border: float = 4.0
    bp_slot_max_w: float = 16.0      # backplate slot width limit
    bp_slot_web: float = 3.0
    block_window: bool = True        # lightening window in servo block

    # ---- lid ---------------------------------------------------------------
    lid_t: float = 1.6
    lid_plug_depth: float = 6.0
    lid_plug_wall: float = 1.2
    lid_clear: float = 0.3
    lid_tab_len: float = 10.0
    lid_tab_w: float = 20.0

    # ---- fit-test coupon ----------------------------------------------------
    coupon_teeth: tuple = (24, 21)
    coupon_offsets: tuple = (0.00, 0.05, 0.10)

    # =================== derived values ======================================
    @property
    def r0(self):  # outlet radius
        return self.outlet_d / 2

    @property
    def r1(self):
        return self.hopper_top_d / 2

    @property
    def y_o(self):  # outlet axis Y
        return self.bp_t + self.hopper_wall_gap + self.r1 + self.wall_t

    @property
    def pivot(self):
        return (self.pivot_off, self.y_o)

    @property
    def plate_top(self):
        return -self.gate_gap

    @property
    def plate_bot(self):
        return self.plate_top - self.plate_t

    @property
    def gear_z(self):  # servo gear-housing face (points down)
        return self.plate_top + self.hub_gap

    @property
    def shelf_top(self):  # flange face rests here
        return self.gear_z + self.servo_flange_to_gear

    @property
    def socket_depth(self):
        return self.servo_spline_len - self.hub_gap + self.socket_tip_clear

    @property
    def hub_h(self):
        return self.socket_depth + self.hub_floor + self.screw_cbore_depth

    @property
    def disc_r(self):
        e = 2 * self.pivot_off * math.sin(math.radians(self.closed_tol_deg) / 2)
        return self.r0 + self.overlap_min + e

    @property
    def body_y_min(self):  # servo body extends towards the wall
        return self.y_o - (self.servo_body_l - self.servo_shaft_off)

    @property
    def body_y_max(self):
        return self.y_o + self.servo_shaft_off

    @property
    def body_y_centre(self):
        return (self.body_y_min + self.body_y_max) / 2

    @property
    def stop_pin_xy(self):
        px, py = self.pivot
        phi = math.radians(180 + self.stop_overtravel_deg)
        cx, cy = px + self.pivot_off * math.cos(phi), py + self.pivot_off * math.sin(phi)
        d = self.disc_r + self.stop_pin_d / 2
        return (cx + d * -math.sin(phi), cy + d * math.cos(phi))


# ============================================================================
# helpers
# ============================================================================
def hopper_profile_pts(p: Params, t: float = 0.0):
    """Key points of the (inner, t=0) or offset (outer, t=wall) profile.
    Returns list of ('L', a, b) / ('A', a, mid, b) segments in (r, z)."""
    a = math.radians(p.cone_half_angle)
    r0, r1, hs, R1, R2 = p.r0, p.r1, p.spout_h, p.fillet_spout_cone, p.fillet_cone_cyl
    c1 = (r0 + R1, hs)
    ra = R1 - t  # arc 1 bends outward: centre outside -> smaller outer radius
    s1 = (c1[0] - ra, hs)
    m1 = (c1[0] - ra * math.cos(a / 2), hs + ra * math.sin(a / 2))
    e1 = (c1[0] - ra * math.cos(a), hs + ra * math.sin(a))
    # arc 2 centre (inner coordinates)
    e1i = (c1[0] - R1 * math.cos(a), hs + R1 * math.sin(a))
    s2i_r = r1 - R2 + R2 * math.cos(a)
    dz = (s2i_r - e1i[0]) / math.tan(a)
    c2 = (r1 - R2, e1i[1] + dz + R2 * math.sin(a))
    rb = R2 + t
    s2 = (c2[0] + rb * math.cos(a), c2[1] - rb * math.sin(a))
    m2 = (c2[0] + rb * math.cos(a / 2), c2[1] - rb * math.sin(a / 2))
    e2 = (c2[0] + rb, c2[1])
    top = (r1 + t, p.hopper_h)
    return [("L", (r0 + t, 0.0), s1), ("A", s1, m1, e1), ("L", e1, s2),
            ("A", s2, m2, e2), ("L", e2, top)]


def _edges(segs):
    out = []
    for s in segs:
        if s[0] == "L":
            out.append(Line(s[1], s[2]))
        else:
            out.append(ThreePointArc(s[1], s[2], s[3]))
    return out


def _rev(segs_closed):
    face = make_face(_edges(segs_closed))
    return revolve(Plane.XZ * face, Axis.Z)


def hopper_shell(p: Params):
    inner = hopper_profile_pts(p, 0)
    outer = hopper_profile_pts(p, p.wall_t)
    rev_outer = [(s[0],) + tuple(reversed(s[1:])) for s in reversed(outer)]
    segs = inner + [("L", inner[-1][-1], outer[-1][-1])] + rev_outer + \
        [("L", outer[0][1], inner[0][1])]
    return Pos(0, p.y_o, 0) * _rev(segs)


def hopper_cavity(p: Params, z_top=None, z_bot=0.0):
    """Solid of the inside of the hopper (for subtraction / volume)."""
    inner = hopper_profile_pts(p, 0)
    H = p.hopper_h
    segs = [("L", (0.0, 0.0), inner[0][1])] + inner + \
        [("L", inner[-1][-1], (0.0, H)), ("L", (0.0, H), (0.0, 0.0))]
    cav = _rev(segs)
    # extend a little below/above so boolean cuts are clean
    ext = Cylinder(p.r0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
    cav = cav + ext + Pos(0, 0, H) * Cylinder(p.r1, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if z_top is not None or z_bot > 0:
        zt = H if z_top is None else z_top
        cav = cav & Pos(0, 0, z_bot) * Box(400, 400, zt - z_bot, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Pos(0, p.y_o, 0) * cav


def outer_radius_at(p: Params, z):
    """Outer radius of hopper wall at height z (numeric, for rib placement)."""
    segs = hopper_profile_pts(p, p.wall_t)
    best = None
    for s in segs:
        pts = [s[1], s[-1]]
        (ra, za), (rb, zb) = pts
        if min(za, zb) <= z <= max(za, zb) and zb != za:
            best = ra + (rb - ra) * (z - za) / (zb - za)
    return best


def diamond_lattice(allowed, u0, u1, v0, v1, s, w):
    """Centres of a staggered lattice of diamonds (diagonal s, web w between
    neighbours) whose outline lies entirely where allowed(u, v) is True.
    Diamonds have 45-degree sides, so they print upright without supports."""
    a = s + w * math.sqrt(2)
    h = s / 2
    probe = [(0, 0), (h, 0), (-h, 0), (0, h), (0, -h),
             (h / 2, h / 2), (-h / 2, h / 2), (h / 2, -h / 2), (-h / 2, -h / 2)]
    best = []
    n = 8   # try n x n grid offsets, keep the one that fits the most diamonds
    for iu in range(n):
        for iv in range(n):
            out = []
            for stag in (0.0, 0.5):
                v = v0 + (stag + iv / n) * a
                while v <= v1:
                    u = u0 + (stag + iu / n) * a
                    while u <= u1:
                        if all(allowed(u + du, v + dv) for du, dv in probe):
                            out.append((u, v))
                        u += a
                    v += a
            if len(out) > len(best):
                best = out
    return best


def _cut_all(solid, cutters):
    for c in cutters:
        solid = solid - c
    return solid


def socket_profile(teeth, r_crest, r_root):
    pts = []
    for k in range(teeth):
        a0 = 2 * math.pi * k / teeth
        a1 = 2 * math.pi * (k + 0.5) / teeth
        pts.append((r_crest * math.cos(a0), r_crest * math.sin(a0)))
        pts.append((r_root * math.cos(a1), r_root * math.sin(a1)))
    return Polygon(*pts, align=None)


def spline_hub(p: Params, teeth=None, off=None):
    """Hub in LOCAL coords: socket mouth at z=0, hub extends to z=-hub_h."""
    teeth = p.spline_teeth if teeth is None else teeth
    off = p.spline_offset if off is None else off
    hub = Cylinder(p.hub_d / 2, p.hub_h, align=(Align.CENTER, Align.CENTER, Align.MAX))
    sock = extrude(socket_profile(teeth, p.spline_r_crest + off, p.spline_r_root + off),
                   amount=-p.socket_depth)
    ch = p.socket_mouth_chamfer
    mouth = Cone(p.spline_r_root + off + ch, p.spline_r_root + off, ch,
                 align=(Align.CENTER, Align.CENTER, Align.MAX))
    hole = Cylinder(p.screw_hole_d / 2, p.hub_h + 1, align=(Align.CENTER, Align.CENTER, Align.MAX))
    cb = Pos(0, 0, -p.hub_h) * Cylinder(p.screw_cbore_d / 2, p.screw_cbore_depth,
                                        align=(Align.CENTER, Align.CENTER, Align.MIN))
    return hub - sock - mouth - hole - cb


# ============================================================================
# parts
# ============================================================================
def funnel_body(p: Params):
    H = p.hopper_h
    px, py = p.pivot
    body = hopper_shell(p)

    # --- backplate -------------------------------------------------------------
    blk_x0 = px - p.servo_body_w / 2 - p.pocket_clear - p.block_wall
    blk_x1 = px + p.servo_body_w / 2 + p.pocket_clear + p.block_wall
    xl = -p.bp_half_w
    xr = blk_x1 + p.bp_margin_right
    bp_w = xr - xl
    xm = p.bp_half_w
    Hb = max(H, p.bp_min_h)               # tape area >= 60 x 110
    main = Pos((xl + xm) / 2, p.bp_t / 2, Hb / 2) * Box(xm - xl, p.bp_t, Hb)
    main = fillet(main.edges().filter_by(Axis.Y), p.bp_corner_r)
    ear = Pos((xm - 12 + xr) / 2, p.bp_t / 2, p.ear_top / 2) * Box(xr - xm + 12, p.bp_t, p.ear_top)
    ear = fillet(ear.edges().filter_by(Axis.Y), p.bp_corner_r)
    bp = main + ear
    if p.bp_lattice:
        # solid where it matters: tape pads (top + bottom bands), strips under
        # the ribs / gusset, a border; tall 45-degree-pointed slots in between
        gx_ = blk_x1 - p.rib_t / 2
        B, S, pad, web = p.bp_border, p.bp_strip_half, p.bp_pad_h, p.bp_slot_web
        excl = sorted([(sx - S, sx + S) for sx in list(p.rib_xs) + [gx_]])
        edges = [xl + B] + [e for iv in excl for e in iv] + [xr - B]
        bays = [(edges[k], edges[k + 1]) for k in range(0, len(edges), 2)]
        split = xm - B                       # main plate (full height) | ear
        cuts = []
        for a0, a1 in bays:
            for b0, b1, ztop in ((a0, min(a1, split), Hb - pad),
                                 (max(a0, split), a1, p.ear_top - p.bp_ear_pad)):
                g = b1 - b0
                if g < 8:
                    continue
                n = max(1, int((g + web) // (p.bp_slot_max_w + web)))
                w = (g - (n - 1) * web) / n
                for k in range(n):
                    xc = b0 + w / 2 + k * (w + web)
                    z0, z1 = pad, ztop
                    if z1 - z0 < w + 4:
                        continue
                    hexa = Polygon((xc - w / 2, z0 + w / 2), (xc, z0), (xc + w / 2, z0 + w / 2),
                                   (xc + w / 2, z1 - w / 2), (xc, z1), (xc - w / 2, z1 - w / 2),
                                   align=None)
                    cuts.append(Pos(0, -1, 0) * extrude(Plane.XZ * hexa, amount=-(p.bp_t + 2)))
        bp = _cut_all(bp, cuts)
    if p.tape_recess > 0:
        rw, rh = (xm - xl) - 2 * p.tape_recess_inset, Hb - 2 * p.tape_recess_inset
        rec = Pos((xl + xm) / 2, p.tape_recess / 2 - 0.01, Hb / 2) * Box(rw, p.tape_recess + 0.02, rh)
        rec = fillet(rec.edges().filter_by(Axis.Y), p.bp_corner_r - p.tape_recess_inset + 1)
        bp = bp - rec
    body = body + bp

    # --- gussets between backplate and hopper ------------------------------------
    for xr_ in p.rib_xs:
        # height where the hopper's outer radius reaches |x|
        z_meet = next(z for z in [i * 0.5 for i in range(int(H * 2))]
                      if (outer_radius_at(p, z) or 0) >= abs(xr_) + 1)
        y1 = max(p.bp_t, p.y_o - z_meet)
        pts = [(p.bp_t - 0.5, H), (p.bp_t - 0.5, 0), (y1, 0), (p.y_o, z_meet), (p.y_o, H)]
        rib = extrude(Plane.YZ * Polygon(*pts, align=None), amount=p.rib_t / 2, both=True)
        # lightening lattice, kept rib_margin clear of backplate, hopper and edges
        m_ = p.rib_margin

        def ok_rib(y, z, xr_=xr_, y1=y1, z_meet=z_meet):
            if not (m_ <= z <= H - m_ and y >= p.bp_t + m_):
                return False
            ro = outer_radius_at(p, z) or (p.r1 + p.wall_t)
            y_h = p.y_o - math.sqrt(max(ro ** 2 - xr_ ** 2, 0.0))
            if y > min(y_h, p.y_o) - m_:
                return False
            z_edge = 0.0 if y <= y1 or p.y_o <= y1 else z_meet * (y - y1) / (p.y_o - y1)
            return z >= z_edge + m_
        cut = [Pos(0, u, v) * Rot(45, 0, 0) * Box(6, p.lat_s / math.sqrt(2), p.lat_s / math.sqrt(2))
               for u, v in diamond_lattice(ok_rib, p.bp_t, p.y_o, 0, H, p.lat_s, p.lat_w)]
        rib = _cut_all(rib, cut)
        body = body + Pos(xr_, 0, 0) * rib

    # --- servo block (flanges rest on its top, body through the pocket) --------
    blk_y0 = p.bp_t - 0.5
    blk_y1 = p.body_y_centre + p.servo_flange_len / 2 + 2.0
    blk = Pos((blk_x0 + blk_x1) / 2, (blk_y0 + blk_y1) / 2, p.shelf_top / 2) * \
        Box(blk_x1 - blk_x0, blk_y1 - blk_y0, p.shelf_top)
    body = body + blk
    # outer gusset above the block (peel resistance)
    gx = blk_x1 - p.rib_t / 2
    g_len = min(p.gusset_h, blk_y1 - p.bp_t)
    g = extrude(Plane.YZ * Polygon((p.bp_t - 0.5, p.shelf_top), (p.bp_t + g_len, p.shelf_top),
                                   (p.bp_t - 0.5, p.shelf_top + g_len), align=None),
                amount=p.rib_t / 2, both=True)
    body = body + Pos(gx, 0, 0) * g
    # cable exit: one 20 mm diamond right behind the servo's cable end, plus a
    # lightening lattice in the rest of the gusset
    y0g, z0g, L = p.bp_t - 0.5, p.shelf_top, g_len
    cs = p.gusset_diamond
    cyc, czc = p.body_y_min - 8.0, p.cable_slot_yz[1]
    body = body - Pos(gx, cyc, czc) * Rot(45, 0, 0) * Box(6, cs / math.sqrt(2), cs / math.sqrt(2))
    m_ = p.rib_margin

    def ok_g(y, z):
        if y < y0g + m_ or z < z0g + m_ or (y - y0g) + (z - z0g) > L - m_ * 1.5:
            return False
        return abs(y - cyc) + abs(z - czc) > cs / 2 + p.lat_w + 1   # keep clear of cable hole
    cut = [Pos(gx, u, v) * Rot(45, 0, 0) * Box(6, p.lat_s / math.sqrt(2), p.lat_s / math.sqrt(2))
           for u, v in diamond_lattice(ok_g, y0g, y0g + L, z0g, z0g + L, p.lat_s, p.lat_w)]
    body = _cut_all(body, cut)
    # web block <-> spout
    web = Pos((blk_x0 + 0) / 2, p.y_o, p.shelf_top / 2) * Box(blk_x0, p.web_t, p.shelf_top)
    body = body + web

    # --- closed-side stop lug ---------------------------------------------------------
    sx_, sy_ = p.stop_pin_xy
    lug = Pos(sx_, sy_, 0) * Cylinder(p.stop_lug_d / 2, p.stop_lug_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # web from lug to spout, pointing at the outlet axis
    ang = math.degrees(math.atan2(p.y_o - sy_, 0 - sx_))
    dist = math.hypot(sx_, p.y_o - sy_)
    lweb = Pos(sx_, sy_, 0) * Rot(0, 0, ang) * Box(dist, p.web_t, p.stop_lug_h,
                                                   align=(Align.MIN, Align.CENTER, Align.MIN))
    body = body + lug + lweb

    # --- cable clips on the backplate (C-channel, opening towards +Y) -------------
    for zc in p.clip_z:
        if zc + p.clip_h > H - 3:
            continue
        cx = px
        # 45-degree sloped underside so the clip prints without support
        outer = Pos(cx, 0, 0) * extrude(Plane.YZ * Polygon(
            (p.bp_t - 0.5, zc - 4.2), (p.bp_t + 4.2, zc + 0.5), (p.bp_t + 4.2, zc + p.clip_h),
            (p.bp_t - 0.5, zc + p.clip_h), align=None), amount=3.5, both=True)
        inner = Pos(cx, p.bp_t + 1.4, zc - 6) * Box(4.6, 2.8, p.clip_h + 7, align=(Align.CENTER, Align.CENTER, Align.MIN))
        slot = Pos(cx, p.bp_t + 3.5, zc - 6) * Box(1.8, 3.0, p.clip_h + 7, align=(Align.CENTER, Align.CENTER, Align.MIN))
        body = body + outer - inner - slot

    # --- subtract everything that must be empty -------------------------------------
    body = body - hopper_cavity(p)
    pocket = Pos(px, (p.body_y_min + p.body_y_max) / 2, p.shelf_top / 2) * \
        Box(p.servo_body_w + 2 * p.pocket_clear,
            p.servo_body_l + 2 * p.pocket_clear, p.shelf_top + 2)
    body = body - pocket
    if p.block_window:  # lightening window between backplate and the servo
        wy0 = p.bp_t + 2.5
        wy1 = p.body_y_centre - p.servo_hole_spacing / 2 - 2.5
        if wy1 - wy0 > 3:
            body = body - Pos(px, (wy0 + wy1) / 2, p.shelf_top / 2) * Box(
                blk_x1 - blk_x0 - 5, wy1 - wy0, p.shelf_top + 2)
    for s in (-1, 1):
        hy = p.body_y_centre + s * p.servo_hole_spacing / 2
        body = body - Pos(px, hy, p.shelf_top) * Cylinder(
            p.pilot_d / 2, p.pilot_depth, align=(Align.CENTER, Align.CENTER, Align.MAX))
    # stop-pin hole (blind, from the bottom)
    body = body - Pos(sx_, sy_, -0.1) * Cylinder(p.stop_hole_d / 2, p.stop_lug_h - 2,
                                                 align=(Align.CENTER, Align.CENTER, Align.MIN))
    # trim anything that went above the rim or below the datum
    body = body & Pos(0, 100, max(H, p.bp_min_h) / 2) * Box(600, 400, max(H, p.bp_min_h))
    return body


def _gate_plate_outline(p: Params, pivot_end_r):
    px, py = p.pivot
    disc = Pos(0, py) * Circle(p.disc_r)
    arm = Pos((px) / 2, py) * _rect(px, p.arm_w)
    end = Pos(px, py) * Circle(pivot_end_r)
    return disc + arm + end


def _rect(w, h):
    from build123d import Rectangle
    return Rectangle(w, h)


def _gate_common(p: Params, pivot_end_r):
    """Plate (disc + arm), rib underneath, disc top edge chamfered."""
    px, py = p.pivot
    plate = Pos(0, 0, p.plate_bot) * extrude(_gate_plate_outline(p, pivot_end_r), amount=p.plate_t)
    # chamfer the top edge of the disc (arc edges on top face with disc radius)
    top_edges = plate.edges().filter_by_position(Axis.Z, p.plate_top - 0.01, p.plate_top + 0.01)
    arc_edges = [e for e in top_edges
                 if e.geom_type.name == "CIRCLE" and abs(e.radius - p.disc_r) < 0.01]
    if arc_edges:
        from build123d import chamfer
        plate = chamfer(arc_edges, p.disc_chamfer)
    # stiffening ribs underneath: along the arm right through the disc, plus a
    # cross rib under the disc (v2 disc is ~68 mm across)
    x0 = -p.disc_r * 0.8
    rib = Pos((x0 + px) / 2, py, p.plate_bot) * Box(
        px - x0, p.rib_w, p.rib_h, align=(Align.CENTER, Align.CENTER, Align.MAX))
    cross = Pos(0, py, p.plate_bot) * Box(
        p.rib_w, 1.6 * p.disc_r, p.rib_h, align=(Align.CENTER, Align.CENTER, Align.MAX))
    return plate + rib + cross


def _hub_envelope(p: Params, r=None, h=None):
    px, py = p.pivot
    return Pos(px, py, p.plate_top + 0.01) * Cylinder(
        (r or p.hub_d / 2), (h or p.hub_mesh_h) + 0.02, align=(Align.CENTER, Align.CENTER, Align.MAX))


def gate_arm(p: Params):
    """B-rep gate for checks/renders: the hub is a solid envelope cylinder.
    The printable part (with the cloned splined hub) is gate_arm_mesh()."""
    if p.hub_style == "param":
        px, py = p.pivot
        g = _gate_common(p, p.h20_hub_d / 2 + 2.5)
        g = g - Pos(px, py, p.plate_top + 0.01) * Cylinder(
            p.h20_hub_d / 2 - 0.1, 20, align=(Align.CENTER, Align.CENTER, Align.MAX))
        return g + Pos(px, py, p.plate_top) * hub20(p)
    g = _gate_common(p, p.hub_d / 2 + 2.5)
    return g - _hub_envelope(p, p.hub_d / 2 - 0.15, 20) + _hub_envelope(p)


def gate_arm_mesh(p: Params, print_orient=True):
    """Plate + rib (B-rep) fused with the cloned CC0 servo hub mesh."""
    import os, tempfile
    import trimesh
    px, py = p.pivot
    g = _gate_common(p, p.hub_d / 2 + 2.5) - _hub_envelope(p, p.hub_d / 2 - 0.15, 20)
    tmp = os.path.join(tempfile.mkdtemp(), "g.stl")
    export_stl(g, tmp, tolerance=0.01, angular_tolerance=0.1)
    plate = trimesh.load(tmp)
    here = os.path.dirname(os.path.abspath(__file__))
    hub = trimesh.load(os.path.join(here, p.hub_mesh))
    hub.apply_translation([px, py, p.plate_top - p.hub_mesh_h])
    m = trimesh.boolean.union([plate, hub], engine="manifold")
    ch = p.hub_mouth_chamfer
    if ch > 0:  # lead-in at the socket mouth (counters elephant foot)
        h = 2.56 + ch + 1.0  # 45-deg cone, apex below the mouth
        cone = trimesh.creation.cone(radius=h, height=h, sections=96)
        cone.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
        cone.apply_translation([px, py, p.plate_top + 1.0])
        slab = trimesh.creation.box(extents=[20, 20, ch + 1.0])  # keep only top ch mm
        slab.apply_translation([px, py, p.plate_top - ch + (ch + 1.0) / 2])
        cut = trimesh.boolean.intersection([cone, slab], engine="manifold")
        m = trimesh.boolean.difference([m, cut], engine="manifold")
    if print_orient:
        m.apply_translation([-px, -py, -p.plate_top])
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
        m.apply_translation([0, 0, -m.bounds[0][2]])
    return m


def hub20(p: Params):
    """v3 hub, LOCAL coords: socket mouth at z=0, hub hangs down to -h.
    Socket: 20 narrow inward teeth (profile measured from the CC0 hub) with
    clearance; straight part h20_depth, then a 45-deg conical relief (no flat
    bridge to sag into the socket), M2 hole, head recess from below."""
    c = p.h20_clear
    rc, rr = p.h20_r_crest + c, p.h20_r_root + c
    n = p.h20_teeth
    pitch = 360.0 / n
    pts = []
    for k in range(n):
        a0 = k * pitch
        for da, r in ((-1.0, rc), (1.0, rc), (5.0, rr), (13.0, rr)):   # per 18 deg
            a = math.radians(a0 + da * pitch / 18.0)
            pts.append((r * math.cos(a), r * math.sin(a)))
    h = p.h20_cb_floor + p.h20_floor_t
    hub = Cylinder(p.h20_hub_d / 2, h, align=(Align.CENTER, Align.CENTER, Align.MAX))
    sock = extrude(Polygon(*pts, align=None), amount=-p.h20_depth - 0.01)
    # Cone(bottom_r, top_r, h): the mouth is at the TOP (z=0), widest there
    mouth = Cone(rr, rr + p.h20_mouth, p.h20_mouth, align=(Align.CENTER, Align.CENTER, Align.MAX))
    rs = p.h20_screw_d / 2
    # relief narrows going deeper (down): widest (rr) at its top, rs at its bottom
    relief = Pos(0, 0, -p.h20_depth) * Cone(rs, rr, rr - rs, align=(Align.CENTER, Align.CENTER, Align.MAX))
    hole = Cylinder(rs, h + 2, align=(Align.CENTER, Align.CENTER, Align.MAX))
    cb = Pos(0, 0, -h - 0.01) * Cylinder(p.h20_cbore_d / 2, p.h20_floor_t + 0.01,
                                        align=(Align.CENTER, Align.CENTER, Align.MIN))
    return hub - sock - mouth - relief - hole - cb


def horn_outline(p: Params, grow=0.0):
    hub = Circle(p.horn_hub_d / 2 + grow)
    tip = Pos(p.horn_len - p.horn_tip_r, 0) * Circle(p.horn_tip_r + grow)
    return make_hull((hub + tip).edges())


def horn_arm_top_z(p: Params):
    return p.gear_z - p.horn_gear_gap - (p.horn_total_h - p.horn_arm_t)


def gate_arm_stockhorn(p: Params):
    px, py = p.pivot
    hole_r = p.horn_hub_d / 2 + 0.4
    g = _gate_common(p, hole_r + 3.5)
    # the horn arm points from the pivot towards the disc (-X)
    place = Location((px, py, 0), (0, 0, 180))
    # remove rib where the horn lives
    g = g - place * Pos(0, 0, p.plate_bot) * extrude(horn_outline(p, 1.6), amount=-10)
    # recess in plate underside so the plate top ends up at -gate_gap
    rec_depth = max(0.0, horn_arm_top_z(p) - p.plate_bot) + 0.2
    g = g - place * Pos(0, 0, p.plate_bot - 5) * extrude(horn_outline(p, 0.3), amount=5 + rec_depth)
    # locating cradle walls around the horn arm (below the plate)
    cradle = extrude(horn_outline(p, 1.5), amount=-1.8) - extrude(horn_outline(p, 0.3), amount=-2)
    g = g + place * Pos(0, 0, p.plate_bot) * cradle
    # hole for horn hub collar
    g = g - Pos(px, py, p.plate_bot - 5) * Cylinder(hole_r, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # M2 through holes + countersink on top, at the chosen horn hole radii
    for r in p.horn_screw_radii:
        hx = px - r
        g = g - Pos(hx, py, p.plate_bot - 5) * Cylinder(p.horn_screw_d / 2, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
        g = g - Pos(hx, py, p.plate_top + 0.01) * Cone(p.horn_screw_d / 2, 2.1, 1.0,
                                                       align=(Align.CENTER, Align.CENTER, Align.MAX))
    return g


def lid(p: Params):
    H = p.hopper_h
    cap = Cylinder(p.r1 + p.wall_t, p.lid_t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tab_len = p.r1 + p.wall_t + p.lid_tab_len
    tab = extrude(make_hull((Pos(0, 0) * Circle(p.lid_tab_w / 2) +
                             Pos(0, tab_len - p.lid_tab_w / 2) * Circle(p.lid_tab_w / 2)).edges()),
                  amount=p.lid_t)
    ro = p.r1 - p.lid_clear
    plug = Cylinder(ro, p.lid_plug_depth, align=(Align.CENTER, Align.CENTER, Align.MAX)) - \
        Cylinder(ro - p.lid_plug_wall, p.lid_plug_depth + 1, align=(Align.CENTER, Align.CENTER, Align.MAX))
    # small lead-in chamfer on the plug
    from build123d import chamfer
    plug = chamfer(plug.edges().filter_by_position(Axis.Z, -p.lid_plug_depth - 0.01, -p.lid_plug_depth + 0.01)
                   .sort_by(lambda e: e.radius)[-1:], 0.6)
    L = cap + tab + plug
    return Pos(0, p.y_o, H) * L


def servo_shim(p: Params):
    """Two optional shims (flange-sized) that raise the servo by shim_t each
    if the rim-to-gate gap measures too big.  Print flat."""
    tab = (p.servo_flange_len - p.servo_body_l) / 2          # flange tab length
    hole_from_body = (p.servo_hole_spacing - p.servo_body_l) / 2
    one = Box(p.servo_body_w, tab, p.shim_t, align=(Align.CENTER, Align.MIN, Align.MIN))
    one = one - Pos(0, hole_from_body, 0) * Cylinder(1.3, 5)
    return Pos(-p.servo_body_w / 2 - 2, 0, 0) * one + Pos(p.servo_body_w / 2 + 2, 0, 0) * one


def stop_pin(p: Params):
    """Print upright.  Pushed up into the lug hole; protrudes stop_pin_below."""
    length = p.stop_lug_h - 2 - 0.5 + p.stop_pin_below
    return Cylinder(p.stop_pin_d / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))


def spline_fit_test(p: Params):
    """Print orientation: socket mouths on the bed (z=0), like the gate arm."""
    nx = len(p.coupon_offsets)
    ny = len(p.coupon_teeth)
    pitch_x, pitch_y = 16.0, 17.0
    W = nx * pitch_x + 4
    Dp = ny * pitch_y + 4
    base = Pos(0, 0, 0) * Box(W, Dp, p.plate_t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    base = fillet(base.edges().filter_by(Axis.Z), 3)
    cp = base
    for j, teeth in enumerate(p.coupon_teeth):
        for i, off in enumerate(p.coupon_offsets):
            x = (i - (nx - 1) / 2) * pitch_x
            y = (j - (ny - 1) / 2) * pitch_y + 2.5
            hub = Rot(180, 0, 0) * spline_hub(p, teeth, off)  # mouth at z=0, hub up
            cp = cp - Pos(x, y, 0) * Cylinder(p.hub_d / 2, p.plate_t + 0.01,
                                              align=(Align.CENTER, Align.CENTER, Align.MIN))
            cp = cp + Pos(x, y, 0) * hub
            # re-cut socket through the base plate
            cp = cp - Pos(x, y, -0.01) * extrude(
                socket_profile(teeth, p.spline_r_crest + off, p.spline_r_root + off),
                amount=p.socket_depth)
            label = f"{teeth}/{int(round(off * 100)):d}"
            txt = Pos(x, y - 7.6, p.plate_t - 0.5) * extrude(Text(label, font_size=3.6), amount=1.0)
            cp = cp - txt
    return cp


# ============================================================================
# servo dummy (for checks / renders only)
# ============================================================================
def servo_dummy(p: Params, with_spline=True):
    px, py = p.pivot
    gz = p.gear_z
    ft = gz + p.servo_flange_to_gear                    # flange face on shelf
    case_bot_z = ft - p.servo_flange_to_case            # case face near gear
    case_top_z = ft + p.servo_flange_t + p.servo_case_below_flange
    cy = p.body_y_centre
    case = Pos(px, cy, (case_bot_z + case_top_z) / 2) * Box(
        p.servo_body_w, p.servo_body_l, case_top_z - case_bot_z)
    flange = Pos(px, cy, ft + p.servo_flange_t / 2) * Box(
        p.servo_body_w, p.servo_flange_len, p.servo_flange_t)
    for s in (-1, 1):
        flange = flange - Pos(px, cy + s * p.servo_hole_spacing / 2, ft - 1) * Cylinder(
            p.servo_hole_d / 2, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    boss = Pos(px, py, gz) * Cylinder(p.servo_body_w / 2, case_bot_z - gz,
                                      align=(Align.CENTER, Align.CENTER, Align.MIN))
    boss2 = Pos(px, py - p.servo_boss2_off, gz) * Cylinder(
        p.servo_boss2_d / 2, case_bot_z - gz, align=(Align.CENTER, Align.CENTER, Align.MIN))
    s = case + flange + boss + boss2
    # cable stub leaving the far end
    s = s + Pos(px, p.body_y_min - 3, case_top_z - 4) * Box(4, 6, 1.5)
    if with_spline:
        s = s + Pos(px, py, gz) * Cylinder(p.servo_spline_od / 2, p.servo_spline_len,
                                           align=(Align.CENTER, Align.CENTER, Align.MAX))
    return s


def horn_dummy(p: Params):
    px, py = p.pivot
    top = horn_arm_top_z(p)
    arm = Pos(0, 0, top) * extrude(horn_outline(p), amount=-p.horn_arm_t)
    hub = Pos(0, 0, top) * Cylinder(p.horn_hub_d / 2, p.horn_total_h - p.horn_arm_t,
                                    align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Location((px, py, 0), (0, 0, 180)) * (arm + hub)


def at_angle(p: Params, part, alpha_deg):
    """Rotate a gate part by the opening angle alpha (0 = closed, + = opening)."""
    px, py = p.pivot
    return part.rotate(Axis((px, py, 0), (0, 0, 1)), -alpha_deg)


# ============================================================================
# print orientation transforms
# ============================================================================
def to_print(p: Params, name, shape):
    if name == "funnel_body":
        return shape  # upright, datum on bed
    if name in ("gate_arm", "gate_arm_stockhorn"):
        px, py = p.pivot
        s = Pos(-px, -py, -p.plate_top) * shape
        return Rot(180, 0, 0) * s  # plate top on the bed
    if name == "lid":
        return Pos(0, -p.y_o, -p.hopper_h) * shape  # cap on bed, plug up... flipped below
    return shape


def hand(p: Params, shape):
    """Apply the handedness (mirror across the YZ plane -> servo on the right)."""
    from build123d import mirror as _mirror
    return _mirror(shape, Plane.YZ) if p.mirror else shape


def hand_mesh(p: Params, m):
    if p.mirror:
        m.apply_transform(np.diag([-1.0, 1.0, 1.0, 1.0]))
    return m


def build_all(p: Params | None = None):
    p = p or Params()
    parts = {
        "funnel_body": funnel_body(p),
        "gate_arm": gate_arm(p),
        "stop_pin": stop_pin(p),
        "servo_shim": servo_shim(p),
    }
    return p, parts


def export_all(outdir="out"):
    import os
    os.makedirs(outdir, exist_ok=True)
    p, parts = build_all()
    for name, shp in parts.items():
        if name == "gate_arm" and p.hub_style != "param":
            m = hand_mesh(p, gate_arm_mesh(p))
            m.export(f"{outdir}/{name}.stl")
            try:
                from build123d import import_stl
                export_step(import_stl(f"{outdir}/{name}.stl"), f"{outdir}/{name}.step")
            except Exception as e:  # noqa
                print("  (gate_arm STEP skipped:", e, ")")
            print(f"{name:22s} vol={m.volume/1000:7.2f} cm3  bbox={' x '.join(f'{v:.1f}' for v in m.extents)}"
                  f"  watertight={m.is_watertight}")
            continue
        if name == "lid":
            s = Rot(180, 0, 0) * (Pos(0, -p.y_o, -p.hopper_h - p.lid_t) * shp)
        elif name in ("spline_fit_test", "stop_pin", "funnel_body", "servo_shim"):
            s = shp
        else:
            s = to_print(p, name, shp)
        s = hand(p, s)
        bb = s.bounding_box()
        s = Pos(0, 0, -bb.min.Z) * s
        export_stl(s, f"{outdir}/{name}.stl", tolerance=0.01, angular_tolerance=0.1)
        export_step(s, f"{outdir}/{name}.step")
        print(f"{name:22s} vol={s.volume/1000:7.2f} cm3  bbox={bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}")
    # assembly (in-use coordinates) for reference
    asm = hand(p, Compound(children=[parts["funnel_body"], parts["gate_arm"],
                             servo_dummy(p), Pos(*p.stop_pin_xy, -p.stop_pin_below) * parts["stop_pin"]]))
    export_step(asm, f"{outdir}/assembly_closed.step")
    return p, parts


if __name__ == "__main__":
    p = Params()
    print("derived:", {k: round(getattr(p, k), 3) if isinstance(getattr(p, k), float) else getattr(p, k)
                       for k in ["r0", "y_o", "pivot", "gear_z", "shelf_top",
                                 "disc_r", "stop_pin_xy"]})
    export_all()
