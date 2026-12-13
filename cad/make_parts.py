#!/usr/bin/env python3
"""Parametric generator for every 3D-printed part in the scanner.  Units: mm.

    pip install trimesh manifold3d numpy
    python make_parts.py            # writes ./stl/*.stl and ./mic_positions.json

Every number that depends on a purchased component is in the COMPONENT DIMENSIONS
block.  Verify them with calipers when the parts arrive, edit, re-run, reprint.

Global frame for the scanner: the pan axis (stepper shaft) is the Z axis through
the origin, z = 0 is the bottom of the base.  The lidar looks along +X at 0 deg
tilt; the tilt axis is parallel to Y.
"""
import json
import os

import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix as rot

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "stl")

# =============================== COMPONENT DIMENSIONS ===============================
# 28BYJ-48 stepper (shaft up).  Ears are flush with the shaft-end face, along Y;
# the shaft is offset from the body centre perpendicular to the ears.
STEPPER = dict(body_d=28.0, body_h=19.0, ear_span=35.0, ear_t=0.8, shaft_off=8.0,
               boss_h=1.5, shaft_d=5.0, shaft_af=3.0, shaft_len=8.0)
# SG90 micro servo.  u is measured from the output shaft along the body's long
# axis (positive = away from the near end).  flange_below_top is the distance
# from the horn-side face down to the underside of the mounting tabs.
SERVO = dict(w=12.2, u_near=5.8, u_far=16.9, flange_below_top=6.5,
             total_h=22.7, tab_hole_span=28.0,
             boss_h=3.9, boss_r=5.0, tab_t=2.5, tab_len=32.5, horn_t=3.0)
# Benewake / Waveshare TF-Luna module.
# TF-Luna is a shallow box: lenses on the 35 x 21.25 face, 13.5 deep.  l = depth along the beam (x),
# w = width across the tilt axis (y), h = height (z).  Plug block is on one 35 x 13.5 face -> mount it UP.
LIDAR = dict(l=13.5, w=35.0, h=21.25)
LIDAR_PLUG = dict(l=12.0, w=28.0, h=3.5)   # plug block + mounting tabs on the bottom 35 x 13.5 face (guess)
LIDAR_TAB_OUT = 5.0                          # side mounting tabs reach at most this far out of each side (holes run front-to-back)
LIDAR_SLOT_Y = (17.5, 21.5)                  # rear-plate slots: hole centre anywhere 35..43 mm apart (M2 screw + nut behind)
LIDAR_SLOT_H = 2.6                           # slot height (M2 clearance + vertical tolerance)
LIDAR_PLATE_T = 3.0                          # rear plate thickness
LIDAR_CELLAR = 0.0                           # body rests on the floor; plug faces UP                           # pocket is this much deeper than the body: tabs/plug hang in here, any size up to 6 mm
CRADLE_WALL_FACE_Y = -15.825                 # horn-side wall face: fixed so the yoke/servo geometry stays put
CRADLE_WALL_T = 4.8                          # horn wall thickness
# I2S MEMS mic breakout board (INMP441 / ICS-43434 style), bare PCB.
MIC = dict(w=14.2, l=14.2, t=1.6)
# Half-size breadboard and ULN2003 driver board (for the electronics tray).
BREADBOARD = dict(l=82.5, w=55.0)
ULN2003 = dict(l=36.0, w=33.0)

# =============================== DESIGN CHOICES ===============================
# --- print tolerances, tuned for PETG-CF on a 0.4 mm hardened nozzle (holes print ~0.1-0.2 mm small) ---
TOL_DBORE = 0.25      # total diametral clearance, shaft D-bore (firm push fit once printed; coupon tests 0.15/0.25/0.35)
TOL_POCKET = 0.6      # total clearance for pockets (servo window, breadboard, driver board) = 0.30 per side
BASE_BORE_CLR = 0.30  # per side, 28BYJ-48 body in the base pocket
EAR_PILOT_R = 1.35    # M3 self-tapping pilot (2.7 mm); CF-PETG splits if it is tighter
SERVO_PILOT_R = 0.85  # SG90 tab-screw pilot (1.7 mm)
SOCKET_CLR = 0.25     # total clearance of the mic-pad peg socket over the 5 mm peg (light friction after printing)
RELIEF_D, RELIEF_W = 0.4, 0.5   # elephant-foot relief step at bed-side hole mouths (depth, extra width)
MIC_POCKET_CLR = 0.3  # per side, mic board pocket
LIDAR_CLR_X, LIDAR_CLR_Y = 0.35, 0.4   # per side, TF-Luna pocket
HORN_RECESS_R = 4.4   # horn hub recess (SG90 cross horn hub ~7 mm + print allowance)
HORN_SLOT_W, HORN_SLOT_L, HORN_SLOT_S = 3.2, 19.5, 10.0   # half-widths: cross horn ~35 x 17 mm, ~5 mm wide at the root; long slot runs out the plate edges
PLATE_T = 4.0         # base plate thickness
DISK_R = 42.0         # turntable radius
DISK_T = 5.0
HUB_R = 8.0
PIVOT_ABOVE_DISK = 30.0   # tilt axis height above the turntable top
MIC_EDGE = 80.0           # tetrahedron edge = distance between any two mics
MIC_LEG_H = 22.0          # mic-pad underside above the table (room for dupont plugs under the headers)

# derived heights
BOSS_TOP = PLATE_T + STEPPER["body_h"] + STEPPER["boss_h"]      # 24.5
DISK_BOTTOM = BOSS_TOP + 0.3                                    # 24.8
DISK_TOP = DISK_BOTTOM + DISK_T
BORE_DEPTH = BOSS_TOP + STEPPER["shaft_len"] + 1.0 - DISK_BOTTOM   # shaft tip + 1 mm
HUB_H = BORE_DEPTH + 1.8
Z_PIVOT = DISK_TOP + PIVOT_ABOVE_DISK
LIDAR_FRONT_OFFSET_MM = LIDAR["l"] / 2   # tilt axis -> lidar lens face (viewer uses this)
LIDAR_Y_OFF = CRADLE_WALL_FACE_Y + CRADLE_WALL_T + LIDAR_TAB_OUT + 0.4 + LIDAR["w"] / 2   # lidar centre sits beside the horn wall (tilt axis is along y: harmless)


def cradle_wall_face_y():
    """y of the cradle's outer (servo-side) wall face; the horn underside sits on it."""
    return CRADLE_WALL_FACE_Y


def servo_top_face_y():
    """y of the SG90 case top.  The round output boss (boss_h) must fit between the
    case top and the horn, whose underside is flush with the cradle wall face."""
    return cradle_wall_face_y() - SERVO["boss_h"]


# =============================== helpers ===============================
def union(ms):
    ms = [m for m in ms if m is not None]
    return ms[0] if len(ms) == 1 else trimesh.boolean.union(ms, engine="manifold")


def diff(a, bs):
    return trimesh.boolean.difference([a] + list(bs), engine="manifold")


def inter(a, b):
    return trimesh.boolean.intersection([a, b], engine="manifold")


def box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return m


def cyl(cx, cy, z0, z1, r, n=72):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=n)
    m.apply_translation([cx, cy, (z0 + z1) / 2])
    return m


def cyl_x(x0, x1, cy, cz, r, n=32):
    c = trimesh.creation.cylinder(radius=r, height=x1 - x0, sections=n)
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    c.apply_translation([(x0 + x1) / 2, cy, cz])
    return c


def cyl_y(cx, y0, y1, cz, r, n=48):
    m = trimesh.creation.cylinder(radius=r, height=y1 - y0, sections=n)
    m.apply_transform(rot(np.pi / 2, [1, 0, 0]))
    m.apply_translation([cx, (y0 + y1) / 2, cz])
    return m


def rrect(x0, x1, y0, y1, z0, z1, r):
    parts = [box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0 + r, y1 - r, z0, z1)]
    for cx in (x0 + r, x1 - r):
        for cy in (y0 + r, y1 - r):
            parts.append(cyl(cx, cy, z0, z1, r, 36))
    return union(parts)


def dd_prism(cx, cy, z0, z1, d, af, tol):
    """Double-D (two flats) prism: the 28BYJ-48 shaft profile, flats facing +/-X."""
    c = cyl(cx, cy, z0, z1, d / 2 + tol / 2, 64)
    b = box(cx - (af / 2 + tol / 2), cx + (af / 2 + tol / 2), cy - d, cy + d, z0, z1)
    return inter(c, b)


def strut(p0, p1, r=2.8, n=20):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0
    length = np.linalg.norm(d)
    m = trimesh.creation.cylinder(radius=r, height=length, sections=n)
    m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], d / length))
    m.apply_translation((p0 + p1) / 2)
    return m


def corner_frame(x0, x1, y0, y1, z0, h, arm=10.0, t=1.6):
    """Four L-shaped corner locators around a rectangle."""
    ps = []
    for (cx, sx) in ((x0, 1), (x1, -1)):
        for (cy, sy) in ((y0, 1), (y1, -1)):
            xa, xb = sorted((cx - sx * t, cx + sx * arm))
            ya, yb = sorted((cy - sy * t, cy))          # outside the pocket edge only
            ps.append(box(xa, xb, ya, yb, z0, z0 + h))
            xa, xb = sorted((cx - sx * t, cx))
            ya, yb = sorted((cy - sy * t, cy + sy * arm))
            ps.append(box(xa, xb, ya, yb, z0, z0 + h))
    return union(ps)


# =============================== parts ===============================
def build_base():
    """Square base: stepper pocket (shaft up), ear screw pads, anti-tilt posts."""
    s = STEPPER
    xm = -s["shaft_off"]                     # body centre; shaft is at the origin
    top = PLATE_T + s["body_h"] - s["ear_t"]  # collar / ear-pad top
    bore_r = s["body_d"] / 2 + BASE_BORE_CLR
    collar_r = bore_r + 3.0
    parts = [rrect(-45, 45, -45, 45, 0, PLATE_T, 7), cyl(xm, 0, 0, top, collar_r)]
    for sgn in (-1, 1):                      # ear pads
        y0, y1 = sorted((sgn * 12.0, sgn * 22.5))
        parts.append(box(xm - 6, xm + 6, y0, y1, 0, top))
    for ang in (60, 180, 300):               # anti-tilt catch posts
        a = np.radians(ang)
        parts.append(cyl(31 * np.cos(a), 31 * np.sin(a), PLATE_T - 0.5, DISK_BOTTOM - 0.3, 3.0, 32))
    cuts = [cyl(xm, 0, PLATE_T, top + 1, bore_r, 96)]
    for sgn in (-1, 1):                      # ear pilot holes (M3 self-tapping)
        cuts.append(cyl(xm, sgn * s["ear_span"] / 2, top - 11, top + 1, EAR_PILOT_R, 24))
    cuts.append(box(xm + 11, xm + 19, -7, 7, PLATE_T + 4, top + 1))   # motor lead slots
    cuts.append(box(xm - 19, xm - 11, -7, 7, PLATE_T + 4, top + 1))
    return diff(union(parts), cuts)


def build_turntable():
    """Disk + D-bore hub + servo yoke in one piece.  Print disk-down, no supports."""
    s, sv = STEPPER, SERVO
    z0, z1 = DISK_BOTTOM, DISK_TOP
    parts = [cyl(0, 0, z0, z1, DISK_R, 120), cyl(0, 0, z0, z0 + HUB_H, HUB_R, 64)]
    # servo yoke block: servo is inserted from the back, its flange rests on the front face
    top_face_y = servo_top_face_y()                            # servo case top (y)
    flange_y = top_face_y - sv["flange_below_top"]
    blk = box(-16, 16, flange_y - 13.7, flange_y, z1 - 0.5, Z_PIVOT + 12)
    parts.append(blk)
    body = union(parts)

    cuts = [dd_prism(0, 0, z0 - 0.01, z0 + BORE_DEPTH, s["shaft_d"], s["shaft_af"], TOL_DBORE),
            dd_prism(0, 0, z0 - 0.01, z0 + RELIEF_D, s["shaft_d"], s["shaft_af"], TOL_DBORE + RELIEF_W)]   # elephant-foot relief
    groove = diff(cyl(0, 0, z0 - 0.01, z0 + 2.0, 23.5, 96), [cyl(0, 0, z0 - 1, z0 + 3, 15.5, 96)])
    cuts.append(groove)                                          # clears ear-screw heads
    cuts.append(cyl(-30, -8, z0 - 1, z1 + 1, 4.5, 40))           # cable pass-through
    # servo window (through the block along Y)
    wx = sv["w"] / 2 + TOL_POCKET / 2
    cuts.append(box(-wx, wx, flange_y - 20, flange_y + 0.01,
                    Z_PIVOT - sv["u_far"] - 0.3, Z_PIVOT + sv["u_near"] + 0.3))
    # pilot holes for the servo tab screws
    centre_u = (sv["u_far"] - sv["u_near"]) / 2
    for u in (centre_u - sv["tab_hole_span"] / 2, centre_u + sv["tab_hole_span"] / 2):
        cuts.append(cyl_y(0, flange_y - 7, flange_y + 0.01, Z_PIVOT - u, SERVO_PILOT_R, 16))
    return diff(body, cuts)


def build_cradle():
    """Lidar cradle; pivot at the origin (tilt axis along Y).  Horn backplate on -Y; the TF-Luna's back face sits
    against a rear plate and is screwed to it through its side tabs (M2 through slots, nuts behind); a floor ledge
    carries the body; lenses look +X; plug up, with a notch in the rear plate top for it."""
    l = LIDAR
    xr = -l["l"] / 2                                  # lidar back face = rear plate front face
    xf = l["l"] / 2 + LIDAR_CLR_X                     # floor reaches the lens face
    fl_top = -l["h"] / 2
    fl_bot = fl_top - 2.4
    top = l["h"] / 2 + 1.0
    y_face = cradle_wall_face_y()
    yw = y_face + CRADLE_WALL_T                       # inner face of the horn backplate
    yo = LIDAR_Y_OFF
    y1 = yo + l["w"] / 2 + LIDAR_TAB_OUT + 3.0        # rear plate / floor reach past the far tab
    plate = box(-18.5, 18.5, y_face, yw, fl_bot, top)                    # horn backplate (horn is 35 long)
    rear = box(xr - LIDAR_PLATE_T, xr, y_face, y1, fl_bot, top)          # rear plate
    floor = box(xr - LIDAR_PLATE_T, xf, y_face, y1, fl_bot, fl_top)      # floor ledge
    cuts = []
    for sgn in (-1, 1):                                                   # tab-screw slots through the rear plate
        ya, yb = sorted((yo + sgn * LIDAR_SLOT_Y[0], yo + sgn * LIDAR_SLOT_Y[1]))
        cuts.append(box(xr - LIDAR_PLATE_T - 0.1, xr + 0.1, ya, yb, -LIDAR_SLOT_H / 2, LIDAR_SLOT_H / 2))
        for yy in (ya, yb):
            cuts.append(cyl_x(xr - LIDAR_PLATE_T - 0.1, xr + 0.1, yy, 0, LIDAR_SLOT_H / 2))
    cuts.append(box(xr - LIDAR_PLATE_T - 0.1, xr + 0.1, yo - 14.5, yo + 14.5, 4.0, top + 1))   # plug/cable notch, top of rear plate
    # servo horn seat on the backplate: hub recess + arm slots + screw bore
    cuts += [cyl_y(0, y_face - 0.01, y_face + 3.0, 0, HORN_RECESS_R),
             box(-HORN_SLOT_L, HORN_SLOT_L, y_face - 0.01, y_face + 3.0, -HORN_SLOT_W, HORN_SLOT_W),
             box(-HORN_SLOT_W, HORN_SLOT_W, y_face - 0.01, y_face + 3.0, -HORN_SLOT_S, HORN_SLOT_S),
             cyl_y(0, y_face - 0.01, yw + 0.02, 0, 2.2)]
    return diff(union([plate, rear, floor]), cuts)


PEG = 5.0          # square peg on the skeleton, fits a (PEG + 0.1) blind hole under each pad
ATTACH = 9.0       # distance from pad centre to its leg, toward the inside of the array
ANGS = (90, 210, 330)
STRUT_R = 3.0      # sloped strut radius (CF-PETG is brittle across layers: keep the tall skeleton chunky)


def strut_start_z(zb, z_end, horiz_len, r=None, clear_at=2.5, margin=0.3):
    """Axis height at a base leg so the strut's upper surface stays below the pad underside
    (zb) over the pad's inward margin (clear_at mm beyond the leg axis).  Steeper struts
    (shorter horizontal run) start lower."""
    r = STRUT_R if r is None else r
    z0 = zb - 8.0
    for _ in range(50):
        m = (z_end - z0) / horiz_len
        z0 = zb - (m * clear_at + r * np.sqrt(1 + m * m) + margin)
    return z0


def build_mic_pad():
    """One mic-board pad in its own frame (print 4x, flat, no supports).
    Plate bottom at z=0, header slot toward -Y, leg socket at (0, +ATTACH).
    Pins go down through the slot, the sound-port window is open underneath,
    two lips hold the board down."""
    m = MIC
    hx, hy = m["w"] / 2 + MIC_POCKET_CLR, m["l"] / 2 + MIC_POCKET_CLR
    t_plate, t_rim = 2.4, 1.6
    plate = box(-11.5, 11.5, -11.5, 11.5, 0, t_plate)
    rim_top = t_plate + m["t"] + 0.2 + 0.7
    rim = diff(box(-hx - t_rim, hx + t_rim, -hy - t_rim, hy + t_rim, t_plate, rim_top),
               [box(-hx, hx, -hy, hy, t_plate - 0.01, rim_top + 1)])
    cuts = [box(-4.5, 4.5, -2.5, 5.0, -1, t_plate + 1),                  # port window
            box(-7.25, 7.25, -7.3, -3.9, -1, t_plate + 1),               # header slot
            box(-(PEG + SOCKET_CLR) / 2, (PEG + SOCKET_CLR) / 2, ATTACH - (PEG + SOCKET_CLR) / 2,
                ATTACH + (PEG + SOCKET_CLR) / 2, -0.01, 2.0),                 # blind socket for the peg
            box(-(PEG + SOCKET_CLR + RELIEF_W) / 2, (PEG + SOCKET_CLR + RELIEF_W) / 2,
                ATTACH - (PEG + SOCKET_CLR + RELIEF_W) / 2, ATTACH + (PEG + SOCKET_CLR + RELIEF_W) / 2,
                -0.01, RELIEF_D)]                                             # elephant-foot relief
    return diff(union([plate, rim]), cuts)


def mic_layout():
    """Pad placements: list of (cx, cy, zb, phi_deg) for the 3 base mics then the apex."""
    a = MIC_EDGE
    R = a / np.sqrt(3)
    h = a * np.sqrt(2 / 3)
    out = [(R * np.cos(np.radians(t)), R * np.sin(np.radians(t)), MIC_LEG_H, t + 90.0) for t in ANGS]
    out.append((0.0, 0.0, MIC_LEG_H + h, 0.0))
    return out


def place_pad(pad, cx, cy, zb, phi):
    p = pad.copy()
    p.apply_transform(rot(np.radians(phi), [0, 0, 1]))
    p.apply_translation([cx, cy, zb])
    return p


def build_mic_skeleton():
    """Legs, base bars, sloped struts and four square pegs.  Prints flat, no supports."""
    layout = mic_layout()
    ends = []
    for (cx, cy, zb, phi) in layout:
        d = np.array([-np.sin(np.radians(phi)), np.cos(np.radians(phi))]) * ATTACH   # local +Y, rotated
        ends.append((cx + d[0], cy + d[1], zb, phi))
    parts = []
    for (ex, ey, zb, phi) in ends[:3]:
        parts.append(cyl(ex, ey, 0, zb, 4.0, 40))
    ex, ey, zb, phi = ends[3]
    parts.append(cyl(ex, ey, zb - 6, zb, 4.0, 40))
    for (ex, ey, zb, phi) in ends:                       # square pegs, rotated with their pad
        peg = box(-PEG / 2, PEG / 2, -PEG / 2, PEG / 2, zb - 0.01, zb + 2.0)
        peg.apply_transform(rot(np.radians(phi), [0, 0, 1]))
        peg.apply_translation([ex, ey, 0])
        parts.append(peg)
    for i in range(3):                                   # flat bars on the bed
        for j in range(i + 1, 3):
            p0, p1 = np.array(ends[i][:2]), np.array(ends[j][:2])
            d = p1 - p0
            bar = box(-np.linalg.norm(d) / 2, np.linalg.norm(d) / 2, -5, 5, 0, 3)
            bar.apply_transform(rot(np.arctan2(d[1], d[0]), [0, 0, 1]))
            bar.apply_translation([(p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0])
            parts.append(bar)
    top = ends[3]
    for (ex, ey, zb, phi) in ends[:3]:                   # sloped struts to the apex
        L = float(np.hypot(top[0] - ex, top[1] - ey))
        parts.append(strut((ex, ey, strut_start_z(zb, top[2] - 3, L)), (top[0], top[1], top[2] - 3), r=STRUT_R))
    return union(parts), layout


def build_mic_assembly():
    """Skeleton + 4 pads together (for checks and previews; not printed as one)."""
    sk, layout = build_mic_skeleton()
    pad = build_mic_pad()
    pads = [place_pad(pad, *l) for l in layout]
    return union([sk] + pads), layout


def build_tray():
    """Electronics tray: half-size breadboard (Pico) + ULN2003 board, with zip-tie slots."""
    L, W, T = 138.0, 72.0, 4.0
    plate = rrect(0, L, 0, W, 0, T, 5)
    bb, dr = BREADBOARD, ULN2003
    bx0, by0 = 4.0, (W - bb["w"] - TOL_POCKET) / 2
    bx1, by1 = bx0 + bb["l"] + TOL_POCKET, by0 + bb["w"] + TOL_POCKET
    dx0 = bx1 + 4.0
    dy0 = (W - dr["w"] - TOL_POCKET) / 2
    dx1, dy1 = dx0 + dr["l"] + TOL_POCKET, dy0 + dr["w"] + TOL_POCKET
    parts = [plate, corner_frame(bx0, bx1, by0, by1, T, 3.5), corner_frame(dx0, dx1, dy0, dy1, T, 4.0, arm=7)]
    cuts = []
    for x in (bx0 + 20, bx0 + 62, dx0 + dr["l"] / 2):                 # zip-tie slots
        for y in (3.5, W - 3.5):
            cuts.append(box(x - 2.0, x + 2.0, y - 0.9, y + 0.9, -1, T + 1))
    return diff(union(parts), cuts), (dx1, W)


def build_fit_test():
    """Coupon: D-bores (+0.15/0.25/0.35), M3 pilots (2.5/2.7/2.9), peg sockets (+0.15/0.25/0.35), servo windows (+0.3/0.5/0.7).
    Notch code on the edge: 1, 2 or 3 notches = first, second, third value."""
    s, sv = STEPPER, SERVO
    plate = rrect(0, 82, 0, 82, 0, 8, 3)
    cuts = []
    for i, tol in enumerate((0.15, 0.25, 0.35)):
        cx = 12 + i * 27
        cuts.append(dd_prism(cx, 13, -0.01, 6.5, s["shaft_d"], s["shaft_af"], tol))
        cuts.append(dd_prism(cx, 13, -0.01, RELIEF_D, s["shaft_d"], s["shaft_af"], tol + RELIEF_W))
        cuts.append(cyl(cx + 11, 13, 1.0, 9, (2.5 + 0.2 * i) / 2, 24))                     # M3 pilots
        for k in range(i + 1):
            cuts.append(box(cx - 6 + k * 4.5, cx - 3 + k * 4.5, -1, 2.0, 2, 9))
    for i, tol in enumerate((0.15, 0.25, 0.35)):
        cx = 14 + i * 27
        p = PEG + tol
        cuts.append(box(cx - p / 2, cx + p / 2, 30 - p / 2, 30 + p / 2, -0.01, 2.0))        # peg sockets
        cuts.append(box(cx - (p + RELIEF_W) / 2, cx + (p + RELIEF_W) / 2, 30 - (p + RELIEF_W) / 2,
                        30 + (p + RELIEF_W) / 2, -0.01, RELIEF_D))
    for i, tol in enumerate((0.3, 0.5, 0.7)):
        x0 = 4 + i * 26
        cuts.append(box(x0, x0 + sv["w"] + tol, 41, 41 + sv["u_near"] + sv["u_far"] + tol, -1, 9))
        for k in range(i + 1):
            cuts.append(box(x0 + k * 4.5, x0 + 3 + k * 4.5, 76, 83, 2, 9))
    return diff(plate, cuts)


def build_servo_dummy():
    """Visual/interference stand-in for an SG90 in its mounted position (not printed)."""
    sv = SERVO
    top_face_y = servo_top_face_y()
    flange_y = top_face_y - sv["flange_below_top"]
    body = box(-sv["w"] / 2, sv["w"] / 2, top_face_y - sv["total_h"], top_face_y,
               Z_PIVOT - sv["u_far"], Z_PIVOT + sv["u_near"])
    return body


# =============================== main ===============================
def save(name, mesh, flat_to_bed=True):
    m = mesh.copy()
    if flat_to_bed:
        m.apply_translation([0, 0, -m.bounds[0][2]])
    path = os.path.join(OUT, name + ".stl")
    m.export(path)
    ext = m.bounds[1] - m.bounds[0]
    print("%-18s %6.1f x %6.1f x %6.1f mm   watertight=%s  vol=%.1f cm3" % (
        name, ext[0], ext[1], ext[2], m.is_watertight, m.volume / 1000))
    return m


def main():
    os.makedirs(OUT, exist_ok=True)
    parts = {}
    parts["base"] = build_base()
    parts["turntable"] = build_turntable()
    cr = build_cradle()
    parts["cradle"] = cr
    skeleton, layout = build_mic_skeleton()
    parts["mic_skeleton"] = skeleton
    parts["mic_pad_x4"] = build_mic_pad()
    parts["fit_test"] = build_fit_test()

    # print orientation: turntable is printed disk-down (already flat at DISK_BOTTOM),
    # cradle floor-down, everything else as modelled.
    for name, m in parts.items():
        save(name, m)

    # mic positions relative to the array centroid (board centre plane), mm
    zc = MIC_LEG_H + 2.4 + MIC["t"] / 2
    pts = np.array([[c[0], c[1], (c[2] - MIC_LEG_H) + zc] for c in layout])
    pts -= pts.mean(axis=0)
    with open(os.path.join(HERE, "mic_positions.json"), "w") as f:
        json.dump({"units": "mm", "origin": "array centroid",
                   "note": "mic order: 3 base mics (angles 90,210,330 deg) then apex",
                   "positions": [[round(float(v), 2) for v in p] for p in pts]}, f, indent=1)
    print("lidar front face is %.1f mm ahead of the tilt axis" % LIDAR_FRONT_OFFSET_MM)
    print("tilt axis height above base bottom: %.1f mm" % Z_PIVOT)


if __name__ == "__main__":
    main()
