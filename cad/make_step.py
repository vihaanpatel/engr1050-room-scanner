#!/usr/bin/env python3
"""B-rep (CadQuery / OpenCascade) build of every printed part + reference components,
assembled in the scanner frame, exported as STEP.   Units: mm.

    pip install cadquery
    python make_step.py      # writes step/scanner_assembly.step + step/parts/*.step

All dimensions come from make_parts.py (single source of truth).
Frame: pan axis = Z through the origin, z=0 = bottom of the base; lidar looks +X at 0 deg tilt.
"""
import os
import numpy as np
import cadquery as cq
import make_parts as mp

HERE = os.path.dirname(os.path.abspath(__file__))
STEP_DIR = os.path.join(HERE, "step")
S, SV, LI, MI = mp.STEPPER, mp.SERVO, mp.LIDAR, mp.MIC


# ------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(cx, cy, z0, z1, r):
    return cq.Workplane("XY").workplane(offset=z0).center(cx, cy).circle(r).extrude(z1 - z0)


def cyl_y(cx, y0, y1, cz, r):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(cx, y0, cz), cq.Vector(0, 1, 0)))


def rrect(x0, x1, y0, y1, z0, z1, r):
    return box(x0, x1, y0, y1, z0, z1).edges("|Z").fillet(r)


def U(*ws):
    out = ws[0]
    for w in ws[1:]:
        out = out.union(w)
    return out


def C(w, *cuts):
    for c in cuts:
        w = w.cut(c)
    return w


def dd_prism(cx, cy, z0, z1, d, af, tol):
    c = cyl(cx, cy, z0, z1, d / 2 + tol / 2)
    b = box(cx - (af / 2 + tol / 2), cx + (af / 2 + tol / 2), cy - d, cy + d, z0, z1)
    return c.intersect(b)


def rotz(w, deg):
    return w.rotate((0, 0, 0), (0, 0, 1), deg)


def strut(p0, p1, r=2.8):
    p0, p1 = cq.Vector(*p0), cq.Vector(*p1)
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, (p1 - p0).Length, p0, (p1 - p0).normalized()))


def corner_frame(x0, x1, y0, y1, z0, h, arm=10.0, t=1.6):
    ps = []
    for (cx, sx) in ((x0, 1), (x1, -1)):
        for (cy, sy) in ((y0, 1), (y1, -1)):
            xa, xb = sorted((cx - sx * t, cx + sx * arm)); ya, yb = sorted((cy - sy * t, cy))
            ps.append(box(xa, xb, ya, yb, z0, z0 + h))
            xa, xb = sorted((cx - sx * t, cx)); ya, yb = sorted((cy - sy * t, cy + sy * arm))
            ps.append(box(xa, xb, ya, yb, z0, z0 + h))
    return U(*ps)


# ------------------------------------------------------------------ printed parts
def build_base():
    xm = -S["shaft_off"]
    top = mp.PLATE_T + S["body_h"] - S["ear_t"]
    bore_r = S["body_d"] / 2 + mp.BASE_BORE_CLR
    collar_r = bore_r + 3.0
    parts = [rrect(-45, 45, -45, 45, 0, mp.PLATE_T, 7), cyl(xm, 0, 0, top, collar_r)]
    for sgn in (-1, 1):
        y0, y1 = sorted((sgn * 12.0, sgn * 22.5))
        parts.append(box(xm - 6, xm + 6, y0, y1, 0, top))
    for ang in (60, 180, 300):
        a = np.radians(ang)
        parts.append(cyl(31 * np.cos(a), 31 * np.sin(a), mp.PLATE_T - 0.5, mp.DISK_BOTTOM - 0.3, 3.0))
    cuts = [cyl(xm, 0, mp.PLATE_T, top + 1, bore_r)]
    for sgn in (-1, 1):
        cuts.append(cyl(xm, sgn * S["ear_span"] / 2, top - 11, top + 1, mp.EAR_PILOT_R))
    cuts += [box(xm + 11, xm + 19, -7, 7, mp.PLATE_T + 4, top + 1),
             box(xm - 19, xm - 11, -7, 7, mp.PLATE_T + 4, top + 1)]
    return C(U(*parts), *cuts)


def servo_geometry():
    top = mp.servo_top_face_y()
    return top, top - SV["flange_below_top"]          # (case top y, flange/tab-underside y)


def build_turntable():
    z0, z1 = mp.DISK_BOTTOM, mp.DISK_TOP
    parts = [cyl(0, 0, z0, z1, mp.DISK_R), cyl(0, 0, z0, z0 + mp.HUB_H, mp.HUB_R)]
    top_y, flange_y = servo_geometry()
    parts.append(box(-16, 16, flange_y - 13.7, flange_y, z1 - 0.5, mp.Z_PIVOT + 12))
    body = U(*parts)
    cuts = [dd_prism(0, 0, z0 - 0.01, z0 + mp.BORE_DEPTH, S["shaft_d"], S["shaft_af"], mp.TOL_DBORE),
            dd_prism(0, 0, z0 - 0.01, z0 + mp.RELIEF_D, S["shaft_d"], S["shaft_af"], mp.TOL_DBORE + mp.RELIEF_W)]
    cuts.append(C(cyl(0, 0, z0 - 0.01, z0 + 2.0, 23.5), cyl(0, 0, z0 - 1, z0 + 3, 15.5)))
    cuts.append(cyl(-30, -8, z0 - 1, z1 + 1, 4.5))
    wx = SV["w"] / 2 + mp.TOL_POCKET / 2
    cuts.append(box(-wx, wx, flange_y - 20, flange_y + 0.01,
                    mp.Z_PIVOT - SV["u_far"] - 0.3, mp.Z_PIVOT + SV["u_near"] + 0.3))
    cu = (SV["u_far"] - SV["u_near"]) / 2
    for u in (cu - SV["tab_hole_span"] / 2, cu + SV["tab_hole_span"] / 2):
        cuts.append(cyl_y(0, flange_y - 7, flange_y + 0.01, mp.Z_PIVOT - u, mp.SERVO_PILOT_R))
    return C(body, *cuts)


def cyl_x(x0, x1, cy, cz, r):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, cy, cz), cq.Vector(1, 0, 0)))


def build_cradle():
    l = LI
    xr = -l["l"] / 2
    xf = l["l"] / 2 + mp.LIDAR_CLR_X
    fl_top = -l["h"] / 2
    fl_bot = fl_top - 2.4
    top = l["h"] / 2 + 1.0
    y_face = mp.cradle_wall_face_y()
    yw = y_face + mp.CRADLE_WALL_T
    yo = mp.LIDAR_Y_OFF
    y1 = yo + l["w"] / 2 + mp.LIDAR_TAB_OUT + 3.0
    T = mp.LIDAR_PLATE_T
    plate = box(-18.5, 18.5, y_face, yw, fl_bot, top)
    rear = box(xr - T, xr, y_face, y1, fl_bot, top)
    floor = box(xr - T, xf, y_face, y1, fl_bot, fl_top)
    cuts = []
    for sgn in (-1, 1):
        ya, yb = sorted((yo + sgn * mp.LIDAR_SLOT_Y[0], yo + sgn * mp.LIDAR_SLOT_Y[1]))
        cuts.append(box(xr - T - 0.1, xr + 0.1, ya, yb, -mp.LIDAR_SLOT_H / 2, mp.LIDAR_SLOT_H / 2))
        for yy in (ya, yb):
            cuts.append(cyl_x(xr - T - 0.1, xr + 0.1, yy, 0, mp.LIDAR_SLOT_H / 2))
    cuts.append(box(xr - T - 0.1, xr + 0.1, yo - 14.5, yo + 14.5, 4.0, top + 1))
    cuts += [cyl_y(0, y_face - 0.01, y_face + 3.0, 0, mp.HORN_RECESS_R),
             box(-mp.HORN_SLOT_L, mp.HORN_SLOT_L, y_face - 0.01, y_face + 3.0, -mp.HORN_SLOT_W, mp.HORN_SLOT_W),
             box(-mp.HORN_SLOT_W, mp.HORN_SLOT_W, y_face - 0.01, y_face + 3.0, -mp.HORN_SLOT_S, mp.HORN_SLOT_S),
             cyl_y(0, y_face - 0.01, yw + 0.02, 0, 2.2)]
    return C(U(plate, rear, floor), *cuts)


def build_mic_pad():
    m = MI
    hx, hy = m["w"] / 2 + mp.MIC_POCKET_CLR, m["l"] / 2 + mp.MIC_POCKET_CLR
    t_plate, t_rim = 2.4, 1.6
    plate = box(-11.5, 11.5, -11.5, 11.5, 0, t_plate)
    rim_top = t_plate + m["t"] + 0.2 + 0.7
    rim = C(box(-hx - t_rim, hx + t_rim, -hy - t_rim, hy + t_rim, t_plate, rim_top),
            box(-hx, hx, -hy, hy, t_plate - 0.01, rim_top + 1))
    P = mp.PEG + mp.SOCKET_CLR
    Pr = P + mp.RELIEF_W
    cuts = [box(-4.5, 4.5, -2.5, 5.0, -1, t_plate + 1),
            box(-7.25, 7.25, -7.3, -3.9, -1, t_plate + 1),
            box(-P / 2, P / 2, mp.ATTACH - P / 2, mp.ATTACH + P / 2, -0.01, 2.0),
            box(-Pr / 2, Pr / 2, mp.ATTACH - Pr / 2, mp.ATTACH + Pr / 2, -0.01, mp.RELIEF_D)]
    return C(U(plate, rim), *cuts)


def place(w, cx, cy, zb, phi):
    return rotz(w, phi).translate((cx, cy, zb))


def build_mic_skeleton():
    layout = mp.mic_layout()
    ends = []
    for (cx, cy, zb, phi) in layout:
        d = np.array([-np.sin(np.radians(phi)), np.cos(np.radians(phi))]) * mp.ATTACH
        ends.append((cx + d[0], cy + d[1], zb, phi))
    parts = [cyl(ex, ey, 0, zb, 4.0) for (ex, ey, zb, phi) in ends[:3]]
    ex, ey, zb, phi = ends[3]
    parts.append(cyl(ex, ey, zb - 6, zb, 4.0))
    for (ex, ey, zb, phi) in ends:
        P = mp.PEG
        parts.append(rotz(box(-P / 2, P / 2, -P / 2, P / 2, zb - 0.01, zb + 2.0), phi).translate((ex, ey, 0)))
    for i in range(3):
        for j in range(i + 1, 3):
            p0, p1 = np.array(ends[i][:2]), np.array(ends[j][:2])
            d = p1 - p0
            L = np.linalg.norm(d)
            bar = box(-L / 2, L / 2, -5, 5, 0, 3)
            parts.append(rotz(bar, np.degrees(np.arctan2(d[1], d[0]))).translate(
                ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0)))
    top = ends[3]
    for (ex, ey, zb, phi) in ends[:3]:
        L = float(np.hypot(top[0] - ex, top[1] - ey))
        parts.append(strut((ex, ey, mp.strut_start_z(zb, top[2] - 3, L)), (top[0], top[1], top[2] - 3), r=mp.STRUT_R))
    return U(*parts), layout


def build_tray():
    L, W, T = 138.0, 72.0, 4.0
    bb, dr = mp.BREADBOARD, mp.ULN2003
    tol = mp.TOL_POCKET
    bx0, by0 = 4.0, (W - bb["w"] - tol) / 2
    bx1, by1 = bx0 + bb["l"] + tol, by0 + bb["w"] + tol
    dx0 = bx1 + 4.0
    dy0 = (W - dr["w"] - tol) / 2
    dx1, dy1 = dx0 + dr["l"] + tol, dy0 + dr["w"] + tol
    parts = [rrect(0, L, 0, W, 0, T, 5), corner_frame(bx0, bx1, by0, by1, T, 3.5),
             corner_frame(dx0, dx1, dy0, dy1, T, 4.0, arm=7)]
    cuts = []
    for x in (bx0 + 20, bx0 + 62, dx0 + dr["l"] / 2):
        for y in (3.5, W - 3.5):
            cuts.append(box(x - 2.0, x + 2.0, y - 0.9, y + 0.9, -1, T + 1))
    info = dict(T=T, bb=(bx0 + tol / 2, by0 + tol / 2), dr=(dx0 + tol / 2, dy0 + tol / 2))
    return C(U(*parts), *cuts), info


def build_fit_test():
    plate = rrect(0, 82, 0, 82, 0, 8, 3)
    cuts = []
    for i, tol in enumerate((0.15, 0.25, 0.35)):
        cx = 12 + i * 27
        cuts.append(dd_prism(cx, 13, -0.01, 6.5, S["shaft_d"], S["shaft_af"], tol))
        cuts.append(dd_prism(cx, 13, -0.01, mp.RELIEF_D, S["shaft_d"], S["shaft_af"], tol + mp.RELIEF_W))
        cuts.append(cyl(cx + 11, 13, 1.0, 9, (2.5 + 0.2 * i) / 2))
        for k in range(i + 1):
            cuts.append(box(cx - 6 + k * 4.5, cx - 3 + k * 4.5, -1, 2.0, 2, 9))
    for i, tol in enumerate((0.15, 0.25, 0.35)):
        cx = 14 + i * 27
        p = mp.PEG + tol
        cuts.append(box(cx - p / 2, cx + p / 2, 30 - p / 2, 30 + p / 2, -0.01, 2.0))
        r = p + mp.RELIEF_W
        cuts.append(box(cx - r / 2, cx + r / 2, 30 - r / 2, 30 + r / 2, -0.01, mp.RELIEF_D))
    for i, tol in enumerate((0.3, 0.5, 0.7)):
        x0 = 4 + i * 26
        cuts.append(box(x0, x0 + SV["w"] + tol, 41, 41 + SV["u_near"] + SV["u_far"] + tol, -1, 9))
        for k in range(i + 1):
            cuts.append(box(x0 + k * 4.5, x0 + 3 + k * 4.5, 76, 83, 2, 9))
    return C(plate, *cuts)


# ------------------------------------------------------------------ reference components (catalogue dims)
def comp_stepper():
    xm = -S["shaft_off"]
    zt = mp.PLATE_T + S["body_h"]
    body = cyl(xm, 0, mp.PLATE_T, zt, S["body_d"] / 2)
    boss = cyl(0, 0, zt, zt + S["boss_h"], 4.5)
    ears = []
    for sgn in (-1, 1):
        y0, y1 = sorted((sgn * 13.0, sgn * 21.0))
        e = box(xm - 3.5, xm + 3.5, y0, y1, zt - S["ear_t"], zt)
        ears.append(C(e, cyl(xm, sgn * S["ear_span"] / 2, zt - 2, zt + 1, 2.1)))
    return U(body, boss, *ears)


def comp_shaft():
    zt = mp.PLATE_T + S["body_h"] + S["boss_h"]
    return dd_prism(0, 0, zt, zt + S["shaft_len"], S["shaft_d"], S["shaft_af"], 0.0)


def comp_ear_screws():
    xm = -S["shaft_off"]
    zt = mp.PLATE_T + S["body_h"]
    out = []
    for sgn in (-1, 1):
        y = sgn * S["ear_span"] / 2
        out.append(U(cyl(xm, y, zt - 10.0, zt, 1.3), cyl(xm, y, zt, zt + 1.8, 2.8)))
    return out


def comp_servo():
    """SG90 in its mounted position + output boss + horn (horn underside on the boss top)."""
    top_y, flange_y = servo_geometry()
    Z = mp.Z_PIVOT
    body = box(-SV["w"] / 2, SV["w"] / 2, top_y - SV["total_h"], top_y, Z - SV["u_far"], Z + SV["u_near"])
    cu = (SV["u_far"] - SV["u_near"]) / 2
    ta, tb = Z - (cu + SV["tab_len"] / 2), Z - (cu - SV["tab_len"] / 2)
    tabs = box(-SV["w"] / 2, SV["w"] / 2, flange_y, flange_y + SV["tab_t"], ta, tb)
    for u in (cu - SV["tab_hole_span"] / 2, cu + SV["tab_hole_span"] / 2):
        tabs = tabs.cut(cyl_y(0, flange_y - 1, flange_y + SV["tab_t"] + 1, Z - u, 1.0))
    boss = cyl_y(0, top_y - 0.01, top_y + SV["boss_h"], Z, SV["boss_r"])
    spl = cyl_y(0, top_y - 0.5, top_y + SV["boss_h"] + 0.01, Z, 2.4)       # shaft passes through the boss
    return U(body, tabs, boss).cut(spl)


def comp_horn():
    """Cross horn, underside on the servo boss / cradle wall face; bore for the spline."""
    yf = mp.cradle_wall_face_y()
    hub = cyl_y(0, yf, yf + SV["horn_t"] - 0.2, 0, 3.5)                     # SG90 4-point cross horn (measured off photo)
    arm_t = 1.5
    arms = U(box(-17.5, 17.5, yf, yf + arm_t, -2.5, 2.5), box(-2.5, 2.5, yf, yf + arm_t, -8.5, 8.5))
    return U(hub, arms).cut(cyl_y(0, yf - 0.01, yf + SV["horn_t"], 0, 2.4))


def comp_spline():
    """SG90 output spline: from inside the boss up through the horn hub; tapped for the horn screw."""
    yf = mp.cradle_wall_face_y()
    y0 = yf + SV["horn_t"] - 0.2
    sp = cyl_y(0, yf - SV["boss_h"] - 0.5, y0, 0, 2.4)
    return sp.cut(cyl_y(0, y0 - 6.0, y0 + 0.01, 0, 0.9))


def comp_horn_screw():
    yf = mp.cradle_wall_face_y()
    y0 = yf + SV["horn_t"] - 0.2
    return U(cyl_y(0, y0 - 6.0, y0, 0, 0.9), cyl_y(0, y0, y0 + 1.4, 0, 1.9))


def comp_lidar():
    """TF-Luna body + plug block + plug up, side tabs centred on the side faces, lenses on the +X face, centre offset in y beside the horn wall."""
    yo = mp.LIDAR_Y_OFF
    P = mp.LIDAR_PLUG
    body = box(-LI["l"] / 2, LI["l"] / 2, yo - LI["w"] / 2, yo + LI["w"] / 2, -LI["h"] / 2, LI["h"] / 2)
    plug = box(-LI["l"] / 2 + 0.75, -LI["l"] / 2 + 0.75 + P["l"], yo - P["w"] / 2, yo + P["w"] / 2, LI["h"] / 2, LI["h"] / 2 + P["h"])
    xr = -LI["l"] / 2
    tabs = []
    for s in (-1, 1):
        ya, yb = sorted((yo + s * LI["w"] / 2, yo + s * (LI["w"] / 2 + 3.0)))
        tabs.append(box(xr, xr + 2.5, ya, yb, -2.5, 2.5).cut(cyl_x(xr - 1, xr + 4, yo + s * 19.5, 0, 1.05)))
    return U(body, plug, *tabs)


def comp_lidar_screws():
    """M2 x 8 through each tab and the rear-plate slot, nut behind the plate."""
    yo, xr, T = mp.LIDAR_Y_OFF, -LI["l"] / 2, mp.LIDAR_PLATE_T
    out = []
    for s in (-1, 1):
        y = yo + s * 19.5
        shank = cyl_x(xr - T - 2.0, xr + 2.5, y, 0, 1.0)
        head = cyl_x(xr + 2.5, xr + 4.0, y, 0, 1.75)
        nut = cq.Workplane("YZ").polygon(6, 4.6).extrude(1.6).translate((xr - T - 1.6, y, 0)).cut(cyl_x(xr - T - 2, xr - T + 0.1, y, 0, 1.0))
        out.append((U(shank, head), nut))
    return out


def comp_mic_board():
    """INMP441-style board in a pad frame (plate bottom z=0) + 6 header pins through the slot."""
    t0 = 2.4
    b = box(-MI["w"] / 2, MI["w"] / 2, -MI["l"] / 2, MI["l"] / 2, t0, t0 + MI["t"])
    pins = [box(-6.35 + 2.54 * k - 0.32, -6.35 + 2.54 * k + 0.32, -5.6 - 0.32, -5.6 + 0.32, t0 - 8.0, t0 + 2.5)
            for k in range(6)]
    return U(b, *pins)


def comp_breadboard(T):
    return box(0, mp.BREADBOARD["l"], 0, mp.BREADBOARD["w"], T, T + 8.5)


def comp_uln(T):
    return box(0, mp.ULN2003["l"], 0, mp.ULN2003["w"], T, T + 1.6)


def comp_pico(T):
    return box(0, 51.0, 0, 21.0, T + 8.5, T + 8.5 + 3.5)


# ------------------------------------------------------------------ assembly
COL = dict(base=(0.55, 0.60, 0.70), turntable=(0.30, 0.55, 0.80), cradle=(0.95, 0.55, 0.20),
           mic_skeleton=(0.55, 0.75, 0.55), mic_pad=(0.80, 0.80, 0.35), tray=(0.65, 0.55, 0.80),
           comp=(0.15, 0.15, 0.15), board=(0.10, 0.45, 0.20), lidar=(0.85, 0.15, 0.15))

MIC_ORIGIN = (150.0, 0.0, 0.0)      # array footprint centre in the assembly sheet


def tilt(w, el_deg):
    """Rotate about the tilt axis (Y through the pivot).  +el looks up."""
    return w.rotate((0, 0, mp.Z_PIVOT), (0, 1, mp.Z_PIVOT), -el_deg)


def cradle_group(el=0.0):
    """Cradle, lidar, horn, horn screw at tilt `el`, in global coordinates."""
    g = lambda w: tilt(w.translate((0, 0, mp.Z_PIVOT)), el)
    return dict(cradle=g(build_cradle()), lidar=g(comp_lidar()), horn=g(comp_horn()), horn_screw=g(comp_horn_screw()),
                servo_spline=g(comp_spline()))


def build_all(el=0.0, pan=0.0):
    """Return ordered list of (name, workplane, colour_key).  pan rotates the turntable group about Z."""
    P = {}
    P["base"] = build_base()
    pz = lambda w: w.rotate((0, 0, 0), (0, 0, 1), pan)
    P["turntable"] = pz(build_turntable())
    cg = cradle_group(el)
    for k, v in cg.items():
        P[k] = pz(v)
    P["servo_sg90"] = pz(comp_servo())
    for i, (sc, nut) in enumerate(comp_lidar_screws()):
        P["lidar_screw_%d" % (i + 1)] = pz(tilt(sc.translate((0, 0, mp.Z_PIVOT)), el))
        P["lidar_nut_%d" % (i + 1)] = pz(tilt(nut.translate((0, 0, mp.Z_PIVOT)), el))
    P["stepper_28byj48"] = comp_stepper()
    P["stepper_shaft"] = pz(comp_shaft().translate((0, 0, 0)))
    for i, s in enumerate(comp_ear_screws()):
        P["ear_screw_%d" % (i + 1)] = s
    # mic array
    sk, layout = build_mic_skeleton()
    pad, board = build_mic_pad(), comp_mic_board()
    mo = lambda w: w.translate(MIC_ORIGIN)
    P["mic_skeleton"] = mo(sk)
    for i, l in enumerate(layout):
        P["mic_pad_%d" % (i + 1)] = mo(place(pad, *l))
        P["mic_board_%d" % (i + 1)] = mo(place(board, *l))
    return P


def colour_of(name):
    if name.startswith("mic_pad"): return COL["mic_pad"]
    if name.startswith("mic_board"): return COL["board"]
    if name == "lidar": return COL["lidar"]
    if name in COL: return COL[name]
    return COL["comp"]


PRINTED = ("base", "turntable", "cradle", "mic_skeleton", "mic_pad_1", "mic_pad_2", "mic_pad_3", "mic_pad_4")


def make_assembly(P):
    asm = cq.Assembly(name="scanner_assembly")
    for name, w in P.items():
        r, g, b = colour_of(name)
        asm.add(w, name=("PRINT_" if name in PRINTED else "PART_") + name, color=cq.Color(r, g, b))
    return asm


def main():
    os.makedirs(os.path.join(STEP_DIR, "parts"), exist_ok=True)
    P = build_all()
    for n, w in P.items():
        v = w.val()
        print("%-18s valid=%s solids=%d vol=%.1f mm3" % (n, v.isValid(), len(w.solids().vals()), v.Volume()))
    asm = make_assembly(P)
    asm.save(os.path.join(STEP_DIR, "scanner_assembly.step"), exportType="STEP")
    # per-part STEP in print orientation / own frame
    parts = dict(base=build_base(), turntable=build_turntable(), cradle=build_cradle(),
                 mic_skeleton=build_mic_skeleton()[0], mic_pad=build_mic_pad(),
                 fit_test=build_fit_test())
    for n, w in parts.items():
        cq.exporters.export(w, os.path.join(STEP_DIR, "parts", n + ".step"))
    print("wrote", STEP_DIR)


if __name__ == "__main__":
    main()
