"""MINI-01 desk robot arm - parametric CAD (CadQuery).

Every part is modelled in the frame of the link it belongs to, so the same
STL files are used directly by the URDF / MJCF simulation models.

Frames (mm, Z up):
  base_link : origin on the table, J1 axis = +Z
  link1     : turret, origin on J1 axis at top of base (z = BASE_H)
  link2     : upper arm, origin on J2 (shoulder) axis, arm along +Z, joint axis +Y
  link3     : forearm, origin on J3 (elbow) axis, arm along +Z, joint axis +Y
  link4     : wrist + gripper, origin on J4 axis; v5.3: J4 axis = +Y (pitch, was +X = sideways)
  finger_l / finger_r : prismatic along +/-Y

Run:  python build.py  -> STEP + STL per part, assembly STEP, mass report.
"""
import math, json, os, sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- parameters
BASE_R, BASE_H = 48.0, 26.0          # base drum (v5: 28BYJ-48 inside, 3 feet to bolt it to the desk)
SHOULDER_Z = 34.0                     # J2 axis above the base top -> 60 mm from table
L1, L2 = 80.0, 80.0                   # upper arm, forearm
WRIST_TO_GRIP = 30.0                  # J4 axis -> gripper body
WRIST_ROT = 90.0                      # v5.3 (Michal 2026-12-11): wrist housing + yoke turned 90 deg about the forearm
J4_AXIS = "Y"                         # -> J4 axis = +Y like J2/J3 = pitch (up/down); gripper + fingers NOT turned (jaws still close sideways)
GRIP_LEN = 38.0                       # gripper body + fingers
WALL = 2.2

# inserts (brass heat-set, from his kit): hole diameter / depth
INS_M3 = (4.0, 5.7)
INS_M2 = (3.2, 4.0)
M3_CLR, M2_CLR = 3.4, 2.4

# motors (nominal datasheet values - MEASURE with calipers and update)
M28 = dict(body_d=28.0, body_h=19.0, ear_span=35.0, ear_hole=4.2, ear_w=7.0,
           shaft_off=8.0, shaft_d=5.0, shaft_len=9.5, mass=30.0, flats=3.0)
M24 = dict(body_d=24.0, body_h=18.2, ear_span=30.0, ear_hole=3.2, ear_w=6.0,   # body_h measured: 19 mm incl. 0.8 flange
           shaft_off=6.0, shaft_d=3.0, shaft_len=8.5, mass=16.0)

# gear stages
J1_GEAR = dict(m=0.8, zp=12, zg=36)          # external spur, pinion on motor
J2_GEAR = dict(m1=0.8, z1=12, z2=36, m=1.0, zp=12, zg=40)   # 2-stage: 12T->36T (m0.8) / 12T->ring 40T (m1.0) = 1:10
J3_GEAR = dict(m1=0.8, z1=12, z2=24, m=0.8, zp=12, zg=40)   # 2-stage: 12T->24T/12T compound -> ring 40T = 1:6.67
J4_GEAR = dict(m=0.8, zp=12, zg=36)          # v5.3: wrist pitch 12T on the motor -> 36T on the J4 axis = 1:3
CD4 = J4_GEAR["m"] * (J4_GEAR["zp"] + J4_GEAR["zg"]) / 2   # 19.2: motor shaft sits this far below the J4 axis
GEAR4_X = (17.7, 22.2)                       # gear layer outside the J4 lid (pre-WR frame, x along J4)
FACE = 5.0                                     # gear face width

PLA_DENSITY = 1.24e-3 * 0.65                   # g/mm3, ~3 walls + 25 % infill


# ---------------------------------------------------------------- helpers
def involute_gear(m, z, internal=False, clearance=0.15, npts=8):
    """2D involute tooth outline (list of points), pitch radius m*z/2."""
    alpha = math.radians(20)
    rp = m * z / 2
    rb = rp * math.cos(alpha)
    ra = rp + (m if not internal else -m) + (0 if not internal else 0)
    rf = rp - 1.25 * m if not internal else rp + 1.25 * m
    if internal:
        ra, rf = rp - m + clearance, rp + 1.25 * m
    # half tooth angle at pitch circle (internal: the space is the "tooth")
    inv = lambda a: math.tan(a) - a
    half = math.pi / (2 * z) + inv(alpha)
    half += (0.08 / rp) if internal else -(0.08 / rp)   # ~0.16 mm backlash per mesh for printed teeth
    pts = []
    r_lo, r_hi = (max(rb, rf), ra) if not internal else (max(rb, ra), rf)
    for k in range(z):
        c = 2 * math.pi * k / z
        side = []
        for i in range(npts + 1):
            r = r_lo + (r_hi - r_lo) * i / npts
            a = math.acos(min(1, rb / r))
            side.append((r, half - inv(a)))
        # tooth (external) or tooth space (internal) centred at angle c
        flank_a = [(r, c - t) for r, t in side]
        flank_b = [(r, c + t) for r, t in reversed(side)]
        if not internal:
            pts += [(rf, c - half - 0.0)] if rf < rb else []
            pts += flank_a + flank_b
        else:
            pts += flank_a + flank_b
    xy = [(r * math.cos(a), r * math.sin(a)) for r, a in pts]
    # remove near duplicates
    clean = [xy[0]]
    for p in xy[1:]:
        if math.dist(p, clean[-1]) > 1e-3:
            clean.append(p)
    return clean


def generated_pinion(m, z, mate_z, mate_internal=False, clr=0.04, steps=360):
    """Small pinion (12T undercuts) cut by the envelope of its real mate over a full turn, so no tooth of the
    mate can ever dig into its root. Returns the 2D outline (list of points)."""
    from shapely.geometry import Polygon, Point
    from shapely import affinity
    from shapely.ops import unary_union
    P = Polygon(involute_gear(m, z)).buffer(0)
    if mate_internal:
        Q = Point(0, 0).buffer(m * mate_z / 2 + 3 * m, 256).difference(Polygon(involute_gear(m, mate_z, internal=True)).buffer(0))
        cd = m * (mate_z - z) / 2
    else:
        Q = Polygon(involute_gear(m, mate_z)).buffer(0)
        cd = m * (mate_z + z) / 2
    Q = Q.buffer(clr)
    ratio = z / mate_z
    def mate_at(a, off):    # mate in the pinion frame, pinion turned by a (deg)
        b = off + (a * ratio if mate_internal else -a * ratio)
        q = affinity.rotate(Q, b, origin=(0, 0))
        q = affinity.translate(q, cd, 0)
        return affinity.rotate(q, -a, origin=(0, 0))
    best = None
    for j in range(36):                                  # mesh phase of the mate
        off = 360 / mate_z * j / 36
        w = max(P.intersection(mate_at(a, off)).area for a in [360 / z * k / 12 for k in range(12)])
        if best is None or w < best[0]:
            best = (w, off)
    env = unary_union([mate_at(360 * k / steps, best[1]) for k in range(steps)])
    G = P.difference(env).simplify(0.01, preserve_topology=True)   # 0.01 mm: keeps the STEP small
    if G.geom_type != "Polygon":
        G = max(G.geoms, key=lambda g: g.area)
    return list(G.exterior.coords)[:-1]


def spur(m, z, face, bore=0.0, internal=False, ring_od=0.0, mate=None):
    """Gear solid along +Z, from z=0 to z=face. mate=(z, internal) -> undercut generated by the real mate."""
    pts = generated_pinion(m, z, *mate) if mate else involute_gear(m, z, internal=internal)
    prof = cq.Workplane("XY").polyline(pts).close().extrude(face)
    if not internal:
        g = prof
        if bore:
            g = g.cut(cq.Workplane("XY").circle(bore / 2).extrude(face))
        return g
    ring = cq.Workplane("XY").circle(ring_od / 2).extrude(face)
    # internal: tooth spaces are cut from a ring whose inner circle is the tip circle
    tip_r = m * z / 2 - m + 0.15
    ring = ring.cut(cq.Workplane("XY").circle(tip_r).extrude(face))
    return ring.cut(prof)


def stepper(M, name):
    """Motor body in its own frame: shaft along +Z at origin, body centre at
    (0, -shaft_off), top face (ears) at z=0, body below."""
    so = M["shaft_off"]
    body = cq.Workplane("XY").center(0, -so).circle(M["body_d"] / 2).extrude(-M["body_h"])
    ear = (cq.Workplane("XY").center(0, -so).rect(M["ear_span"] + M["ear_w"], M["ear_w"])
           .extrude(-0.8))
    ear = ear.cut(cq.Workplane("XY").pushPoints([(-M["ear_span"] / 2, -so), (M["ear_span"] / 2, -so)])
                  .circle(M["ear_hole"] / 2).extrude(-1))
    boss = cq.Workplane("XY").circle(M["shaft_d"] / 2 + 2.0).extrude(1.2)
    shaft = cq.Workplane("XY").workplane(offset=1.2).circle(M["shaft_d"] / 2).extrude(M["shaft_len"] - 1.2)
    if M.get("flats"):                                   # double-D shaft end (28BYJ-48: 3.0 across flats, last 6 mm)
        keep = cq.Workplane("XY").workplane(offset=M["shaft_len"] - 6).rect(M["flats"], 10).extrude(6)
        cut = cq.Workplane("XY").workplane(offset=M["shaft_len"] - 6).circle(M["shaft_d"]).extrude(6).cut(keep)
        shaft = shaft.cut(cut)
    cap = (cq.Workplane("XY").center(0, -so - M["body_d"] / 2 + 1).rect(14, 6)
           .extrude(-M["body_h"] + 2))            # wire exit cover
    return body.union(ear).union(boss).union(shaft).union(cap)


def place(wp, axis="Z", origin=(0, 0, 0), rot_about_axis=0.0):
    """Re-orient a solid modelled along +Z so that +Z maps to `axis`."""
    s = wp
    if rot_about_axis:
        s = s.rotate((0, 0, 0), (0, 0, 1), rot_about_axis)
    if axis == "Y":
        s = s.rotate((0, 0, 0), (1, 0, 0), -90)      # +Z -> +Y
    elif axis == "-Y":
        s = s.rotate((0, 0, 0), (1, 0, 0), 90)       # +Z -> -Y
    elif axis == "X":
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)       # +Z -> +X
    return s.translate(origin)


def WR(wp):
    """v5.3: wrist features of the forearm, modelled with J4 along +X, turned about the forearm axis"""
    return wp.rotate((0, 0, 0), (0, 0, 1), WRIST_ROT)


def WRp(p):
    a = math.radians(WRIST_ROT)
    return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a), p[2])


def cyl_y(r, y0, y1, x=0, z=0):
    return cq.Workplane("XZ", origin=(x, y1, z)).circle(r).extrude(y1 - y0)


def cyl_z(r, z0, z1, x=0, y=0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def cyl_x(r, x0, x1, y=0, z=0):
    return cq.Workplane("YZ", origin=(x0, y, z)).circle(r).extrude(x1 - x0)


def box(x0, x1, y0, y1, z0, z1, fillet=0.0):
    b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(
        ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    if fillet:
        try:
            b = b.edges("|Z").fillet(fillet)
        except Exception:
            pass
    return b


def rounded_bar_z(w_x, w_y, z0, z1, r):
    return (cq.Workplane("XY", origin=(0, 0, z0)).rect(w_x, w_y).extrude(z1 - z0)
            .edges("|Z").fillet(r))


def sector_y(r, a0, a1, y0, y1, x=0, z=0, n=24):
    """pie wedge about the Y axis; angle 0 = +Z, positive towards +X (same sense as Ry(q) acting on +Z)"""
    pts = [(0, 0)] + [(r * math.sin(math.radians(a0 + (a1 - a0) * i / n)), r * math.cos(math.radians(a0 + (a1 - a0) * i / n)))
                      for i in range(n + 1)]
    return cq.Workplane("XZ", origin=(x, y1, z)).polyline(pts).close().extrude(y1 - y0)


def cable(points, r):
    """cable bundle along a polyline (link frame, mm)"""
    out = None
    for a, b in zip(points[:-1], points[1:]):
        va, vb = cq.Vector(*a), cq.Vector(*b)
        d = vb - va
        if d.Length < 1e-6:
            continue
        seg = cq.Workplane(cq.Plane(origin=va.toTuple(), xDir=_perp(d), normal=d.normalized().toTuple())).circle(r).extrude(d.Length)
        seg = seg.union(cq.Workplane("XY").sphere(r).translate(vb.toTuple()))
        out = seg if out is None else out.union(seg)
    return out.union(cq.Workplane("XY").sphere(r).translate(points[0]))


def _perp(d):
    v = cq.Vector(1, 0, 0) if abs(d.normalized().x) < 0.9 else cq.Vector(0, 1, 0)
    return v.cross(d).normalized().toTuple()


CABLE = (0.85, 0.12, 0.10)
HW = (0.12, 0.12, 0.13)
BRASS = (0.80, 0.62, 0.25)
FASTENERS = []      # every screw / nut / insert: geometry for checks + BOM
HEAD = {2: (3.8, 2.0, 1.5), 3: (5.5, 3.0, 2.5)}          # head dia, head height, hex key
NUT = {2: (4.0, 1.6), 3: (5.5, 2.4)}                    # across flats, thickness


def screw(link, d, L, p, n, joins, removed=(), tapped=False, note="", bench=False):
    """socket head cap screw Md x L; p = point under the head (bearing face), n = direction into the parts"""
    FASTENERS.append(dict(type="screw", spec=f"M{d}x{L:g}", d=d, L=L, link=link, p=list(p), n=list(n),
                          joins=list(joins), removed=list(removed), tapped=tapped, note=note, bench=bench))


def insert(link, d, p, n, host, depth=None):
    """heat-set insert: p = mouth of the hole, n = direction into the host part"""
    dia, dep = INS_M3 if d == 3 else INS_M2
    depth = depth or dep
    FASTENERS.append(dict(type="insert", spec=f"insert M{d}", d=d, link=link, p=list(p), n=list(n),
                          dia=dia, depth=depth, joins=[host], removed=[]))


def nut(link, d, p, n, note=""):
    FASTENERS.append(dict(type="nut", spec=f"nut M{d}", d=d, link=link, p=list(p), n=list(n), joins=[], removed=[], note=note))


def _axis_solid(p, n, r, l0, l1):
    v = cq.Vector(*n).normalized()
    o = cq.Vector(*p) + v * l0
    return cq.Workplane(cq.Plane(origin=o.toTuple(), xDir=_perp(v), normal=v.toTuple())).circle(r).extrude(l1 - l0)


def fastener_solid(f):
    d, p, n = f["d"], f["p"], f["n"]
    if f["type"] == "screw":
        hd, hh, _ = HEAD[d]
        return _axis_solid(p, n, hd / 2, -hh, 0).union(_axis_solid(p, n, d / 2 - 0.05, 0, f["L"]))
    if f["type"] == "insert":
        return _axis_solid(p, n, f["dia"] / 2 - 0.02, 0.05, f["depth"] - 0.05).cut(_axis_solid(p, n, d / 2 + 0.02, -1, f["depth"] + 1))
    af, m = NUT[d]
    v = cq.Vector(*n).normalized()
    return (cq.Workplane(cq.Plane(origin=p, xDir=_perp(v), normal=v.toTuple())).polygon(6, af / math.cos(math.radians(30)))
            .extrude(m).cut(_axis_solid(p, n, d / 2 + 0.02, -1, m + 1)))
PARTS = {}      # name -> (link, workplane, kind)  kind: print / motor / buy


def add(name, link, wp, kind="print", color=(0.92, 0.92, 0.94)):
    PARTS[name] = dict(link=link, wp=wp, kind=kind, color=color)


WHITE = (0.93, 0.93, 0.95)
GREY = (0.32, 0.33, 0.36)
ACCENT = (0.95, 0.45, 0.10)
METAL = (0.70, 0.71, 0.73)
BLUE = (0.20, 0.35, 0.70)
PCB = (0.05, 0.35, 0.20)

# =============================================================== BASE (base_link)
g1 = J1_GEAR
cd1 = g1["m"] * (g1["zp"] + g1["zg"]) / 2              # 19.2 centre distance
base = cyl_z(BASE_R, 2.4, BASE_H).cut(cyl_z(BASE_R - WALL, 2.4, BASE_H - 3.0))
base = base.edges(">Z").fillet(3.0)
# collar = plain bearing for the turret + cable passage
J1_COLLAR = (8.25, 10.25)                 # bore / outer radius: plain bearing, the turret's hollow axle turns inside
base = base.union(cyl_z(J1_COLLAR[1], BASE_H - 3, BASE_H + 6.0)).cut(cyl_z(J1_COLLAR[0], 0, BASE_H + 7))
# J1 motor hole + ear screw bosses under the top plate
m1_xy = (-cd1, 0.0)
base = base.cut(cyl_z(M28["shaft_d"] / 2 + 3.0, BASE_H - 4, BASE_H + 1, *m1_xy))
for dx in (-M28["ear_span"] / 2, M28["ear_span"] / 2):
    # motor body centre is shaft_off further away from the axis (-X), ears along Y
    pt = (m1_xy[0] - M28["shaft_off"], dx)
    # M3 screw from below through the motor ear, nut trapped flush in the top plate
    base = base.cut(cyl_z(M3_CLR / 2, BASE_H - 4, BASE_H + 1, *pt))
    base = base.cut(cq.Workplane("XY", origin=(pt[0], pt[1], BASE_H - 2.4)).transformed(rotate=(0, 0, 90)).polygon(6, 6.5).extrude(2.5))
    ez = BASE_H - 3 - 0.8
    screw("base_link", 3, 6, (pt[0], pt[1], ez), (0, 0, 1), ["motor_J1_28BYJ48", "base_shell"], removed=["base_bottom"],
          note="nut first into the trap from the top (before the turret goes on)")
    nut("base_link", 3, (pt[0], pt[1], BASE_H - 2.4), (0, 0, 1))
# bosses for the bottom plate (M3 inserts) and for the base PCB (M2)
BOSS_R = BASE_R - 9
for a in (45, 135, 225, 315):
    p = (BOSS_R * math.cos(math.radians(a)), BOSS_R * math.sin(math.radians(a)))
    base = base.union(cyl_z(4.0, 4.4, BASE_H - 3, *p)).cut(cyl_z(INS_M3[0] / 2, 4.4, 4.4 + INS_M3[1], *p)).cut(
        cyl_z(1.7, 4.4, 12.5, *p))
    insert("base_link", 3, (p[0], p[1], 4.4), (0, 0, 1), "base_shell")
    screw("base_link", 3, 8, (p[0], p[1], 3.2), (0, 0, 1), ["base_bottom", "base_shell"])
for p in ((8, -14), (8, 14), (34, -14), (34, 14)):   # 26 x 28 hole pattern (perfboard 40x34)
    base = base.union(cyl_z(2.8, BASE_H - 3 - 7, BASE_H - 3, *p)).cut(
        cyl_z(INS_M2[0] / 2, BASE_H - 3 - 7, BASE_H - 3 - 7 + INS_M2[1], *p))
    insert("base_link", 2, (p[0], p[1], BASE_H - 3 - 7), (0, 0, 1), "base_shell")
    screw("base_link", 2, 5, (p[0], p[1], BASE_H - 3 - 8.8), (0, 0, 1), ["pcb_base_595_drivers", "base_shell"], removed=["base_bottom"])
# power cable entry (grommet) at the back
base = base.cut(cyl_x(3.5, -BASE_R - 1, -BASE_R + 4, 22, 9))
add("base_shell", "base_link", base, color=WHITE)

bottom = cyl_z(BASE_R, 0, 2.4)
for a in (45, 135, 225, 315):
    p = (BOSS_R * math.cos(math.radians(a)), BOSS_R * math.sin(math.radians(a)))
    bottom = bottom.union(cyl_z(4.5, 2.4, 4.4, *p))                       # pad: screw head sits flush in the bottom
    bottom = bottom.cut(cyl_z(M3_CLR / 2, 0, 5, *p)).cut(cyl_z(3.1, -0.1, 3.2, *p))
# 3 feet outside the shell: bolt the robot to the desk / a board (M3 + nut through a board, or 3x wood screw 3 mm)
DESK_BOLT_R = BASE_R + 5.5
for a in (0, 120, 240):
    c, sn = math.cos(math.radians(a)), math.sin(math.radians(a))
    p = (DESK_BOLT_R * c, DESK_BOLT_R * sn)
    foot = cyl_z(6.0, 0, 5.0, *p).union(box(-6, 6, -6, 6, 0, 5.0).rotate((0, 0, 0), (0, 0, 1), a)
                                       .translate(((BASE_R - 1) * c, (BASE_R - 1) * sn, 0)))
    foot = foot.cut(cyl_z(BASE_R + 0.2, 2.4, 6))                         # stays clear of the shell wall
    bottom = bottom.union(foot).cut(cyl_z(M3_CLR / 2, -1, 6, *p)).cut(cyl_z(3.1, 3.2, 6, *p))
    screw("base_link", 3, 16, (p[0], p[1], 3.2), (0, 0, -1), ["base_bottom", "desk"], bench=True,
          note="into the desk / base board: M3x16 + nut under a board, or a 3 mm wood screw")
add("base_bottom", "base_link", bottom, color=GREY)

m1 = place(stepper(M28, "J1"), "Z", (m1_xy[0], 0, BASE_H - 3), rot_about_axis=-90)
add("motor_J1_28BYJ48", "base_link", m1, kind="motor", color=BLUE)
pin1 = spur(g1["m"], g1["zp"], FACE, mate=(g1["zg"], False)).translate((m1_xy[0], 0, BASE_H + 1.0))
# 28BYJ-48 shaft: Ø5 with two flats 3.0 mm apart (datasheet) -> double-D bore, +0.05 for a snug push fit
# (double-D bore is cut after phasing, aligned with the motor flats)
add("gear_J1_pinion_12T", "base_link", pin1, color=ACCENT)
pcb0 = box(1, 41, -16, 16, BASE_H - 3 - 8.8, BASE_H - 3 - 7.2)
for p in ((8, -14), (8, 14), (34, -14), (34, 14)):
    pcb0 = pcb0.cut(cyl_z(M2_CLR / 2, 0, 30, *p))
add("pcb_base_595_drivers", "base_link", pcb0, kind="buy", color=PCB)

# =============================================================== TURRET (link1)
# Gear rules for a 0.4 mm nozzle: module >= 0.8, face width 5-6 mm, pinions >= 12 teeth.
# v5 shoulder: TWO identical 24BYJ48 in drums on both sides (mirror image), each with its own
# 12T->36T (m0.8, in the drum) + 12T->ring 40T (m1.0, between cheek and arm) train = 1:10 per side.
# Both motors run from the same 4 driver outputs (wired in parallel) -> they step together.
g2 = J2_GEAR
cd2 = g2["m"] * (g2["zg"] - g2["zp"]) / 2           # 14: idler to joint axis
cd2a = g2["m1"] * (g2["z1"] + g2["z2"]) / 2         # 19.2: motor shaft to idler
W_HUB = 5.0                                          # upper arm half width at the shoulder
LAY_B = (W_HUB + 1.4, W_HUB + 9.4)                   # (+Y side) 12T m1 inside the ring
CHEEK_IN = LAY_B[1] + 0.6                            # 15.0
CHEEK_T = 6.0
CHEEK_OUT = CHEEK_IN + CHEEK_T                       # 20.6
LAY_A = (CHEEK_OUT + 2.7, CHEEK_OUT + 8.7)           # 36T + motor pinion, inside the drum
PLATE2 = (LAY_A[1] + 0.2, LAY_A[1] + 4.2)            # removable motor plate
EAR2 = PLATE2[1]                                     # motor ear face
CAP2_IN = EAR2 + M24["body_h"] + 0.5
DRUM2_R = 32.0
LUG_R = 27.0
PLATE_LUGS = (30, 135, 225)
CAP_LUGS = (0, 120, 240)
D45 = (math.cos(math.radians(45)), math.sin(math.radians(45)))
SZ = SHOULDER_Z


def motor_on_y(M, shaft_xz, y_face, d):
    """Stepper with its shaft along +Y at shaft_xz (x, z), ear face at y_face,
    body centre pushed in direction d (unit vector in the XZ plane)."""
    th = math.degrees(math.atan2(d[0], d[1]))
    return (stepper(M, "").rotate((0, 0, 0), (1, 0, 0), -90)
            .rotate((0, 0, 0), (0, 1, 0), th).translate((shaft_xz[0], y_face, shaft_xz[1])))


def mirror_y(wp):
    return wp.mirror("XZ")


def both_screw(link, d, L, p, n, joins_fn, removed_fn=lambda s: [], tapped=False, note=""):
    """register a fastener on the -Y side (as given) and its mirror image on +Y"""
    for sd, nm in ((-1, "L"), (1, "R")):
        pp = (p[0], -p[1] if sd > 0 else p[1], p[2])
        nn = (n[0], -n[1] if sd > 0 else n[1], n[2])
        screw(link, d, L, pp, nn, joins_fn(nm), removed=removed_fn(nm), tapped=tapped, note=note)


def both_insert(link, d, p, n, host):
    for sd in (-1, 1):
        insert(link, d, (p[0], -p[1] if sd > 0 else p[1], p[2]), (n[0], -n[1] if sd > 0 else n[1], n[2]), host)


tur_gear = spur(g1["m"], g1["zg"], FACE, bore=2 * J1_COLLAR[1] + 0.5).translate((0, 0, 1.0))
J1_AXLE = (2.9, 8.0)                                  # hollow axle of the turret: cable bore / outer radius (v5.1: bore 5.8 -> ~1 mm walls round the inserts)
J1_INS_R = 5.45                                       # retainer-screw inserts in the axle end
AXLE_BOT = -3.4                                       # link1 z of the axle end (just under the base ceiling)
turret = cyl_z(29.0, 1.0 + FACE, 1.0 + FACE + 4.0)
turret = turret.union(cyl_z(J1_AXLE[1], AXLE_BOT, 1.0 + FACE + 0.1))
turret = turret.cut(cyl_z(J1_AXLE[0], AXLE_BOT - 1, 20))
turret = turret.union(tur_gear)
turret = turret.union(cyl_z(29.0, 3.0, 1.0 + FACE + 4).cut(cyl_z(27.2, 0, 20)))   # skirt hides the J1 pinion (clears the J1 screw tips)
# retainer washer under the base ceiling: 2x M2 into inserts in the axle end -> turret cannot lift or tip
for a in (120, 240):
    p = (J1_INS_R * math.cos(math.radians(a)), J1_INS_R * math.sin(math.radians(a)))
    turret = turret.cut(cyl_z(INS_M2[0] / 2, AXLE_BOT - 0.1, AXLE_BOT + INS_M2[1], *p)).cut(cyl_z(0.9, AXLE_BOT, AXLE_BOT + 5.5, *p))
    insert("link1", 2, (p[0], p[1], AXLE_BOT), (0, 0, 1), "turret")
    screw("link1", 2, 6, (p[0], p[1], AXLE_BOT - 2.5), (0, 0, 1), ["j1_retainer_washer", "turret"], removed=["base_bottom"])
top = 1.0 + FACE + 4.0                                # 9.5
CH_Z = (top - 3.8, top - 0.6)                         # bus channel in the disk, 3.2 mm high under a 0.6 skin
idler2 = (-cd2, SZ)                                   # 36T/12T idler behind the axis
shaft2 = (idler2[0] + cd2a, SZ)                       # motor shaft, 5.2 mm in front of the axis
BODY2 = (0.0, -1.0)                                   # motor body down: wire exit towards the drum floor
body_c2 = (shaft2[0] + M24["shaft_off"] * BODY2[0], shaft2[1] + M24["shaft_off"] * BODY2[1])
EARS2 = [(body_c2[0] + k * M24["ear_span"] / 2, body_c2[1]) for k in (-1, 1)]
lug = lambda r, a: (r * math.sin(math.radians(a)), SZ + r * math.cos(math.radians(a)))

# ---- one side (-Y), mirrored afterwards
half = cyl_y(DRUM2_R, -CHEEK_OUT, -CHEEK_IN, 0, SZ)                                   # cheek = closed drum end
half = half.union(box(-24, 24, -CHEEK_OUT, -CHEEK_IN, top - 0.5, SZ))
drum = cyl_y(DRUM2_R, -CAP2_IN, -CHEEK_OUT, 0, SZ).cut(cyl_y(DRUM2_R - WALL, -CAP2_IN - 0.1, -CHEEK_OUT + 0.01, 0, SZ))
half = half.union(drum)
half = half.cut(cyl_y(5.1, -CHEEK_OUT - 1, -CHEEK_IN + 1, 0, SZ))                    # pin seat
half = half.cut(cyl_y(4.15, -CHEEK_OUT - 1, -CHEEK_IN + 1, *idler2))                 # bearing for the 36T hub
for a in PLATE_LUGS:                                                                  # lugs for the motor plate
    p = lug(LUG_R, a)
    half = half.union(cyl_y(3.0, -PLATE2[0], -PLATE2[0] + 6.2, *p)).cut(cyl_y(INS_M2[0] / 2, -PLATE2[0] - 0.1, -PLATE2[0] + INS_M2[1], *p))
    half = half.cut(cyl_y(1.2, -PLATE2[0], -PLATE2[0] + 5.8, *p))                       # v5.1: M2x8, tip room past the insert
for a in CAP_LUGS:                                                                    # lugs for the cap
    p = lug(LUG_R, a)
    half = half.union(cyl_y(3.0, -CAP2_IN, -CAP2_IN + 6, *p)).cut(cyl_y(INS_M2[0] / 2, -CAP2_IN - 0.1, -CAP2_IN + INS_M2[1], *p))
# pin keeper insert (outer face of the cheek, above the pin)
half = half.cut(cyl_y(INS_M2[0] / 2, -CHEEK_OUT - 0.1, -CHEEK_OUT + INS_M2[1], 0, SZ + 9.5))
# motor leads: along the drum floor, under the plate, through the cheek, into the disk, to the centre bore
half = half.cut(box(shaft2[0] - 3.5, shaft2[0] + 3.5, -CAP2_IN, 0, 4.3, CH_Z[1]))
half = half.cut(box(-3.5, shaft2[0] + 3.5, -6, 0, 4.3, CH_Z[1]))
turret = turret.union(half).union(mirror_y(half))
# +Y cheek only: bus channel up to the pin window
turret = turret.cut(box(-3.5, 3.5, 0, CHEEK_IN + 4.6, 4.3, CH_Z[1]))
for sd in (-1, 1):   # J2 motor lead channels: along the drum floor, under the plate, through the disk to the centre bore
    y0, y1 = sorted((0, sd * (CAP2_IN - 0.5)))
    turret = turret.cut(box(shaft2[0] - 3.5, shaft2[0] + 3.5, y0, y1, 4.3, CH_Z[1]))
    y0, y1 = sorted((0, sd * 6))
    turret = turret.cut(box(-3.5, shaft2[0] + 3.5, y0, y1, 4.3, CH_Z[1]))
turret = turret.cut(cyl_z(cd1 + 2.6, 1.0 + FACE - 0.05, 1.0 + FACE + 1.2).cut(cyl_z(cd1 - 2.6, 0, 20)))   # groove: J1 motor shaft tip
turret = turret.cut(box(-3.0, 3.0, CHEEK_IN + 1.4, CHEEK_IN + 4.6, 4.3, SZ))
add("turret", "link1", turret, color=WHITE)
for a in PLATE_LUGS:
    p = lug(LUG_R, a)
    both_insert("link1", 2, (p[0], -PLATE2[0], p[1]), (0, 1, 0), "turret")
    both_screw("link1", 2, 8, (p[0], -PLATE2[1], p[1]), (0, 1, 0), lambda nm: [f"plate_J2{nm}_motor", "turret"],
               removed_fn=lambda nm: [f"cap_J2{nm}_drum"])
for a in CAP_LUGS:
    p = lug(LUG_R, a)
    both_insert("link1", 2, (p[0], -CAP2_IN, p[1]), (0, 1, 0), "turret")
    both_screw("link1", 2, 6, (p[0], -CAP2_IN - 2.0, p[1]), (0, 1, 0), lambda nm: [f"cap_J2{nm}_drum", "turret"])
both_insert("link1", 2, (0, -CHEEK_OUT, SZ + 9.5), (0, 1, 0), "turret")
both_screw("link1", 2, 5, (0, -CHEEK_OUT - 1.8, SZ + 9.5), (0, 1, 0), lambda nm: [f"keeper_J2{nm}_pin", "turret"],
           removed_fn=lambda nm: [f"cap_J2{nm}_drum", f"plate_J2{nm}_motor", f"motor_J2{nm}_24BYJ48", f"gear_J2{nm}_pinion_12T",
                                  f"gear_J2{nm}_36T_hub"])
for (ex, ez) in EARS2:
    for nm, sd in (("L", 1), ("R", -1)):
        insert("link1", 2, (ex, -sd * EAR2, ez), (0, sd, 0), f"plate_J2{nm}_motor")
    both_screw("link1", 2, 4, (ex, -EAR2 - 0.8, ez), (0, 1, 0), lambda nm: [f"motor_J2{nm}_24BYJ48", f"plate_J2{nm}_motor"],
               removed_fn=lambda nm: [f"cap_J2{nm}_drum"], note="washer under the head")

washer = cyl_z(11.0, AXLE_BOT - 2.5, AXLE_BOT).cut(cyl_z(J1_AXLE[0], AXLE_BOT - 3, AXLE_BOT + 1))
for a in (120, 240):
    washer = washer.cut(cyl_z(M2_CLR / 2, AXLE_BOT - 3, AXLE_BOT + 1, J1_INS_R * math.cos(math.radians(a)), J1_INS_R * math.sin(math.radians(a))))
add("j1_retainer_washer", "link1", washer, color=GREY)

ON_Y = lambda wp, x, y0, z: wp.rotate((0, 0, 0), (1, 0, 0), -90).translate((x, y0, z))
plate = cyl_y(DRUM2_R - WALL - 0.2, -PLATE2[1], -PLATE2[0], 0, SZ)
plate = plate.cut(cyl_y(M24["shaft_d"] / 2 + 2.5, -PLATE2[1] - 1, -PLATE2[0] + 1, *shaft2))
for a in PLATE_LUGS:
    plate = plate.cut(cyl_y(M2_CLR / 2, -PLATE2[1] - 1, -PLATE2[0] + 1, *lug(LUG_R, a)))
for (ex, ez) in EARS2:
    plate = plate.cut(cyl_y(INS_M2[0] / 2, -PLATE2[1] - 0.1, -PLATE2[0] + 0.1, ex, ez))
plate = plate.cut(box(shaft2[0] - 4, shaft2[0] + 4, -PLATE2[1] - 1, -PLATE2[0] + 1, SZ - DRUM2_R, SZ - 22))    # lead notch
cap = cyl_y(DRUM2_R, -CAP2_IN - 2.0, -CAP2_IN, 0, SZ)
for a in CAP_LUGS:
    cap = cap.cut(cyl_y(M2_CLR / 2, -CAP2_IN - 3, -CAP2_IN + 1, *lug(LUG_R, a)))
keeper = box(-4, 4, -CHEEK_OUT - 1.8, -CHEEK_OUT, SZ + 2.5, SZ + 12.5).cut(cyl_y(M2_CLR / 2, -CHEEK_OUT - 3, -CHEEK_OUT + 1, 0, SZ + 9.5))
keeper = keeper.union(box(-0.9, 0.9, -CHEEK_OUT - 0.01, -CHEEK_OUT + 0.9, SZ + 3.1, SZ + 4.95))       # tongue: stops the pin turning
pin36 = spur(g2["m1"], g2["z2"], LAY_A[1] - LAY_A[0], bore=0)
hubg = (pin36.union(cq.Workplane("XY").circle(4.0).extrude(LAY_A[0] - CHEEK_IN + 0.2).translate((0, 0, -(LAY_A[0] - CHEEK_IN + 0.2))))
        .union(cq.Workplane("XY").polygon(6, 5.0 / math.cos(math.radians(30))).extrude(8.0).translate((0, 0, -(LAY_A[0] - CHEEK_IN + 0.2) - 8.0))))
g12 = spur(g2["m"], g2["zp"], LAY_B[1] - LAY_B[0], bore=0, mate=(g2["zg"], True)).cut(cq.Workplane("XY").polygon(6, 5.2 / math.cos(math.radians(30))).extrude(20).translate((0, 0, -5)))
pin12 = spur(g2["m1"], g2["z1"], LAY_A[1] - LAY_A[0], bore=M24["shaft_d"], mate=(g2["z2"], False))
# gears for the -Y side: modelled along +Z, ON_Y puts z=0 at y0
side_parts = {
    "plate_J2{}_motor": (plate, "print", GREY),
    "cap_J2{}_drum": (cap, "print", GREY),
    "keeper_J2{}_pin": (keeper, "print", ACCENT),
    "motor_J2{}_24BYJ48": (motor_on_y(M24, shaft2, -EAR2, (0, -1)), "motor", BLUE),
    "gear_J2{}_pinion_12T": (ON_Y(pin12, shaft2[0], -LAY_A[1], shaft2[1]), "print", ACCENT),
    "gear_J2{}_36T_hub": (ON_Y(hubg.mirror("XY"), idler2[0], -LAY_A[1], idler2[1]) if False else None, "print", ACCENT),
    "gear_J2{}_12T_m1": (ON_Y(g12, idler2[0], -LAY_B[1], idler2[1]), "print", ACCENT),
}
# 36T + hub + hex, -Y side: gear face at -LAY_A, hub runs towards +Y through the cheek, hex into the 12T
g36 = spur(g2["m1"], g2["z2"], LAY_A[1] - LAY_A[0], bore=0)
hub36 = cyl_z(4.0, LAY_A[1] - LAY_A[0], LAY_A[1] - CHEEK_IN + 0.2)
hex36 = cq.Workplane("XY", origin=(0, 0, LAY_A[1] - CHEEK_IN + 0.2)).polygon(6, 5.0 / math.cos(math.radians(30))).extrude(LAY_B[1] - LAY_B[0])
side_parts["gear_J2{}_36T_hub"] = (ON_Y(g36.union(hub36).union(hex36), idler2[0], -LAY_A[1], idler2[1]), "print", ACCENT)
for key, (wp, kind, col) in side_parts.items():
    add(key.format("L"), "link1", wp, kind=kind, color=col)
    add(key.format("R"), "link1", mirror_y(wp), kind=kind, color=col)

ARM_Y0 = -W_HUB
pin_len = CHEEK_OUT
hollow_pin = cyl_y(5.0, -pin_len, pin_len, 0, SZ).cut(cyl_y(3.0, -pin_len - 1, pin_len + 1, 0, SZ))
hollow_pin = hollow_pin.cut(box(-2.8, 2.8, CHEEK_IN + 1.4, CHEEK_IN + 4.6, SZ - 6, SZ))        # window into the +Y cheek channel
hollow_pin = hollow_pin.cut(sector_y(6.0, -142, 142, -3.2, 3.2, 0, SZ))                      # exit slot into the arm channel
for sd in (-1, 1):
    y0, y1 = sorted((sd * (pin_len - 1.0), sd * (pin_len + 0.1)))
    hollow_pin = hollow_pin.cut(box(-1.0, 1.0, y0, y1, SZ + 3.0, SZ + 5.1))                  # notch for the keeper tongue
add("pin_J2_hollow_cable_axle", "link1", hollow_pin, color=METAL)

# =============================================================== UPPER ARM (link2)
RING2_OD = 2 * (g2["m"] * g2["zg"] / 2 + 1.25 * g2["m"] + 1.8)
ARM_HALF_Y = W_HUB
ua = rounded_bar_z(20, 2 * W_HUB, 0, L1 - 18, 4.5)
ua = ua.union(cyl_y(14, -W_HUB, W_HUB))                             # shoulder hub
ua = ua.union(cyl_y(RING2_OD / 2, -W_HUB - 1.2, W_HUB + 1.2))         # cup back walls (both sides)
ua = ua.union(box(-9, 9, -W_HUB, W_HUB, -19, 0))                   # tail
cup2 = spur(g2["m"], g2["zg"], LAY_B[1] - LAY_B[0] + 0.2, internal=True, ring_od=RING2_OD)
ua = ua.union(ON_Y(cup2, 0, LAY_B[0] - 0.2, 0)).union(ON_Y(cup2, 0, -LAY_B[1], 0))
# elbow yoke: wide -Y cheek carries the J3 gear train, forearm sits in the slot
g3 = J3_GEAR
cd3 = g3["m"] * (g3["zg"] - g3["zp"]) / 2            # 11.2 idler to elbow axis
cd3a = g3["m1"] * (g3["z1"] + g3["z2"]) / 2         # 14.4 motor shaft to idler
E_IN = 8.5                                            # +Y inner face at the elbow
E_IN_M = 16.2                                         # -Y inner face (gear side)
E_TH_M, E_TH_P = 3.5, 6.0
LAY3_A = (-E_IN_M + 0.2, -E_IN_M + 5.2)
LAY3_B = (-E_IN_M + 5.4, -E_IN_M + 11.0)
DRUM3_R = 26.5
y3 = -E_IN_M - E_TH_M
ua = ua.union(box(-12, 12, y3, E_IN + E_TH_P, L1 - 44, L1 - 10, fillet=3))
ua = ua.union(cyl_y(12, -E_IN_M, E_IN + E_TH_P, 0, L1))
ua = ua.union(cyl_y(DRUM3_R, y3, -E_IN_M, 0, L1))                 # -Y cheek = drum end wall
ua = ua.cut(box(-40, 40, -E_IN_M, E_IN, L1 - 38, L1 + 40))       # deep slot: forearm folds into the upper arm
ua = ua.cut(box(-5, 5, -3.2, 3.2, 2, L1 - 39))                    # cable channel up the arm
ua = ua.cut(cyl_y(5.1, -LAY_B[1] - 1, LAY_B[1] + 1))             # through pin = shoulder bearing + cables
drum3 = cyl_y(DRUM3_R, y3 - M24["body_h"] - 3.0, y3, 0, L1)
drum3 = drum3.cut(cyl_y(DRUM3_R - WALL, y3 - M24["body_h"] - 3.1, y3 + 0.1, 0, L1))
ua = ua.union(drum3)
idler3 = (-cd3 * D45[0], L1 - cd3 * D45[1])
shaft3 = (idler3[0] + cd3a * D45[0], idler3[1] + cd3a * D45[1])
BODY3 = (1.0, 0.0)                                              # motor body forward, idler screw stays free
body_c3 = (shaft3[0] + M24["shaft_off"] * BODY3[0], shaft3[1] + M24["shaft_off"] * BODY3[1])
ua = ua.cut(cyl_y(M24["shaft_d"] / 2 + 3.6, y3 - 0.5, -E_IN_M + 0.1, *shaft3))
ua = ua.cut(cyl_y(M3_CLR / 2, y3 - 0.5, -E_IN_M + 0.1, *idler3))
for k in (-1, 1):
    p = (body_c3[0] + k * M24["ear_span"] / 2 * -BODY3[1], body_c3[1] + k * M24["ear_span"] / 2 * BODY3[0])
    ua = ua.cut(cyl_y(INS_M2[0] / 2, y3 - 0.1, y3 + INS_M2[1], *p)).cut(cyl_y(1.0, y3, y3 + INS_M2[1] + 0.8, *p))
    insert("link2", 2, (p[0], y3, p[1]), (0, 1, 0), "upper_arm")
    screw("link2", 2, 5, (p[0], y3 - 0.8, p[1]), (0, 1, 0), ["motor_J3_24BYJ48", "upper_arm"], removed=["cap_J3_drum"])
ua = ua.union(cyl_y(4.2, y3 - 2.5, y3, *idler3)).cut(cyl_y(INS_M3[0] / 2, y3 - 2.6, y3 - 2.5 + INS_M3[1], *idler3))
insert("link2", 3, (idler3[0], y3 - 2.5, idler3[1]), (0, 1, 0), "upper_arm")
screw("link2", 3, 16, (idler3[0], y3 - 2.5, idler3[1]), (0, 1, 0), ["gear_J3_compound_24T_12T", "upper_arm"], removed=["cap_J3_drum"],
      note="grease the shank: the compound gear turns on it")
CAP3_Y = y3 - M24["body_h"] - 3.0
for a in (0, 120, 240):
    p = (22.5 * math.sin(math.radians(a)), L1 + 22.5 * math.cos(math.radians(a)))
    ua = ua.union(cyl_y(3.0, CAP3_Y, CAP3_Y + 6, *p)).cut(cyl_y(INS_M2[0] / 2, CAP3_Y - 0.1, CAP3_Y + INS_M2[1], *p))
    insert("link2", 2, (p[0], CAP3_Y, p[1]), (0, 1, 0), "upper_arm")
    screw("link2", 2, 6, (p[0], CAP3_Y - 2.0, p[1]), (0, 1, 0), ["cap_J3_drum", "upper_arm"])
for sx in (-1, 1):
    ua = ua.cut(cyl_y(INS_M2[0] / 2, E_IN + E_TH_P - INS_M2[1], E_IN + E_TH_P + 0.1, sx * 7.5, L1))
    insert("link2", 2, (sx * 7.5, E_IN + E_TH_P, L1), (0, -1, 0), "upper_arm")
    screw("link2", 2, 6, (sx * 7.5, E_IN + E_TH_P + 2.0, L1), (0, -1, 0), ["pin_J3_hollow_cable_axle", "upper_arm"], removed=["pcb_freenove_esp32s3_cam"])
ua = ua.cut(cyl_y(5.1, E_IN - 0.5, E_IN + E_TH_P + 0.5, 0, L1))  # hollow pin seat elbow (+Y)
# cable route: arm channel -> cross channel at z 37-41 -> up inside the +Y elbow cheek -> hollow pin
ua = ua.cut(box(-2.5, 2.5, y3 - 4.5, E_IN + E_TH_P - 1, L1 - 43, L1 - 39))
ua = ua.cut(box(-2.5, 2.5, E_IN + 1, E_IN + E_TH_P - 1, L1 - 43, L1))
# J3 motor leads: duct under the drum, from the drum cavity down to the cross channel
ua = ua.union(box(4, 12, y3 - 6, y3, L1 - 44, L1 - DRUM3_R + 4))
ua = ua.cut(box(6, 10, y3 - 4.5, y3 - 0.5, L1 - 43, L1 - DRUM3_R + 6.5))
ua = ua.cut(box(5, 13, y3 - 4.5, y3 - 0.5, L1 - DRUM3_R + 0.5, L1 - DRUM3_R + 8))   # wide mouth inside the drum
ua = ua.cut(box(-2.5, 10, y3 - 4.5, y3 - 0.5, L1 - 43, L1 - 39))
add("upper_arm", "link2", ua, color=WHITE)
cap3 = cyl_y(DRUM3_R, y3 - M24["body_h"] - 5.0, y3 - M24["body_h"] - 3.0, 0, L1)
for a in (0, 120, 240):
    cap3 = cap3.cut(cyl_y(M2_CLR / 2, CAP3_Y - 3, CAP3_Y + 1, 22.5 * math.sin(math.radians(a)), L1 + 22.5 * math.cos(math.radians(a))))
add("cap_J3_drum", "link2", cap3, color=GREY)
add("motor_J3_24BYJ48", "link2", motor_on_y(M24, shaft3, y3, BODY3), kind="motor", color=BLUE)
add("gear_J3_pinion_12T", "link2",
    ON_Y(spur(g3["m1"], g3["z1"], LAY3_A[1] - LAY3_A[0], bore=M24["shaft_d"], mate=(g3["z2"], False)), shaft3[0], LAY3_A[0], shaft3[1]), color=ACCENT)
comp3 = spur(g3["m1"], g3["z2"], LAY3_A[1] - LAY3_A[0], bore=3.2).union(
    spur(g3["m"], g3["zp"], LAY3_B[1] - LAY3_A[0] - 0.2, bore=3.2, mate=(g3["zg"], True)))
add("gear_J3_compound_24T_12T", "link2", ON_Y(comp3, idler3[0], LAY3_A[0], idler3[1]), color=ACCENT)
add("pin_J3_hollow_cable_axle", "link2",
    cyl_y(5.0, -4.0, E_IN + E_TH_P, 0, L1).union(
        cyl_y(10.5, E_IN + E_TH_P, E_IN + E_TH_P + 2.0, 0, L1).cut(cyl_y(M2_CLR / 2, 0, 40, -7.5, L1)).cut(
            cyl_y(M2_CLR / 2, 0, 40, 7.5, L1))).cut(cyl_y(3.0, -5, 20, 0, L1)).cut(
        box(-2.5, 2.5, E_IN + 1, E_IN + E_TH_P - 1, L1 - 6, L1)).cut(
        sector_y(6.0, -104, 176, -2.8, 2.8, 0, L1)), color=METAL)

# =============================================================== FOREARM (link3)
FA_HALF_Y = 5.0
RING3_OD = 2 * (g3["m"] * g3["zg"] / 2 + 1.25 * g3["m"] + 1.8)
fa = rounded_bar_z(18, 2 * FA_HALF_Y, 0, L2 - 21, 4.5)
fa = fa.union(cyl_y(11, -FA_HALF_Y, FA_HALF_Y))
cup3 = spur(g3["m"], g3["zg"], LAY3_B[1] - LAY3_B[0] + 0.2, internal=True, ring_od=RING3_OD)
fa = fa.union(ON_Y(cup3, 0, LAY3_B[0], 0))
fa = fa.union(cyl_y(RING3_OD / 2, -FA_HALF_Y, -FA_HALF_Y + 1.2))   # cup back wall
fa = fa.cut(cyl_y(5.1, -FA_HALF_Y - 1, FA_HALF_Y + 1))          # long hollow pin = elbow bearing + cables
fa = fa.cut(box(-4, 4, -2.8, 2.8, 4, L2 - 14))                    # cable channel
# wrist housing: holds the J4 24BYJ48, shaft along +X on the J4 axis (z = L2)
WH_Y = 21.5
WX = 4.0                                   # v5.1: measured 24BYJ48 is 19 mm tall -> +X side of the wrist moved out by WX
wh = box(-9.5, 9.5 + WX, -WH_Y, WH_Y, L2 - CD4 - 8.4, L2, fillet=4).union(cyl_x(12.8, -9.5, 9.5 + WX, 0, L2))
wh = wh.cut(box(-7.5, 9.6 + WX, -WH_Y + 2, WH_Y - 2, L2 - CD4 - 6.4, L2))       # motor pocket (lid on +X)
wh = wh.cut(cyl_x(10.8, -7.5, 9.6 + WX, 0, L2))
fa = fa.union(WR(wh))
fa = fa.cut(WR(box(-7.5, 9.6 + WX, -WH_Y + 2, WH_Y - 2, L2 - CD4 - 6.4, L2 - 8)))   # v5.3: lower pocket also through the forearm beam
# hollow pivot boss for the -X ear: bearing + SG90 wire passage (wire leaves through a side slot)
fa = fa.union(WR(cyl_x(5.4, -15.5, -9.0, 0, L2))).cut(WR(cyl_x(1.9, -15.6, -7.4, 0, L2)))
fa = fa.cut(box(-10.5, -3.5, -2.5, 2.5, 28, 34))                  # exit from the channel to the boards
fa = fa.cut(WR(cyl_x(M24["shaft_d"] / 2 + 3.2, 9.0 + WX, 12 + WX, 0, L2 - CD4)))
# v5.2: ESP32-S3 board moved off the -X face (side mount on +Y, see ESP_SIDE below), so the elbow folds +-130
# MPU6050 pad on the +X face (fits through the elbow slot)
fa = fa.union(box(9, 11, -8, 8, 20, 40))
fa = fa.cut(WR(box(-7.4, 4, -2.8, 2.8, 49, 60.5)))                    # motor-pocket floor: J4 + SG90 leads drop into the channel
NPN_HOLES = ((-4.0, 37.5), (6.5, 49.0))   # v5.3: board 2.5 mm shorter (under the lowered J4 housing)                           # forearm 595/NPN perfboard: 2x M2 on standoffs
fa = fa.union(box(-10.0, -6.0, -7.5, 9.0, 27.5, 53.0))           # v5.2: pad for the 595 board (z >= 27.5 stays clear of the elbow at -130)
fa = fa.cut(box(-10.5, -3.5, -2.5, 2.5, 28, 34))                  # exit from the channel to the 595 board (re-cut through the pad)
for (py, pz) in NPN_HOLES:
    fa = fa.union(cyl_x(2.6, -10.0, -8.0, py, pz)).cut(cyl_x(INS_M2[0] / 2, -10.1, -10.0 + INS_M2[1], py, pz))
    insert("link3", 2, (-10.0, py, pz), (1, 0, 0), "forearm")
    screw("link3", 2, 5, (-11.6, py, pz), (1, 0, 0), ["pcb_forearm_595_npn", "forearm"])
MPU_HOLES = ((-7.62, 38.2), (7.62, 38.2))                         # GY-521 board, 2 holes on one short edge
for (py, pz) in MPU_HOLES:
    fa = fa.union(cyl_x(2.8, 6.5, 11.0, py, pz))                  # v5.1: boss behind the pad (insert was in air)
    fa = fa.cut(cyl_x(INS_M2[0] / 2, 11.0 - INS_M2[1], 11.1, py, pz))
    insert("link3", 2, (11.0, py, pz), (-1, 0, 0), "forearm")
    screw("link3", 2, 5, (12.6, py, pz), (-1, 0, 0), ["pcb_mpu6050", "forearm"])
fa = fa.cut(box(3.5, 11.1, -2.0, 2.0, 21.0, 24.5))                 # MPU leads into the cable channel
# J4 lid: 2x M2 into bosses in the bottom corners of the motor pocket
LID_HOLES = ((-16.5, L2 - CD4 - 3.0), (16.5, L2 - CD4 - 3.0), (-17.0, 74.0), (17.0, 74.0))   # v5.3: 4 screws, lid carries the J4 axle
for (py, pz) in LID_HOLES:
    fa = fa.union(WR(cyl_x(2.6, 3.5, 9.5 + WX, py, pz))).cut(WR(cyl_x(INS_M2[0] / 2, 9.5 + WX - INS_M2[1], 9.6 + WX, py, pz)))
    insert("link3", 2, WRp((9.5 + WX, py, pz)), WRp((-1, 0, 0)), "forearm")
    screw("link3", 2, 6, WRp((11.5 + WX, py, pz)), WRp((-1, 0, 0)), ["lid_J4_motor", "forearm"])
# J4 motor hangs on the lid: 2x M3 through lid + motor ears, nuts behind the ears
J4_EARS = ((-M24["ear_span"] / 2, L2 - CD4 + M24["shaft_off"]), (M24["ear_span"] / 2, L2 - CD4 + M24["shaft_off"]))   # v5.3: body above the shaft
for (py, pz) in J4_EARS:
    screw("link3", 2, 6, WRp((11.5 + WX, py, pz)), WRp((-1, 0, 0)), ["motor_J4_24BYJ48", "lid_J4_motor"], removed=["wrist_drive_hub", "gear_J4_pinion_12T"],
          note="M2 + washer in the 3.2 ear hole (low head clears the wrist hub); motor + lid go in as one unit")
    nut("link3", 2, WRp((8.7 + WX, py, pz)), WRp((-1, 0, 0)))
add("forearm", "link3", fa, color=WHITE)
wrist_lid = box(9.5 + WX, 11.5 + WX, -WH_Y, WH_Y, L2 - CD4 - 8.4, L2, fillet=0).union(cyl_x(12.8, 9.5 + WX, 11.5 + WX, 0, L2)).cut(cyl_x(M24["shaft_d"] / 2 + 2.2, 9 + WX, 12 + WX, 0, L2 - CD4))
wrist_lid = wrist_lid.union(cyl_x(4.5, 11.5 + WX, GEAR4_X[0] - 0.3, 0, L2)).union(cyl_x(3.0, 11.5 + WX, GEAR4_X[1] + 0.3, 0, L2))   # v5.3: J4 axle pin (36T turns on it) + collar
for (py, pz) in LID_HOLES:
    wrist_lid = wrist_lid.cut(cyl_x(M2_CLR / 2, 9 + WX, 12 + WX, py, pz))
for (py, pz) in J4_EARS:
    wrist_lid = wrist_lid.cut(cyl_x(M2_CLR / 2, 9 + WX, 12 + WX, py, pz))
add("lid_J4_motor", "link3", WR(wrist_lid), color=GREY)
m4 = stepper(M24, "J4").rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), 180).translate((9.5 + WX, 0, L2 - CD4))
# v5.3: 12T pinion on the motor shaft, outside the lid
pin4 = spur(J4_GEAR["m"], J4_GEAR["zp"], GEAR4_X[1] - GEAR4_X[0], bore=M24["shaft_d"], mate=(J4_GEAR["zg"], False)).rotate((0, 0, 0), (0, 1, 0), 90).translate((GEAR4_X[0], 0, L2 - CD4))
add("motor_J4_24BYJ48", "link3", WR(m4), kind="motor", color=BLUE)
# ---- v5.2 ESP32-S3 side mount (Michal 2026-12-10: J3 must fold +-130 both ways)
# The board stands on a printed tray OUTSIDE the elbow fork on the +Y side (beyond the +Y cheek,
# the J3 pin flange and its screw heads at y <= 18.5), plane XZ, components facing +Y.
# The tray is held by 2 posts at z >= 22 (clear of the cheek in every fold); a 3rd hollow post
# carries the bus wires out of the forearm channel.
# Freenove ESP32-S3 WROOM board (Freenove data + Michal's photo 2026-12-10): 57.2 x 28.2 mm, NO mounting holes,
# 2x20 header pins soldered (rows 25.4 apart), camera FPC connector mid-board, camera rides on the module,
# both USB-C at one end.  Mounted PINS INWARD (dupont plugs hidden between board and forearm), components
# and USB outward, USB end towards the elbow.
B_L, B_W = 57.2, 28.2
PIN_ROW = 12.7                      # header rows at x = +-12.7
PLATE_Y0, PLATE_Y1 = 15.0, 17.5     # frame back plate (outside the +Y cheek band y <= 14.5)
YB = PLATE_Y1 + 19.0                # board inner face: 2.5 header plastic + 14 dupont housing + 2.5 wire bend
ZB1 = 52.0                          # antenna end (below the wrist housing z 58 and the gripper sweep z 63)
ZB0 = ZB1 - B_L                     # USB end, near the elbow (rails at r >= 14, clear of the pin flange / screws)
RX0, RX1 = B_W / 2 + 0.3, B_W / 2 + 3.3
POSTS_Z = (26.0, 46.0)
frame = box(-RX1, RX1, PLATE_Y0, PLATE_Y1, 14.0, ZB1 + 2.5)                     # back plate (z >= 14: clear of the elbow)
frame = frame.cut(box(-8.0, 8.0, PLATE_Y0 - 0.1, PLATE_Y1 + 0.1, 31.0, 41.0).cut(box(-3.5, 3.5, PLATE_Y0 - 1, PLATE_Y1 + 1, 30, 42)))  # 2 wire windows
for sx in (-1, 1):
    x0, x1 = sorted((sx * RX0, sx * RX1))
    frame = frame.union(box(x0, x1, PLATE_Y0, YB + 1.6, ZB0 - 3.5, ZB1 + 2.5))   # side rails (flush with the board face)
    for (z0, z1) in ((ZB0, ZB0 + 3.0), (ZB1 - 3.0, ZB1)):                         # corner rests under the board (beyond the headers)
        frame = frame.union(box(*sorted((sx * (B_W / 2 - 4.0), sx * RX0 + sx * 0.1)), YB - 2.4, YB, z0, z1))
    frame = frame.union(box(*sorted((sx * (B_W / 2 - 1.6), sx * RX1)), YB + 1.6, YB + 3.1, ZB1 - 2.0, ZB1 + 2.5))   # top corner tabs
    bx0, bx1 = sorted((sx * RX0, sx * (RX1 + 3.0)))
    frame = frame.union(box(bx0, bx1, PLATE_Y0, YB + 1.6, ZB0 - 3.5, ZB0 + 2.0))  # boss for the bottom corner clamp
    frame = frame.cut(cyl_y(INS_M2[0] / 2, YB + 1.6 - INS_M2[1], YB + 1.7, sx * (RX1 + 0.5), ZB0 - 0.75))
    insert("link3", 2, (sx * (RX1 + 0.5), YB + 1.6, ZB0 - 0.75), (0, -1, 0), "esp_frame")
    cname = "esp_clamp_left" if sx < 0 else "esp_clamp_right"
    cl = box(*sorted((sx * (B_W / 2 - 1.6), sx * (RX1 + 3.0))), YB + 1.6, YB + 4.1, ZB0 - 3.5, ZB0 + 2.0)
    cl = cl.cut(cyl_y(M2_CLR / 2, YB, YB + 5, sx * (RX1 + 0.5), ZB0 - 0.75))
    add(cname, "link3", cl, color=GREY)
    screw("link3", 2, 6, (sx * (RX1 + 0.5), YB + 4.1, ZB0 - 0.75), (0, -1, 0), [cname, "esp_frame"])
frame = frame.union(box(-RX1, RX1, YB - 2.4, YB + 3.1, ZB1 + 0.3, ZB1 + 2.5))      # end stop at the antenna end
for pz in POSTS_Z:
    fa = fa.union(box(-4, 4, FA_HALF_Y - 0.5, PLATE_Y0, pz - 4, pz + 4))
    fa = fa.cut(cyl_y(INS_M2[0] / 2, PLATE_Y0 - INS_M2[1], PLATE_Y0 + 0.1, 0, pz))
    insert("link3", 2, (0, PLATE_Y0, pz), (0, -1, 0), "forearm")
    frame = frame.cut(cyl_y(M2_CLR / 2, PLATE_Y0 - 0.5, PLATE_Y1 + 0.1, 0, pz))
    screw("link3", 2, 6, (0, PLATE_Y1, pz), (0, -1, 0), ["esp_frame", "forearm"],
          removed=["pcb_freenove_esp32s3_cam", "esp_clamp_left", "esp_clamp_right", "cable_esp_dupont"])
# hollow cable post: forearm channel -> behind the board (through the wire window)
CAB_Z = 36.0
fa = fa.union(box(-3.5, 3.5, FA_HALF_Y - 0.5, PLATE_Y0, CAB_Z - 3.5, CAB_Z + 3.5))
fa = fa.cut(box(-2.0, 2.0, 2.0, PLATE_Y0 + 0.1, CAB_Z - 2.0, CAB_Z + 2.0))
frame = frame.cut(box(-2.0, 2.0, PLATE_Y0 - 0.5, PLATE_Y1 + 0.1, CAB_Z - 2.0, CAB_Z + 2.0))
esp = box(-B_W / 2, B_W / 2, YB, YB + 1.6, ZB0, ZB1)
esp = esp.union(box(-9.0, 9.0, YB + 1.6, YB + 4.8, ZB1 - 25.5, ZB1 - 1.0))        # WROOM-1 module (3.2 tall)
for ux in (-6.5, 6.5):
    esp = esp.union(box(ux - 4.5, ux + 4.5, YB + 1.6, YB + 4.9, ZB0 - 1.0, ZB0 + 6.5))   # USB-C sockets
esp = esp.union(box(-B_W / 2 + 0.2, -B_W / 2 + 2.7, YB - 2.5, YB, ZB0 + 3.2, ZB1 - 3.2)).union(
    box(B_W / 2 - 2.7, B_W / 2 - 0.2, YB - 2.5, YB, ZB0 + 3.2, ZB1 - 3.2))      # header plastic
add("pcb_freenove_esp32s3_cam", "link3", esp, kind="buy", color=PCB)
dup = box(-PIN_ROW - 1.3, -PIN_ROW + 1.3, PLATE_Y1 + 0.2, YB - 2.5, ZB0 + 3.2, ZB1 - 3.2).union(
    box(PIN_ROW - 1.3, PIN_ROW + 1.3, PLATE_Y1 + 0.2, YB - 2.5, ZB0 + 3.2, ZB1 - 3.2))
add("cable_esp_dupont", "link3", dup, kind="cable", color=CABLE)
# OV2640 stood up on its short ribbon in a bridge over the module, looking along the forearm (+Z) at the gripper
CAM_C = (0.0, YB + 1.6 + 3.6 + 4.25, ZB1 - 16.0)
ovm = box(-4.25, 4.25, -4.25, 4.25, -1.5, 1.5).translate(CAM_C).union(cyl_z(4.0, CAM_C[2] + 1.5, CAM_C[2] + 6.5, CAM_C[0], CAM_C[1]))
add("camera_wrist_OV2640", "link3", ovm, kind="buy", color=(0.1, 0.1, 0.12))
cx, cy, cz = CAM_C
br = box(-RX1, RX1, YB + 5.2, cy + 6.0, cz - 4.0, cz - 1.5)                       # bridge rail-to-rail over the module
for sx in (-1, 1):
    br = br.union(box(*sorted((sx * RX0, sx * RX1)), YB + 1.5, cy + 6.0, cz - 4.0, cz - 1.5))    # uprights on the rails
    br = br.union(box(*sorted((sx * 4.35, sx * 6.0)), cy - 4.25, cy + 6.0, cz - 1.5, cz + 1.0))   # side lips
br = br.union(box(-6.0, 6.0, cy + 4.35, cy + 6.0, cz - 1.5, cz + 1.0))             # back lip
frame = frame.union(br)
frame = frame.cut(box(-22, 22, 14.9, 16.0, 52.0, 56.0))          # v5.3: notch under the lowered J4 lid
add("esp_frame", "link3", frame, color=ACCENT)
PARTS["forearm"]["wp"] = fa
# J3 mechanical end (Michal 2026-12-09): a block on the floor of the elbow slot, shaped to the forearm
# folded at J3_STOP -> the elbow can't fold further, so the wrist never reaches the shoulder/turret
J3_STOP = 130.0
fa_at_stop = fa.rotate((0, 0, 0), (0, 1, 0), J3_STOP).translate((0, 0, L1))
j3stop = box(1.0, 6.0, -3.0, 3.0, L1 - 38 - 0.2, L1 - 14.5).cut(fa_at_stop)
PARTS["upper_arm"]["wp"] = PARTS["upper_arm"]["wp"].union(j3stop)
# v5.2: same stop on the other side (elbow folds -130 now that the boards left the -X face)
fa_at_stop2 = fa.rotate((0, 0, 0), (0, 1, 0), -J3_STOP).translate((0, 0, L1))
j3stop2 = box(-6.0, -1.0, -3.0, 3.0, L1 - 38 - 0.2, L1 - 14.5).cut(fa_at_stop2)
PARTS["upper_arm"]["wp"] = PARTS["upper_arm"]["wp"].union(j3stop2)
WRIST_CAM = list(CAM_C)
npn = box(-11.6, -10.0, -9, 9, 29, 51.5)
for (py, pz) in NPN_HOLES:
    npn = npn.cut(cyl_x(M2_CLR / 2, -12, -9, py, pz))
add("pcb_forearm_595_npn", "link3", npn, kind="buy", color=PCB)
mpu = box(11.0, 12.6, -8.2, 8.2, 19.5, 40.7)
for (py, pz) in MPU_HOLES:
    mpu = mpu.cut(cyl_x(1.5, 10, 13, py, pz))
add("pcb_mpu6050", "link3", mpu, kind="buy", color=PCB)

# =============================================================== WRIST + GRIPPER (link4)
# wrist yoke: -X ear turns on the hollow boss of the forearm, +X ear is a separate hub pressed on the J4
# shaft and bolted to the cross-bar (so the yoke can be put on / taken off)
W2G = WRIST_TO_GRIP
wy = box(-18.5, -12.5, -8, 8, 0, W2G + 2).union(cyl_x(8.5, -18.5, -12.5))
wy = wy.union(box(-15, 13.6 + WX, -12, 12, W2G - 8, W2G + 2, fillet=3))
wy = wy.cut(cyl_x(5.6, -15.6, -12))                                   # blind: outer skin closes the pivot
# SG90 flat cable (3.3 x 1.1): gripper body -> cross-bar -> inside the -X ear -> axially into the hollow pivot
wy = wy.cut(box(-17.6, -15.4, -1.9, 1.9, -2.5, W2G - 1))
wy = wy.cut(box(-17.6, -9.5, -1.9, 1.9, W2G - 4, W2G - 1))
wy = wy.cut(box(-12.5, -9.5, -1.9, 1.9, W2G - 4, W2G + 5))
HUB_HOLES = ((-6.0, W2G - 3.0), (6.0, W2G - 3.0))
for (py, pz) in HUB_HOLES:
    wy = wy.cut(cyl_x(INS_M2[0] / 2, 13.6 + WX - INS_M2[1], 13.7 + WX, py, pz))
    insert("link4", 2, WRp((13.6 + WX, py, pz)), WRp((-1, 0, 0)), "wrist_gripper_body")
    screw("link4", 2, 8, WRp((GEAR4_X[1], py, pz)), WRp((-1, 0, 0)), ["wrist_drive_hub", "wrist_gripper_body"])
# v5.3: yoke turned with the wrist (J4 = pitch); the gripper on top keeps its orientation, so the SG90 lead
# now runs in the cross-bar from the gripper's lead hole (x -11, y 0) to the middle and then out to the -Y ear
wy = WR(wy)
wy = wy.union(box(-15.0, -6.0, -4.5, 4.5, W2G - 8, W2G + 2))          # cross-bar widened under the gripper's lead hole
wy = wy.cut(box(-12.5, 1.9, -1.9, 1.9, W2G - 4, W2G - 1)).cut(box(-1.9, 1.9, -17.6, 1.9, W2G - 4, W2G - 1))
wy = wy.cut(box(-12.5, -9.5, -1.9, 1.9, W2G - 4, W2G + 5))           # up into the gripper housing
# v5.3: the +X ear is now the 36T gear (turns on the lid's axle pin) + a plate bolted to the cross-bar
hub = spur(J4_GEAR["m"], J4_GEAR["zg"], GEAR4_X[1] - GEAR4_X[0]).rotate((0, 0, 0), (0, 1, 0), 90).translate((GEAR4_X[0], 0, 0))
hub = hub.union(box(GEAR4_X[0], GEAR4_X[1], -10, 10, 8, W2G + 2))
hub = hub.cut(cyl_x(3.15, GEAR4_X[0] - 1, GEAR4_X[1] + 1))                    # bore on the Ø6 axle pin
for (py, pz) in HUB_HOLES:
    hub = hub.cut(cyl_x(M2_CLR / 2, GEAR4_X[0] - 1, GEAR4_X[1] + 1, py, pz))
best4 = None                                                                    # phase the pinion into the 36T gaps
for k in range(12):
    cand = pin4.rotate((0, 0, L2 - CD4), (1, 0, L2 - CD4), 360.0 / J4_GEAR["zp"] * k / 12)
    v = cand.val().intersect(hub.translate((0, 0, L2)).val()).Volume()
    if best4 is None or v < best4[0]:
        best4 = (v, cand)
print(f"phase gear_J4_pinion_12T: overlap {best4[0]:.2f} mm3")
add("gear_J4_pinion_12T", "link3", WR(best4[1]), color=ACCENT)
add("wrist_drive_hub", "link4", WR(hub), color=ACCENT)

# gripper housing: SG90 standing up (shaft towards the fingers), screwed by its tabs; horn drives both
# finger carriages through pins in slots (scotch yoke) -> parallel jaws; carriages slide under two rails
SB = W2G + 4.0                       # servo bottom
ST = SB + 22.7                       # servo body top
SPL = ST + 4.0                       # spline top
HORN = (SPL + 0.2, SPL + 1.7)        # horn arm plane
HT = SPL + 2.0                       # housing top
PLATE = (HT, HT + 1.8)
FZ = HT + 2.0                        # finger carriage bottom
SERVO_SHAFT = (5.5, 0.0)             # SG90 output, 5.5 mm off the body centre
PIN_R = 11.0                         # horn hole used for the finger pins
FINGER_Q0 = 5.0                      # finger opening (mm per side) shown in the assembly
GRIP_TRAVEL = 7.0
th0 = math.asin((FINGER_Q0 + 4.0) / PIN_R)
gh = box(-23, 23, -15, 15, W2G + 2, HT, fillet=3)      # v5.1: +-23 (was 21) -> wall round the rail inserts
gh = gh.cut(box(-11.6, 11.6, -6.4, 6.4, SB, HT + 1))                                   # servo pocket
gh = gh.cut(box(-16.4, 16.4, -6.4, 6.4, SB + 15.8, HT + 1))                            # tabs rest on the ledges
gh = gh.cut(cyl_z(13.0, ST + 1.0, HT + 1, *SERVO_SHAFT))                               # horn sweep
gh = gh.cut(box(-12.5, -9.5, -1.9, 1.9, W2G + 1, SB + 0.5))                            # SG90 lead into the yoke
for sx in (-1, 1):
    gh = gh.cut(cyl_z(INS_M2[0] / 2, SB + 15.9 - INS_M2[1], SB + 16, sx * 13.9, 0))
    insert("link4", 2, (sx * 13.9, 0, SB + 15.9), (0, 0, -1), "wrist_gripper_body")
    screw("link4", 2, 6, (sx * 13.9, 0, SB + 15.9 + 2.5), (0, 0, -1), ["servo_SG90", "wrist_gripper_body"],
          removed=["gripper_rail_left", "gripper_rail_right", "finger_left", "finger_right", "gripper_top_plate", "servo_horn_SG90"],
          note="SG90 tab screws")
for sy in (-1, 1):                                                                      # lightening pockets
    y0, y1 = sorted((sy * 8.6, sy * 12.8))
    gh = gh.cut(box(-16.4, 16.4, y0, y1, SB, HT - 2.5))
for sx in (-1, 1):
    x0, x1 = sorted((sx * 16.6, sx * 19.0))
    gh = gh.cut(box(x0, x1, -5.0, 5.0, SB + 1, SB + 13))
RAIL_HOLES = [(sx * 19.5, sy * 11.0) for sx in (-1, 1) for sy in (-1, 1)]
for (px, py) in RAIL_HOLES:
    gh = gh.cut(cyl_z(INS_M2[0] / 2, HT - INS_M2[1], HT + 0.1, px, py))
    insert("link4", 2, (px, py, HT), (0, 0, -1), "wrist_gripper_body")
    screw("link4", 2, 10, (px, py, FZ + 5.0), (0, 0, -1),
          ["gripper_rail_left" if px < 0 else "gripper_rail_right", "gripper_top_plate", "wrist_gripper_body"])
add("wrist_gripper_body", "link4", wy.union(gh), color=WHITE)

sg90 = box(-11.4, 11.4, -6.1, 6.1, SB, ST).union(box(-16.1, 16.1, -6.1, 6.1, SB + 15.9, SB + 18.4))
sg90 = sg90.union(cyl_z(5.8, ST, ST + 2.0, *SERVO_SHAFT)).union(cyl_z(2.4, ST + 2.0, SPL, *SERVO_SHAFT))
for sx in (-1, 1):
    sg90 = sg90.cut(cyl_z(1.2, SB + 15, SB + 19, sx * 13.9, 0))    # tab hole 2.4 mm: M2 passes freely
add("servo_SG90", "link4", sg90, kind="motor", color=BLUE)


def _bar(angle_deg, r0, r1, w, z0, z1, c):
    b = box(r0, r1, -w / 2, w / 2, z0, z1)
    return b.rotate((0, 0, 0), (0, 0, 1), angle_deg).translate((c[0], c[1], 0))


horn = cyl_z(3.5, ST + 2.2, HORN[1], *SERVO_SHAFT).cut(cyl_z(2.45, ST + 2.0, SPL + 0.01, *SERVO_SHAFT))
horn = horn.union(_bar(math.degrees(th0), 0, 12.5, 5.0, *HORN, SERVO_SHAFT)).union(_bar(math.degrees(th0) + 180, 0, 12.5, 5.0, *HORN, SERVO_SHAFT))
horn = horn.cut(cyl_z(1.0, SPL - 1, HORN[1] + 1, *SERVO_SHAFT))
PINS = [(SERVO_SHAFT[0] + k * PIN_R * math.cos(th0), SERVO_SHAFT[1] + k * PIN_R * math.sin(th0)) for k in (1, -1)]
for (px, py) in PINS:
    horn = horn.cut(cyl_z(0.8, HORN[0] - 1, HORN[1] + 1, px, py))
    screw("link4", 2, 6, (px, py, HORN[0]), (0, 0, 1), ["servo_horn_SG90"], tapped=True, bench=True,
          note="finger drive pin: screwed into the trimmed horn from below, before the horn goes on")
add("servo_horn_SG90", "link4", horn, kind="buy", color=(0.95, 0.95, 0.95))
screw("link4", 2, 4, (SERVO_SHAFT[0], SERVO_SHAFT[1], HORN[1]), (0, 0, -1), ["servo_horn_SG90", "servo_SG90"], tapped=True,
      removed=["gripper_rail_left", "gripper_rail_right", "finger_left", "finger_right", "gripper_top_plate"],
      note="horn screw from the SG90 bag")


def arc_slot(c, r, w, a0, a1, z0, z1, n=24):
    pts = [(c[0] + (r + w / 2) * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
            c[1] + (r + w / 2) * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
    pts += [(c[0] + (r - w / 2) * math.cos(math.radians(a1 - (a1 - a0) * i / n)),
             c[1] + (r - w / 2) * math.sin(math.radians(a1 - (a1 - a0) * i / n))) for i in range(n + 1)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


th_lo = math.degrees(math.asin(4.0 / PIN_R)) - 8
plate = box(-21, 21, -17, 17, *PLATE, fillet=3)
plate = plate.cut(arc_slot(SERVO_SHAFT, PIN_R, 2.8, th_lo, 98, PLATE[0] - 1, PLATE[1] + 1))
plate = plate.cut(arc_slot(SERVO_SHAFT, PIN_R, 2.8, th_lo + 180, 278, PLATE[0] - 1, PLATE[1] + 1))
plate = plate.cut(cyl_z(2.6, PLATE[0] - 1, PLATE[1] + 1, *SERVO_SHAFT))              # horn screw access
for (px, py) in RAIL_HOLES:
    plate = plate.cut(cyl_z(M2_CLR / 2, PLATE[0] - 1, PLATE[1] + 1, px, py))
add("gripper_top_plate", "link4", plate, color=GREY)
for sx, nm in ((-1, "gripper_rail_left"), (1, "gripper_rail_right")):
    x0, x1 = sorted((sx * 18.2, sx * 21.0))
    l0, l1 = sorted((sx * 16.0, sx * 21.0))
    rail = box(x0, x1, -17, 17, PLATE[1], FZ + 3.0).union(box(l0, l1, -17, 17, FZ + 3.0, FZ + 5.0))
    for (px, py) in RAIL_HOLES:
        if px * sx > 0:
            rail = rail.cut(cyl_z(M2_CLR / 2, PLATE[1] - 1, FZ + 6, px, py))
    add(nm, "link4", rail, color=ACCENT)


def finger(side):
    s = 1 if side > 0 else -1
    f = box(-7, 7, min(0, 4 * s), max(0, 4 * s), 0, 30, fillet=0)
    # V-notch for an 8-12 mm pen
    v = (cq.Workplane("XY").polyline([(-7.5, 0), (0, 3.2 * s), (7.5, 0)]).close().extrude(18).translate((0, 0, 8)))
    f = f.cut(v)
    f = f.union(box(-18, 18, min(0, 8 * s), max(0, 8 * s), 0, 2.8))                 # carriage under the rails
    # pin slot (along X) at 2 mm from the inner edge
    if s > 0:
        f = f.cut(box(4.0, 17.3, 0.7, 3.3, -0.1, 2.9))
    else:
        f = f.cut(box(-6.3, 7.0, -3.3, -0.7, -0.1, 2.9))
    return f


FZ = FZ
add("finger_left", "finger_l", finger(-1), color=GREY)
add("finger_right", "finger_r", finger(+1), color=GREY)

# ---------------------------------------------------------------- gear phasing
# rotate each driving gear about its own axis so the teeth sit in the gaps of
# its partner (as they will after assembly) instead of overlapping
def phase(name, axis_p, axis_d, teeth, partner):
    wp = PARTS[name]["wp"]
    best = None
    for k in range(12):
        ang = 360.0 / teeth * k / 12
        cand = wp.rotate(axis_p, (axis_p[0] + axis_d[0], axis_p[1] + axis_d[1], axis_p[2] + axis_d[2]), ang)
        v = cand.val().intersect(partner.val()).Volume()
        if best is None or v < best[0]:
            best = (v, cand)
    PARTS[name]["wp"] = best[1]
    print(f"phase {name}: overlap {best[0]:.2f} mm3")
    return best[1]


for nm, y0 in (("R", LAY_B[0] - 0.2), ("L", -LAY_B[1])):
    ring_l1 = ON_Y(cup2, 0, y0, 0).translate((0, 0, SHOULDER_Z))
    phase(f"gear_J2{nm}_12T_m1", (idler2[0], 0, idler2[1]), (0, 1, 0), g2["zp"], ring_l1)
    phase(f"gear_J2{nm}_pinion_12T", (shaft2[0], 0, shaft2[1]), (0, 1, 0), g2["z1"], PARTS[f"gear_J2{nm}_36T_hub"]["wp"])
ring3_in_l2 = ON_Y(cup3, 0, LAY3_B[0], 0).translate((0, 0, L1))
c3 = phase("gear_J3_compound_24T_12T", (idler3[0], 0, idler3[1]), (0, 1, 0), g3["zp"], ring3_in_l2)
phase("gear_J3_pinion_12T", (shaft3[0], 0, shaft3[1]), (0, 1, 0), g3["z1"], c3)
phase("gear_J1_pinion_12T", (m1_xy[0], 0, 0), (0, 0, 1), g1["zp"], tur_gear.translate((0, 0, BASE_H)))
PARTS["gear_J1_pinion_12T"]["wp"] = PARTS["gear_J1_pinion_12T"]["wp"].cut(
    cyl_z(M28["shaft_d"] / 2 + 0.05, BASE_H, BASE_H + FACE + 2, m1_xy[0], 0).intersect(
        box(m1_xy[0] - 4, m1_xy[0] + 4, -1.55, 1.55, BASE_H, BASE_H + FACE + 2)))   # 28BYJ D-shaft: 3.0 across flats



# =============================================================== CABLE HARNESS (shown red, checked against the channels)
# Bus = 5 V, GND, 595 DATA/CLK/LATCH, I2C SDA/SCL (7 x AWG28 silicone) from the base board up to the forearm board.
CHm = (CH_Z[0] + CH_Z[1]) / 2
BUS_R, MOT_R, SERVO_R = 1.4, 1.3, 0.8
add("cable_base_bus_and_J2", "base_link", cable([(14, 0, BASE_H - 8.2), (0, 0, BASE_H - 8.2), (0, 0, BASE_H + 0.5)], 1.8), kind="cable", color=CABLE)
add("cable_turret_bus", "link1", cable([(0, 0, -0.5), (0, 0, CHm), (0, CHEEK_IN + 3.0, CHm), (0, CHEEK_IN + 3.0, SHOULDER_Z),
                                         (0, 0, SHOULDER_Z)], BUS_R), kind="cable", color=CABLE)
yc2 = EAR2 + M24["body_h"] / 2
for nm, sd in (("L", -1), ("R", 1)):
    add(f"cable_turret_J2{nm}_motor", "link1", cable([(shaft2[0], sd * yc2, body_c2[1] - M24["body_d"] / 2 - 1.5),
                                                     (shaft2[0], sd * yc2, CHm), (shaft2[0], sd * 1.6, CHm), (0, sd * 1.6, CHm),
                                                     (0, sd * 1.6, -0.5)], MOT_R), kind="cable", color=CABLE)
add("cable_upper_arm_bus", "link2", cable([(0, 0, 0), (0, 0, L1 - 41), (0, 11.5, L1 - 41), (0, 11.5, L1), (0, 0, L1)], BUS_R),
    kind="cable", color=CABLE)
add("cable_upper_arm_J3_motor", "link2", cable([(19.5, y3 - 2.3, L1 - 6), (15.5, y3 - 2.3, L1 - 15.5), (8, y3 - 2.3, L1 - 23),
                                                 (8, y3 - 2.3, L1 - 41), (0, y3 - 2.3, L1 - 41), (0, -3, L1 - 41)], MOT_R),
    kind="cable", color=CABLE)
add("cable_forearm_bus", "link3", cable([(0, 0, 0), (0, 0, CAB_Z), (0, PLATE_Y1 + 1.0, CAB_Z)], BUS_R), kind="cable", color=CABLE)
add("cable_forearm_595", "link3", cable([(0, 0, 31), (-8.4, 0, 31)], MOT_R), kind="cable", color=CABLE)
add("cable_forearm_J4_motor", "link3", cable([(0, 0, L2 - CD4 - 7.0), (0, 0, 33)], MOT_R), kind="cable", color=CABLE)
add("cable_forearm_SG90", "link3", cable([WRp(p) for p in [(-15.6, 0, L2), (-6.3, 0, L2), (-6.3, 0, L2 - 26), (-1.5, 0, L2 - 29), (-1.5, 0, 33)]], SERVO_R),
    kind="cable", color=CABLE)
add("cable_wrist_SG90", "link4", cable([(-11, 0, WRIST_TO_GRIP + 4.2), (-11, 0, WRIST_TO_GRIP - 2.5), (0, 0, WRIST_TO_GRIP - 2.5),
                                         (0, -16.5, WRIST_TO_GRIP - 2.5), (0, -16.5, 0), (0, -15.6, 0)], SERVO_R), kind="cable", color=CABLE)

# =============================================================== HOMING ENDSTOPS (6x6 tactile switch + printed leaf spring)
# Steppers do not know where they are after power-up: each joint drives slowly until its switch closes.
# Module (local frame): beam = printed leaf spring along +x (root x=0, free end x=ES_L), plunger under it pointing +z.
# The moving part presses the nub at the free end; the switch sits under the beam at 0.35 L, so 2 mm at the nub
# = ~0.3 mm at the plunger (print tolerances only shift the trigger angle, calibrated once in firmware).
# Switch is pushed in from below; the host face closes the pocket. 1x M2 through the flange + peg = no rotation.
# All switches are wired in parallel (NO, to GND) on ONE ESP32 input: homing runs one joint at a time.
# J3 has no switch: MPU6050 on the forearm gives (J2 + J3) from gravity, J2 is known -> J3.
ES_L = 14.0
ES_BOT = -5.05            # switch body bottom = holder bottom = host face
ES_FL = (-11.5, -4.0)     # flange
ES_FX = -7.75             # flange screw
ES_PEG = 11.5


def endstop_parts(flange="end", L=ES_L):
    beam = box(0, L, -2.5, 2.5, 0, 1.0).union(box(L - 2.5, L, -2.5, 2.5, 1.0, 1.8))
    h = box(-4, 0, -4, 4, ES_BOT, 1.0).union(beam)                                     # root pillar + leaf
    h = h.union(box(-4, 9.6, -4, 4, ES_BOT, -1.55)).union(box(9.6, L - 0.5, -4, 4, ES_BOT, -2.2))   # -2.2: leaf stop
    fx, fy = es_flange(flange, L)
    if flange == "end":
        h = h.union(box(ES_FL[0], ES_FL[1], -4, 4, ES_BOT, ES_BOT + 3.0, fillet=0))   # flange behind the root
    elif flange == "side":
        h = h.union(box(-4, 4, 3.9, 11.5, ES_BOT, ES_BOT + 3.0, fillet=0))          # flange beside the root
    else:
        h = h.union(box(L - 5.5, L - 0.5, 3.9, 11.5, ES_BOT, ES_BOT + 3.0, fillet=0))  # flange beside the free end
    h = h.cut(box(2.5, 8.7, -3.1, 3.1, ES_BOT - 0.1, -1.55))                           # switch pocket (from below)
    h = h.cut(cyl_z(1.9, -1.6, 0.01, 5.6, 0))                                          # plunger hole
    h = h.cut(box(1.6, 9.6, -4.1, 4.1, ES_BOT - 0.1, ES_BOT + 0.7))                    # legs bent out sideways + wires
    h = h.cut(cyl_z(M2_CLR / 2, ES_BOT - 1, ES_BOT + 4, fx, fy))
    h = h.union(cyl_z(1.4, ES_BOT - 1.0, ES_BOT, L - 2.5, 0))                           # locating peg
    sw = box(2.6, 8.6, -3.0, 3.0, ES_BOT, -1.55).union(cyl_z(1.75, -1.55, -0.05, 5.6, 0))
    for sx in (-1, 1):
        sw = sw.union(box(5.6 + sx * 3.25 - 0.35, 5.6 + sx * 3.25 + 0.35, -4.0, 4.0, ES_BOT, ES_BOT + 0.4))
    return h, sw


def es_flange(flange, L=ES_L):
    return {"end": (ES_FX, 0.0), "side": (0.0, 7.7), "tip": (L - 3.0, 7.7)}[flange]


def es_place(wp, O, ex, ez):
    return cq.Workplane("XY").add(wp.val().moved(cq.Location(cq.Plane(origin=O, xDir=ex, normal=ez))))


def es_pt(O, ex, ez, p):
    ex, ez = cq.Vector(*ex).normalized(), cq.Vector(*ez).normalized()
    ey = ez.cross(ex)
    v = cq.Vector(*O) + ex * p[0] + ey * p[1] + ez * p[2]
    return (v.x, v.y, v.z)


def endstop(j, link, host, O, ex, ez, riser=0.0, flange="end", L=ES_L):
    """place module + switch, return the host-side solid (riser under the footprint) and cuts for the host"""
    h, sw = endstop_parts(flange, L)
    fx, fy = es_flange(flange, L)
    add(f"endstop_{j}_holder", link, es_place(h, O, ex, ez), color=ACCENT)
    add(f"switch_{j}_6x6", link, es_place(sw, O, ex, ez), kind="buy", color=(0.15, 0.15, 0.17))
    nz = tuple(-c for c in cq.Vector(*ez).normalized().toTuple())
    insert(link, 2, es_pt(O, ex, ez, (fx, fy, ES_BOT)), nz, host)
    screw(link, 2, 6, es_pt(O, ex, ez, (fx, fy, ES_BOT + 3.0)), nz,
          [f"endstop_{j}_holder", host], bench=(host == "base_bottom"),
          note="switch first into the pocket (legs bent out, wires soldered), then screw the module down")
    add_solid = None
    if riser > 0:
        fp = box(ES_FL[0], 13.0, -4, 4, ES_BOT - riser, ES_BOT + 0.0001) if flange == "end" else \
            box(-4, 13.0, -4, 4, ES_BOT - riser, ES_BOT + 0.0001).union(box(-4, 4, 3.9, 11.5, ES_BOT - riser, ES_BOT + 0.0001))
        add_solid = es_place(fp, O, ex, ez)
    cut = es_place(cyl_z(INS_M2[0] / 2, ES_BOT - INS_M2[1], ES_BOT + 0.1, fx, fy).union(
        cyl_z(1.6, ES_BOT - 1.3, ES_BOT + 0.1, L - 2.5, 0)), O, ex, ez)
    return add_solid, cut


# ---- J1: inside the base. Module on a post of the bottom plate, a tooth under the J1 retainer washer presses it.
J1_ES_S, J1_ES_R = 158.0, 9.8                     # nub position (deg from +X, radius)
J1_HOME = -165.0
J1_ES_TOP = BASE_H + AXLE_BOT - 2.5 - 2.5 + 1.8    # tooth bottom + 1.8 mm press
s = math.radians(J1_ES_S)
nub = (J1_ES_R * math.cos(s), J1_ES_R * math.sin(s))
ex1 = (-math.sin(s), math.cos(s), 0)               # root -> tip: towards +angle (the tooth comes from there)
ex1 = (math.sin(s), -math.cos(s), 0)
ex1 = (-ex1[0], -ex1[1], 0)
O1 = (nub[0] - (ES_L - 1.25) * ex1[0], nub[1] - (ES_L - 1.25) * ex1[1], J1_ES_TOP - 1.8)
post_h = O1[2] + ES_BOT - 2.4
riser1, cut1 = endstop("J1", "base_link", "base_bottom", O1, ex1, (0, 0, 1), riser=post_h)
PARTS["base_bottom"]["wp"] = PARTS["base_bottom"]["wp"].union(riser1).cut(cut1)
psi = math.radians(J1_ES_S - J1_HOME)
tooth = box(J1_ES_R - 2.0, J1_ES_R + 1.6, -2.0, 2.0, AXLE_BOT - 2.5 - 2.5, AXLE_BOT - 2.5 + 0.01)
tooth = tooth.edges("|X").chamfer(1.2).rotate((0, 0, 0), (0, 0, 1), math.degrees(psi))
PARTS["j1_retainer_washer"]["wp"] = PARTS["j1_retainer_washer"]["wp"].union(tooth)
add("cable_endstop_J1", "base_link", cable([es_pt(O1, ex1, (0, 0, 1), (5.6, 4.6, ES_BOT + 0.35)),
                                            es_pt(O1, ex1, (0, 0, 1), (5.6, 9.0, ES_BOT + 0.35)),
                                            (3.0, 14.0, BASE_H - 3 - 7.2 + 0.6)], 0.7), kind="cable", color=CABLE)

# ---- J2: in a pocket at the -X edge of the turret disk; the upper arm bar lands on the outer end near -107 deg.
# The leaf bottoms on the holder at ~2.2 mm: that is also the J2 hard stop (-108 deg), so the switch is never crushed.
J2_ES_BOT, J2_ES_L = 8.5, 13.0
O2 = (-31.0 + J2_ES_L, 0.0, J2_ES_BOT - ES_BOT)
ex2, ez2 = (-1, 0, 0), (0, 0, 1)
PARTS["turret"]["wp"] = (PARTS["turret"]["wp"].cut(box(-31.6, -13.4, -12.0, 4.5, J2_ES_BOT, top + 0.1))
                         .union(box(-34.0, -25.0, -12.0, -3.4, 4.5, J2_ES_BOT)))           # pocket + shelf under the flange
_, cut2 = endstop("J2", "link1", "turret", O2, ex2, ez2, flange="tip", L=J2_ES_L)
PARTS["turret"]["wp"] = PARTS["turret"]["wp"].cut(cut2).cut(box(-20.0, -2.5, -6.2, -4.2, top - 1.1, top + 0.1))   # wire groove -> J2L lead channel
add("cable_endstop_J2", "link1", cable([(-23.0, -5.2, J2_ES_BOT + 0.45), (-1.5, -5.2, J2_ES_BOT + 0.45), (-1.5, -5.2, CHm), (0, -1.6, CHm)], 0.4),
    kind="cable", color=CABLE)

# ---- J4: beside the wrist housing on the -X side, pressed by a tooth on the -X ear of the yoke near +87 deg.
J4_HOME = 85.0
J4_ES_R = 11.5                                    # nub top below the J4 axis
O4 = WRp((-13.5, 12.75, L2 - J4_ES_R - 1.8))
ex4, ez4 = WRp((0, -1, 0)), (0, 0, 1)
riser4, cut4 = endstop("J4", "link3", "forearm", O4, ex4, ez4, riser=O4[2] + ES_BOT - 58.5)
PARTS["forearm"]["wp"] = PARTS["forearm"]["wp"].union(riser4).cut(cut4)
# v5.2: the old camera-holder strut used to back this insert; a small block under the riser keeps its wall
PARTS["forearm"]["wp"] = PARTS["forearm"]["wp"].union(WR(box(-13.5 - 2.8, -13.5 + 2.8, 20.5 - 2.8, min(20.5 + 2.8, WH_Y), 55.5, 58.6))).cut(
    WR(cyl_z(INS_M2[0] / 2, 61.65 - INS_M2[1] - 0.1, 61.7, -13.5, 20.5)))
J4_TOOTH = 92.0                                   # tooth centre over the nub at 92 deg -> leaf touched from ~77, switch ~85
a = math.radians(-J4_TOOTH)
t4 = box(-18.0, -13.0, -2.0, 2.0, -(J4_ES_R + 1.8), -7.5).edges("|X").chamfer(1.2)
t4 = WR(t4.rotate((0, 0, 0), (1, 0, 0), math.degrees(a)))
PARTS["wrist_gripper_body"]["wp"] = PARTS["wrist_gripper_body"]["wp"].union(t4)
add("cable_endstop_J4", "link3", cable([es_pt(O4, ex4, ez4, (5.6, -4.6, ES_BOT + 0.35)), WRp((-19.3, 6.0, O4[2] + ES_BOT + 0.35)),
                                        WRp((-19.3, 6.0, 66.0))], 0.5), kind="cable", color=CABLE)
HOMING = dict(J1=J1_HOME, J2=-107.0, J4=85.0)

# =============================================================== DESK CAMERA STAND (desk, fixed to the desk)
# Fixed top camera over the work area (Michał 2026-12-09: wrist ESP cam + top cam).
# Square tube 20x20 in printable segments; USB cable runs inside the tube.
CAM_MAST = (80.0, 280.0)          # mast axis (x, y) mm from the J1 axis, outside the arm's reach (~215 mm)
TUBE, BORE, SPIG, SPIG_BORE = 22.0, 17.4, 17.0, 11.0
MAST_SEG, BOOM_SEG = 150.0, 135.0
FOOT_T = 6.0


def stand_inserts(t, x_c, y, z, along="z"):
    """2 short M2 inserts (3 mm long) through both 3 mm walls of a spigot, screwed from the socket outside"""
    t = t.cut(cyl_x(INS_M2[0] / 2, x_c - SPIG / 2 - 1, x_c + SPIG / 2 + 1, y, z))
    for sx in (-1, 1):
        insert("desk", 2, (x_c + sx * SPIG / 2, y, z), (-sx, 0, 0), "stand", depth=3.0)
    return t


def tube_z(z0, length, spigot=True):
    """vertical tube segment, socket at the bottom, spigot on top (cable bore all the way)"""
    mx, my = CAM_MAST
    t = box(mx - TUBE / 2, mx + TUBE / 2, my - TUBE / 2, my + TUBE / 2, z0, z0 + length, fillet=2.0)
    t = t.cut(box(mx - BORE / 2, mx + BORE / 2, my - BORE / 2, my + BORE / 2, z0 - 1, z0 + length - 20))
    if spigot:
        t = t.union(box(mx - SPIG / 2, mx + SPIG / 2, my - SPIG / 2, my + SPIG / 2, z0 + length - 1, z0 + length + 20))
        t = stand_inserts(t, mx, my, z0 + length + 10)
    t = t.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, my - SPIG_BORE / 2, my + SPIG_BORE / 2,
                  z0 - 2, z0 + length + 22))
    t = t.cut(cyl_x(M2_CLR / 2, mx - 12, mx + 12, my, z0 + 10))              # matches the spigot below
    for sx in (-1, 1):
        screw("desk", 2, 5, (mx + sx * TUBE / 2, my, z0 + 10), (-sx, 0, 0), ["stand"])
    return t


def tube_y(y_start, length, z_c, spigot=True):
    """horizontal boom segment running towards -Y, socket at y_start, spigot at the far end"""
    mx = CAM_MAST[0]
    y_end = y_start - length
    t = box(mx - TUBE / 2, mx + TUBE / 2, y_end, y_start, z_c - TUBE / 2, z_c + TUBE / 2, fillet=0)
    t = t.cut(box(mx - BORE / 2, mx + BORE / 2, y_end + (20 if spigot else -1), y_start + 1, z_c - BORE / 2, z_c + BORE / 2))
    if spigot:
        t = t.union(box(mx - SPIG / 2, mx + SPIG / 2, y_end - 20, y_end + 1, z_c - SPIG / 2, z_c + SPIG / 2))
        t = stand_inserts(t, mx, y_end - 10, z_c)
    else:
        t = t.cut(cyl_x(M2_CLR / 2, mx - 12, mx + 12, y_end + 10, z_c))
        for sx in (-1, 1):
            screw("desk", 2, 5, (mx + sx * TUBE / 2, y_end + 10, z_c), (-sx, 0, 0), ["stand"])
    t = t.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, y_end - 22, y_start + 2,
                  z_c - SPIG_BORE / 2, z_c + SPIG_BORE / 2))
    t = t.cut(cyl_x(M2_CLR / 2, mx - 12, mx + 12, y_start - 10, z_c))
    for sx in (-1, 1):
        screw("desk", 2, 5, (mx + sx * TUBE / 2, y_start - 10, z_c), (-sx, 0, 0), ["stand"])
    return t


mx, my = CAM_MAST
foot = box(mx - 70, mx + 70, my - 70, my + 70, 0, FOOT_T, fillet=10)
foot = foot.cut(box(mx - 62, mx + 62, my - 62, my + 62, FOOT_T - 3, FOOT_T + 1, fillet=6))   # tray for a weight / book
foot = foot.union(box(mx - 14, mx + 14, my - 14, my + 14, 0, FOOT_T + 4, fillet=3))
foot = foot.union(box(mx - SPIG / 2, mx + SPIG / 2, my - SPIG / 2, my + SPIG / 2, FOOT_T + 3, FOOT_T + 24))
foot = foot.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, my - SPIG_BORE / 2, my + SPIG_BORE / 2, 1.5, FOOT_T + 25))
foot = foot.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, my - 75, my, 1.5, 1.5 + 9))           # USB cable exit under the tray
foot = stand_inserts(foot, mx, my, FOOT_T + 14)
for dx in (-55, 55):
    for dy in (-55, 55):
        foot = foot.cut(cyl_z(2.2, -1, FOOT_T + 1, mx + dx, my + dy))                         # optional: screw to the desk
add("cam_stand_foot", "desk", foot, color=GREY)
z = FOOT_T + 4
for i in range(3):
    add(f"cam_mast_{i + 1}", "desk", tube_z(z, MAST_SEG), color=WHITE)
    z += MAST_SEG
z_mast_top = z
BOOM_Z = z_mast_top + 20.0
corner = box(mx - TUBE / 2, mx + TUBE / 2, my - TUBE / 2, my + TUBE / 2, z_mast_top, BOOM_Z + TUBE / 2, fillet=2)
corner = corner.cut(box(mx - BORE / 2, mx + BORE / 2, my - BORE / 2, my + BORE / 2, z_mast_top - 1, z_mast_top + 20))
corner = corner.union(box(mx - SPIG / 2, mx + SPIG / 2, my - TUBE / 2 - 20, my - TUBE / 2 + 1, BOOM_Z - SPIG / 2, BOOM_Z + SPIG / 2))
corner = corner.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, my - SPIG_BORE / 2, my + SPIG_BORE / 2, z_mast_top - 1, BOOM_Z + SPIG_BORE / 2))
corner = corner.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, my - TUBE / 2 - 22, my, BOOM_Z - SPIG_BORE / 2, BOOM_Z + SPIG_BORE / 2))
corner = corner.cut(cyl_x(M2_CLR / 2, mx - 12, mx + 12, my, z_mast_top + 10))
for sx in (-1, 1):
    screw("desk", 2, 5, (mx + sx * TUBE / 2, my, z_mast_top + 10), (-sx, 0, 0), ["stand"])
corner = stand_inserts(corner, mx, my - TUBE / 2 - 10, BOOM_Z)
add("cam_boom_corner", "desk", corner, color=WHITE)
y = my - TUBE / 2
add("cam_boom_1", "desk", tube_y(y, BOOM_SEG, BOOM_Z), color=WHITE)
y -= BOOM_SEG
add("cam_boom_2", "desk", tube_y(y, BOOM_SEG, BOOM_Z, spigot=False), color=WHITE)
y -= BOOM_SEG
CAM_Y = y - 8.0                                                           # camera centre ends up near y = 0
head = box(mx - TUBE / 2, mx + TUBE / 2, y - 16, y, BOOM_Z - TUBE / 2, BOOM_Z + TUBE / 2, fillet=0)
head = head.union(box(mx - SPIG / 2, mx + SPIG / 2, y - 1, y + 20, BOOM_Z - SPIG / 2, BOOM_Z + SPIG / 2))
head = head.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, y - 8, y + 22, BOOM_Z - SPIG_BORE / 2, BOOM_Z + SPIG_BORE / 2))
head = head.cut(box(mx - SPIG_BORE / 2, mx + SPIG_BORE / 2, y - 8 - 4, y - 4, BOOM_Z - TUBE / 2 - 1, BOOM_Z))  # cable drops out
head = stand_inserts(head, mx, y + 10, BOOM_Z)
# two hinge ears under the head
for sx in (-1, 1):
    head = head.union(box(mx + sx * 10 - 2.5, mx + sx * 10 + 2.5, y - 16, y - 2, BOOM_Z - TUBE / 2 - 14, BOOM_Z - TUBE / 2 + 1))
head = head.cut(cyl_x(M3_CLR / 2, mx - 14, mx + 14, y - 9, BOOM_Z - TUBE / 2 - 8))
add("cam_head_hinge", "desk", head, color=WHITE)
HINGE_Z = BOOM_Z - TUBE / 2 - 8
plate = cyl_x(6.0, mx - 7.3, mx + 7.3, y - 9, HINGE_Z).union(                          # hinge knuckle (fits between ears, tilts)
    box(mx - 7.3, mx + 7.3, y - 15, y - 3, HINGE_Z - 12, HINGE_Z))
plate = plate.union(box(mx - 30, mx + 30, y - 9 - 22, y - 9 + 22, HINGE_Z - 12, HINGE_Z - 8, fillet=4))
for sx in (-1, 1):
    plate = plate.cut(cyl_x(INS_M3[0] / 2, mx + sx * 7.3 - (INS_M3[1] if sx > 0 else 0), mx + sx * 7.3 + (0 if sx > 0 else INS_M3[1]), y - 9, HINGE_Z))
    insert("desk", 3, (mx + sx * 7.3, y - 9, HINGE_Z), (-sx, 0, 0), "cam_tilt_plate")
    screw("desk", 3, 10, (mx + sx * 12.5, y - 9, HINGE_Z), (-sx, 0, 0), ["cam_head_hinge", "cam_tilt_plate"],
          note="tighten until the camera holds its tilt")
for gx in (-20, -10, 0, 10, 20):                                          # M3 grid for any camera / phone clamp
    for gy in (-15, 15):
        plate = plate.cut(cyl_z(1.65, HINGE_Z - 13, HINGE_Z - 7, mx + gx, y - 9 + gy))
for sx in (-1, 1):                                                        # slots for a rubber band / zip tie
    plate = plate.cut(box(mx + sx * 27 - 1.5, mx + sx * 27 + 1.5, y - 9 - 12, y - 9 + 12, HINGE_Z - 13, HINGE_Z - 7))
add("cam_tilt_plate", "desk", plate, color=ACCENT)
TOP_CAM_POS = (mx, y - 9, HINGE_Z - 12 - 18)                              # lens, looking straight down
add("camera_top_placeholder", "desk", box(mx - 20, mx + 20, y - 9 - 15, y - 9 + 15, HINGE_Z - 12 - 14, HINGE_Z - 12).union(
    cyl_z(6, HINGE_Z - 12 - 18, HINGE_Z - 12 - 13, mx, y - 9)), kind="buy", color=(0.1, 0.1, 0.12))
print("TOP_CAM_POS", TOP_CAM_POS)

# ---------------------------------------------------------------- hardware (screws, nuts, inserts) per link
json.dump(FASTENERS, open(f"{OUT}/fasteners.json", "w"), indent=1)
_hw = {}
for f in FASTENERS:
    sol = fastener_solid(f)
    _hw.setdefault(f["link"], []).append(sol)
for lk, sols in _hw.items():
    comp = cq.Workplane("XY").newObject([cq.Compound.makeCompound([x.val() for x in sols])])
    add(f"hardware_{lk}", lk, comp, kind="hw", color=HW)
print("fasteners:", len([f for f in FASTENERS if f["type"] == "screw"]), "screws,",
      len([f for f in FASTENERS if f["type"] == "nut"]), "nuts,", len([f for f in FASTENERS if f["type"] == "insert"]), "inserts")

# ---------------------------------------------------------------- export
LINK_OFFSETS = {  # where each link frame sits in the zero pose (for the assembly STEP)
    "base_link": (0, 0, 0),
    "desk": (0, 0, 0),
    "link1": (0, 0, BASE_H),
    "link2": (0, 0, BASE_H + SHOULDER_Z),
    "link3": (0, 0, BASE_H + SHOULDER_Z + L1),
    "link4": (0, 0, BASE_H + SHOULDER_Z + L1 + L2),
    "finger_l": (0, -2 - FINGER_Q0, BASE_H + SHOULDER_Z + L1 + L2 + FZ),
    "finger_r": (0, 2 + FINGER_Q0, BASE_H + SHOULDER_Z + L1 + L2 + FZ),
}

MASS_EXTRA = {"motor_J1_28BYJ48": M28["mass"], "motor_J2L_24BYJ48": M24["mass"], "motor_J2R_24BYJ48": M24["mass"],
              "motor_J3_24BYJ48": M24["mass"], "motor_J4_24BYJ48": M24["mass"],
              "servo_SG90": 9.0, "pcb_freenove_esp32s3_cam": 12.0,
              "pcb_forearm_595_npn": 6.0, "pcb_base_595_drivers": 14.0,
              "camera_top_placeholder": 40.0, "camera_wrist_OV2640": 2.0, "cable_esp_dupont": 3.0, "servo_horn_SG90": 1.0, "pcb_mpu6050": 2.0, "pin_J2_hollow_cable_axle": 1.0, "pin_J3_hollow_cable_axle": 1.0}

report = {}
asm = cq.Assembly(name="MINI-01")
for name, p in PARTS.items():
    wp = p["wp"]
    solid = wp.val()
    if hasattr(wp, "solids"):
        solid = wp.combine().val() if len(wp.vals()) > 1 else wp.val()
    vol = solid.Volume()
    if name in MASS_EXTRA:
        mass = MASS_EXTRA[name]
    elif p["kind"] == "hw":
        mass = vol * 7.9e-3
    else:
        mass = vol * PLA_DENSITY
    com = solid.Center()
    report[name] = dict(link=p["link"], kind=p["kind"], volume_mm3=round(vol, 1),
                        mass_g=round(mass, 2), com_mm=[round(com.x, 2), round(com.y, 2), round(com.z, 2)])
    cq.exporters.export(wp, f"{OUT}/{name}.step")
    cq.exporters.export(wp, f"{OUT}/{name}.stl", tolerance=0.05, angularTolerance=0.2)
    asm.add(wp, name=name, loc=cq.Location(cq.Vector(*LINK_OFFSETS[p["link"]])),
            color=cq.Color(*p["color"]))

asm.save(f"{OUT}/MINI-01_assembly.step")
json.dump(dict(parts=report, params=dict(BASE_H=BASE_H, SHOULDER_Z=SHOULDER_Z, L1=L1, L2=L2,
                                         WRIST_TO_GRIP=WRIST_TO_GRIP, WRIST_ROT=WRIST_ROT, J4_AXIS=J4_AXIS, FZ=FZ, TOP_CAM=TOP_CAM_POS, WRIST_CAM=WRIST_CAM, GRIP_TRAVEL=GRIP_TRAVEL,
                                         HOMING=HOMING)),
          open(f"{OUT}/mass_report.json", "w"), indent=1)
tot = {}
for n, r in report.items():
    tot[r["link"]] = tot.get(r["link"], 0) + r["mass_g"]
print(json.dumps({k: round(v, 1) for k, v in tot.items()}, indent=1))
print("total g", round(sum(tot.values()), 1))
