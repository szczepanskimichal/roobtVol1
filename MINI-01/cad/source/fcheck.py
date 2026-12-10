"""Check every screw/nut/insert: (1) it sits in a hole (no overlap with any part except where it is tapped into
plastic on purpose), (2) a straight hex key reaches its head after the parts listed in 'removed' are taken off."""
import sys, json, math, cadquery as cq, numpy as np
from OCP.gp import gp_Trsf
exec(open("frames.py").read())
OUT = sys.argv[1]; q = [float(x) for x in (sys.argv[2] if len(sys.argv) > 2 else "0,0,0,0,5").split(",")]
rep = json.load(open(f"{OUT}/mass_report.json")); P = rep["params"]; F = frames(q, P)
FA = json.load(open(f"{OUT}/fasteners.json"))
INS_M3, INS_M2 = (4.0, 5.7), (3.2, 4.0)
HEAD = {2: (3.8, 2.0, 1.5), 3: (5.5, 3.0, 2.5)}; NUT = {2: (4.0, 1.6), 3: (5.5, 2.4)}
def _perp(d):
    v = cq.Vector(1, 0, 0) if abs(d.normalized().x) < 0.9 else cq.Vector(0, 1, 0)
    return v.cross(d).normalized().toTuple()
def ax(p, n, r, l0, l1):
    v = cq.Vector(*n).normalized(); o = cq.Vector(*p) + v * l0
    return cq.Workplane(cq.Plane(origin=o.toTuple(), xDir=_perp(v), normal=v.toTuple())).circle(r).extrude(l1 - l0).val()
def solid(f):
    d, p, n = f["d"], f["p"], f["n"]
    if f["type"] == "screw":
        hd, hh, _ = HEAD[d]; return ax(p, n, hd / 2, -hh, 0).fuse(ax(p, n, d / 2 - 0.05, 0, f["L"]))
    if f["type"] == "insert":
        return ax(p, n, f["dia"] / 2 - 0.02, 0.05, f["depth"] - 0.05).cut(ax(p, n, d / 2 + 0.02, -1, f["depth"] + 1))
    af, m = NUT[d]; v = cq.Vector(*n).normalized()
    return (cq.Workplane(cq.Plane(origin=p, xDir=_perp(v), normal=v.toTuple())).polygon(6, af / math.cos(math.radians(30)))
            .extrude(m).val().cut(ax(p, n, d / 2 + 0.02, -1, m + 1)))
def key(f):
    d, p, n = f["d"], f["p"], f["n"]; hd, hh, k = HEAD[d]
    return ax(p, n, k / 2 + 0.2, -hh - 60, -hh - 0.3)
def mv(s, link):
    M = F[link]; t = gp_Trsf(); t.SetValues(*[float(M[i][j]) for i in range(3) for j in range(4)])
    return s.moved(cq.Location(t))
parts = {}
for nme, pr in rep["parts"].items():
    if pr["kind"] == "hw":
        continue
    s = cq.importers.importStep(f"{OUT}/{nme}.step").val()
    parts[nme] = mv(s, pr["link"])
bbs = {k: v.BoundingBox() for k, v in parts.items()}
def hits(sol, skip):
    bb = sol.BoundingBox(); out = []
    for k, v in parts.items():
        if k in skip: continue
        b = bbs[k]
        if b.xmax < bb.xmin or b.xmin > bb.xmax or b.ymax < bb.ymin or b.ymin > bb.ymax or b.zmax < bb.zmin or b.zmin > bb.zmax:
            continue
        vol = sol.intersect(v).Volume()
        if vol > 0.05: out.append((k, round(vol, 2)))
    return out
bad = 0
for i, f in enumerate(FA):
    s = mv(solid(f), f["link"])
    skip = set(f["joins"]) if f.get("tapped") else set()
    if f["joins"] == ["stand"]: skip |= {k for k in parts if k.startswith("cam_")}
    h = hits(s, skip)
    acc = []
    if f["type"] == "screw" and not f.get("bench"):
        acc = hits(mv(key(f), f["link"]), set(f["removed"]) | {"camera_top_placeholder"})
    if h or acc:
        bad += 1
        print(f"#{i} {f['spec']} {f['link']} p={[round(x,1) for x in f['p']]} joins={f['joins']}  FIT:{h}  KEY:{acc}")
print(f"checked {len(FA)} fasteners, problems: {bad}")
