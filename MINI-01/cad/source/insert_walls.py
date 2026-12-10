import json, cadquery as cq, sys
OUT = sys.argv[1]
F = json.load(open(f"{OUT}/fasteners.json"))
cache = {}
def part(n):
    if n not in cache: cache[n] = cq.importers.importStep(f"{OUT}/{n}.step").val()
    return cache[n]
def perp(v):
    a = cq.Vector(1, 0, 0) if abs(v.x) < 0.9 else cq.Vector(0, 1, 0)
    return v.cross(a).normalized()
res = []
for f in F:
    if f["type"] != "insert" or f["joins"][0] == "stand": continue
    v = cq.Vector(*f["n"]).normalized(); o = cq.Vector(*f["p"]) + v * 0.4
    pl = cq.Plane(origin=o.toTuple(), xDir=perp(v).toTuple(), normal=v.toTuple())
    L = f["depth"] - 0.8; r = f["dia"] / 2
    for w in (0.8, 1.2):
        ring = cq.Workplane(pl).circle(r + w).circle(r).extrude(L).val()
        fr = ring.intersect(part(f["joins"][0])).Volume() / ring.Volume()
        if w == 0.8: f08 = fr
    res.append((min(f08, fr), f08, fr, f["joins"][0], [round(x, 1) for x in f["p"]], f["spec"]))
res.sort()
for x in res[:25]: print(f"wall0.8 {x[1]:.2f} wall1.2 {x[2]:.2f}", *x[3:])
