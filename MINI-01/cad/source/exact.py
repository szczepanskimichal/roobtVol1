import sys,json,cadquery as cq,numpy as np
exec(open("frames.py").read())
OUT=sys.argv[1];rep=json.load(open(f"{OUT}/mass_report.json"));P=rep["params"]
q=[float(x) for x in sys.argv[2].split(",")]
F=frames(q,P)
def get(n):
    s=cq.importers.importStep(f"{OUT}/{n}.step").val()
    M=F[rep["parts"][n]["link"]]
    from OCP.gp import gp_Trsf
    t=gp_Trsf(); t.SetValues(*[float(M[i][j]) for i in range(3) for j in range(4)])
    return s.moved(cq.Location(t))
for pr in sys.argv[3:]:
    a,b=pr.split(":")
    i=get(a).intersect(get(b))
    v=i.Volume()
    bb=i.BoundingBox() if v>1e-6 else None
    print(f"{a} x {b}: {v:.1f} mm3", "" if not bb else f"bb x[{bb.xmin:.1f},{bb.xmax:.1f}] y[{bb.ymin:.1f},{bb.ymax:.1f}] z[{bb.zmin:.1f},{bb.zmax:.1f}]")
