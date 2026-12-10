import math
src=open('build.py').read()
exec("import math\n"+src[src.index("def involute_gear"):src.index("def spur")])
from shapely.geometry import Polygon, Point
from shapely import affinity
def poly(m,z,internal=False):
    P=Polygon(involute_gear(m,z,internal=internal)).buffer(0)
    if internal:
        ring=Point(0,0).buffer(m*z/2+3*m,256).difference(Point(0,0).buffer(m*z/2-m+0.15,256))
        return ring.difference(P)
    return P
for m,zp,zg,i in ((0.8,12,36,False),(1.0,12,40,True),(0.8,12,24,False),(0.8,12,40,True)):
    A=poly(m,zp); B=poly(m,zg,i); cd=m*(zg-zp)/2 if i else m*(zp+zg)/2
    best=None
    for j in range(40):
        off=360/zg*j/40; w=0
        for k in range(30):
            a=360/zp*k/30
            pa=affinity.translate(affinity.rotate(A,a,origin=(0,0)),cd,0)
            b=off+((-a*zp/zg) if not i else (a*zp/zg))
            w=max(w,pa.intersection(affinity.rotate(B,b,origin=(0,0))).area)
        if best is None or w<best[0]: best=(w,off)
    # also min clearance (backlash) at best phase
    print(m,zp,zg,"internal" if i else "ext","worst overlap mm2:",round(best[0],4))
print("depth check")
for m,zp,zg,i in ((0.8,12,36,False),(1.0,12,40,True),(0.8,12,24,False)):
    A=poly(m,zp); B=poly(m,zg,i); cd=m*(zg-zp)/2 if i else m*(zp+zg)/2
    best=None
    for j in range(40):
        off=360/zg*j/40; w=0; dep=0
        for k in range(30):
            a=360/zp*k/30
            pa=affinity.translate(affinity.rotate(A,a,origin=(0,0)),cd,0)
            b=off+((-a*zp/zg) if not i else (a*zp/zg))
            x=pa.intersection(affinity.rotate(B,b,origin=(0,0)))
            if x.area>w: w=x.area
            if not x.is_empty:
                for g in getattr(x,'geoms',[x]):
                    r=g.minimum_rotated_rectangle
                    if r.geom_type=='Polygon':
                        c=list(r.exterior.coords); import math as M
                        d=min(M.dist(c[0],c[1]),M.dist(c[1],c[2])); dep=max(dep,d)
        if best is None or w<best[0]: best=(w,dep)
    print(m,zp,zg,i,"area",round(best[0],4),"max depth mm",round(best[1],3))
