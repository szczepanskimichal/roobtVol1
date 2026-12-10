import sys, json, numpy as np, trimesh
exec(open("frames.py").read())
OUT=sys.argv[1]; rep=json.load(open(f"{OUT}/mass_report.json")); P=rep["params"]
meshes={n:trimesh.load(f"{OUT}/{n}.stl") for n in rep["parts"]}
def pairs(q, thr=0.3, cross_only=False):
    F=frames(q,P); cm=trimesh.collision.CollisionManager()
    for n,p in rep["parts"].items(): cm.add_object(n,meshes[n],transform=F[p["link"]])
    hit,data=cm.in_collision_internal(return_data=True)
    d={}
    for c in data:
        a,b=sorted(c.names); d[(a,b)]=max(d.get((a,b),0),c.depth)
    return {k:v for k,v in d.items() if v>thr and (not cross_only or rep["parts"][k[0]]["link"]!=rep["parts"][k[1]]["link"])}
if __name__=="__main__":
    q=[float(x) for x in sys.argv[2:7]] if len(sys.argv)>2 else [0,0,0,0,5]
    for k,v in sorted(pairs(q).items()): print(f"{v:6.2f}",*k)
