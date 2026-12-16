import sys, json, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
OUT=sys.argv[1]; rep=json.load(open(f"{OUT}/mass_report.json"))
P=rep["params"]; BH,SZ,L1,L2,FZ=P["BASE_H"],P["SHOULDER_Z"],P["L1"],P["L2"],P["FZ"]
q=[float(a) for a in sys.argv[3:8]] if len(sys.argv)>3 else [0,0,0,0,0]
def Rz(a):c,s=np.cos(a),np.sin(a);return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])
def Ry(a):c,s=np.cos(a),np.sin(a);return np.array([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]])
def Rx(a):c,s=np.cos(a),np.sin(a);return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]])
def T(x,y,z):m=np.eye(4);m[:3,3]=[x,y,z];return m
r=np.radians
F={"base_link":np.eye(4),"desk":np.eye(4)}
import os
DESK=os.environ.get("DESK")=="1"
F["link1"]=T(0,0,BH)@Rz(r(q[0]))
F["link2"]=F["link1"]@T(0,0,SZ)@Ry(r(q[1]))
F["link3"]=F["link2"]@T(0,0,L1)@Ry(r(q[2]))
F["link4"]=F["link3"]@T(0,0,L2)@(Ry(r(q[3])) if P.get("J4_AXIS","X")=="Y" else Rx(r(q[3])))
g=q[4]
F["finger_l"]=F["link4"]@T(0,-2-g,FZ); F["finger_r"]=F["link4"]@T(0,2+g,FZ)
cols={"print":(.92,.92,.94),"motor":(.25,.4,.75),"buy":(.1,.45,.25),"cable":(.85,.12,.1),"hw":(.12,.12,.13)}
fig=plt.figure(figsize=(9,9)); ax=fig.add_subplot(111,projection="3d")
allv=[]
for n,p in rep["parts"].items():
    if p["link"]=="desk" and not DESK: continue
    m=trimesh.load(f"{OUT}/{n}.stl"); m.apply_transform(F[p["link"]])
    c=cols[p["kind"]]
    if "gear" in n: c=(.95,.45,.1)
    if n.startswith(("cap","lid","base_bottom","finger")): c=(.35,.36,.4)
    if "pin_" in n: c=(.7,.7,.72)
    tri=m.vertices[m.faces]; nrm=m.face_normals
    shade=np.clip(0.45+0.55*nrm@np.array([.4,-.6,.7])/np.linalg.norm([.4,-.6,.7]),0.25,1)
    fc=np.array(c)[None,:]*shade[:,None]
    ax.add_collection3d(Poly3DCollection(tri,facecolors=fc,edgecolor="none",linewidth=0))
    allv.append(m.vertices)
V=np.vstack(allv); c=(V.max(0)+V.min(0))/2; s=(V.max(0)-V.min(0)).max()/2
ax.set_xlim(c[0]-s,c[0]+s);ax.set_ylim(c[1]-s,c[1]+s);ax.set_zlim(c[2]-s,c[2]+s)
az=float(sys.argv[8]) if len(sys.argv)>8 else -60
ax.view_init(elev=18,azim=az); ax.set_box_aspect((1,1,1)); ax.axis("off")
plt.tight_layout(); plt.savefig(sys.argv[2],dpi=110)
