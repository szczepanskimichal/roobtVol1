import numpy as np
def _Rz(a):c,s=np.cos(a),np.sin(a);return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])
def _Ry(a):c,s=np.cos(a),np.sin(a);return np.array([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]])
def _Rx(a):c,s=np.cos(a),np.sin(a);return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]])
def _T(x,y,z):m=np.eye(4);m[:3,3]=[x,y,z];return m
def frames(q,P):
    r=np.radians;F={"base_link":np.eye(4),"desk":np.eye(4)}
    F["link1"]=_T(0,0,P["BASE_H"])@_Rz(r(q[0]))
    F["link2"]=F["link1"]@_T(0,0,P["SHOULDER_Z"])@_Ry(r(q[1]))
    F["link3"]=F["link2"]@_T(0,0,P["L1"])@_Ry(r(q[2]))
    F["link4"]=F["link3"]@_T(0,0,P["L2"])@(_Ry(r(q[3])) if P.get("J4_AXIS","X")=="Y" else _Rx(r(q[3])))
    F["finger_l"]=F["link4"]@_T(0,-2-q[4],P["FZ"]);F["finger_r"]=F["link4"]@_T(0,2+q[4],P["FZ"])
    return F
