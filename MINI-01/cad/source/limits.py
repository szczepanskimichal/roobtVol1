import sys,json
sys.argv=[sys.argv[0],sys.argv[1] if len(sys.argv)>1 else "out"]
exec(open("depth.py").read().split('if __name__')[0])
base=set(pairs([0,0,0,0,5],thr=0.5,cross_only=True))
print("baseline",base)
def sweep(j,sign,start=[0,0,0,0,5],step=3):
    q=list(start)
    for a in range(0,181,step):
        q[j]=sign*a
        hit=set(pairs(q,thr=0.6,cross_only=True))-base
        if hit: return sign*(a-step),hit
    return sign*180,None
res={}
for j in (1,2,3):
    for sg in (1,-1):
        lim,h=sweep(j,sg); res[(j,sg)]=lim; print("J%d"%(j+1),lim,h)
