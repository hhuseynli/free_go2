# what stands between him and the tag: LiDAR points in the tag's frame. usage: front.py npz run [phase]
import sys; from an import *
z={k:v for k,v in np.load(sys.argv[1]).items()}; P=z["p"]; R=[r for r in load(sys.argv[2]) if P[0,0]<=r["t"]<=P[-1,0]]
off=np.r_[0,np.cumsum(z["cn"])]; H={}
n=0; Z=[]
for r in R:
    if not(r.get("tag") and math.hypot(*r["vel"][:2])<.06 and abs(r["vel"][2])<.08): continue
    v=view(r)
    if not v or not .6<v[0]<1.55 or (r.get("high") or 0)<.25: continue
    p=P[abs(P[:,0]-r["t"]).argmin()]; k=np.nonzero(abs(z["ct"]-r["t"])<.06)[0]
    if not len(k): continue
    d=np.concatenate([z["c"][off[i]:off[i+1]] for i in k]).astype(np.float32)-p[1:4].astype(np.float32); c,s=math.cos(p[4]),math.sin(p[4]); u=c*d[:,0]+s*d[:,1]; w=-s*d[:,0]+c*d[:,1]
    a=math.radians(v[2]); n+=1
    # tag frame: X from the tag towards the room, Y left of the tag as he sees it
    X=v[0]-(math.cos(a)*u+math.sin(a)*w); Y=(-math.sin(a)*u+math.cos(a)*w)-v[1]; Z.append(np.c_[X,Y,d[:,2]])
Z=np.concatenate(Z); print("looks",n,"points",len(Z))
q=Z[(Z[:,0]>-.1)&(Z[:,0]<.7)&(abs(Z[:,1])<.6)]
print("points higher than 6 cm above the floor (floor about -0.32), rows: m in front of the tag, columns: left(+) to right(-) of the tag, 5 cm cells")
for lo,hi in ((-.26,-.16),(-.16,-.02),(-.02,.35)):
    print("height %.2f..%.2f above the floor"%(lo+.32,hi+.32)); m=q[(q[:,2]>lo)&(q[:,2]<=hi)]
    h,_,_=np.histogram2d(m[:,0],m[:,1],bins=[np.arange(-.1,.71,.05),np.arange(-.6,.61,.05)])
    print("        "+"".join("%4d"%round(100*y) for y in np.arange(.575,-.6,-.05)))
    for i,row in enumerate(h): print("%5.2f m "%(-.1+.05*i+.025)+"".join("%4d"%x if x else "   ." for x in row[::-1]))
