# distance from the middle of the tag to the fixed things beside it, both seen in the same moment (no odometry). usage: gap.py runs name...
import sys; from an import *
R=sum((load(f) for f in sys.argv[1].split(",")),[])
print("run | looks | wall corner left of the tag cm: median, spread between looks | by height 30-45, 45-60, 60-75 cm | wall behind the tag cm, its angle to the tag deg")
for n in sys.argv[2:]:
    try: z={k:v for k,v in np.load("out/%s.npz"%n).items()}
    except Exception: print(n,"no record"); continue
    P=z["p"]; ct,off=z["ct"],np.r_[0,np.cumsum(z["cn"])]; C=[]; Z=[]; last=-9
    for r in R:
        if not P[0,0]<=r["t"]<=P[-1,0] or not r.get("tag") or math.hypot(*r["vel"][:2])>.05 or abs(r["vel"][2])>.06 or (r.get("high") or 0)<.25: continue
        v=view(r)
        if not v or not .85<v[0]<1.6: continue
        k=np.nonzero(abs(ct-r["t"])<.15)[0]
        if len(k)<2: continue
        p=P[abs(P[:,0]-r["t"]).argmin()]; d=np.concatenate([z["c"][off[i]:off[i+1]] for i in k]).astype(float); d=d[abs(d).sum(1)>1e-6]-p[1:4]; c,s=math.cos(p[4]),math.sin(p[4]); u=c*d[:,0]+s*d[:,1]; w=-s*d[:,0]+c*d[:,1]
        a=math.radians(v[2]); X=v[0]-(math.cos(a)*u+math.sin(a)*w); Y=(-math.sin(a)*u+math.cos(a)*w)-v[1]; h=d[:,2]+.31; Z.append(np.c_[X,Y,h])
    if len(Z)<4: print(n,"too few looks",len(Z)); continue
    def corner(q,lo=.30,hi=.75):
        m=(q[:,2]>lo)&(q[:,2]<hi)&(q[:,0]>.08)&(q[:,0]<.45)&(q[:,1]>.12)&(q[:,1]<.75); y=np.sort(q[m,1]); return 100*y[max(3,len(y)//50)] if len(y)>25 else np.nan
    G=[corner(np.concatenate(Z[i:i+4])) for i in range(0,len(Z)-3,4)]; A=np.concatenate(Z)
    m=(A[:,2]>.45)&(A[:,2]<.9)&(abs(A[:,1])<.22)&(abs(A[:,0])<.35); q=A[m]; wl="-"
    if len(q)>60:
        k=np.ones(len(q),bool)
        for _ in range(5): f=np.polyfit(q[k,1],q[k,0],1); k=abs(q[:,0]-np.polyval(f,q[:,1]))<.025
        wl="%5.1f %5.1f (%d)"%(-100*f[1],math.degrees(math.atan(f[0])),k.sum())
    print("%-3s | %3d | %5.1f  %4.1f | %5.1f %5.1f %5.1f | %s"%(n,len(Z),np.nanmedian(G),np.nanstd(G),corner(A,.30,.45),corner(A,.45,.6),corner(A,.6,.75),wl))
