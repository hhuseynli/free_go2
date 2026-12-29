# replay of his steering while he walks in: what the line follower believed against what the tag says at the end
import sys,glob; from an import *; import dock40, dock_line as dl, dock_vision as dv
rows=[]; B0=float(sys.argv[1]) if len(sys.argv)>1 else 0.; K=float(sys.argv[2]) if len(sys.argv)>2 else 1.
for f in sorted(glob.glob("runs/run_*.gz")):
    R=load(f); k=1
    while k<len(R):
        if not(R[k].get("dock")=="straight" and R[k-1].get("dock")=="measure"): k+=1; continue
        g=k-1
        while R[g].get("dock")=="measure": g-=1
        j=k
        while j<len(R) and R[j].get("dock")=="straight": j+=1
        m=j
        while m<len(R) and R[m].get("dock")=="settle": m+=1
        if m<len(R) and R[m].get("dock")=="lie":
            A=[v for v in (view(r) for r in R[g+8:k] if r.get("tag")) if v]; B=[r for r in R[j:m] if r.get("tag")][-8:]
            if len(A)>5 and len(B)>2 and R[k-1]["raw"]:
                l,y=np.median([a[1] for a in A]),np.median([a[2] for a in A]); L=dl.Line(R[k-1]["raw"],l,y+B0); cor=0
                for r in R[k:j]:
                    if not r.get("tag"): continue
                    c=r["tag"]; side=np.mean([math.dist(c[i],c[(i+1)%4]) for i in range(4)]); cx=np.mean([q[0] for q in c]); t={"corners":c,"img":(1920,1080),"cx":cx,"side":side}
                    c0=L.c; L.see(r["raw"],dock40.CAM_X,dv.LENS_F*.1/side,dv.bearing(t)); cor+=L.c-c0
                vb=np.median([view(r) for r in B],0); rb=[np.median([r["raw"][i] for r in B]) for i in range(3)]
                s,tu=L.errors(rb); s0=s-cor
                rows.append((100*(l-dl.LINE_L),y,100*s0,100*s,100*(vb[1]-dl.LINE_L),math.degrees(tu),vb[2],100*cor)); print(f[-22:-9],"start off %5.1f yaw %5.1f | end: odo alone believes %5.1f, follower %5.1f, TAG %5.1f cm | turn: follower %5.1f tag %5.1f"%rows[-1][:7])
        k=max(j,k+1)
q=np.array(rows); print(len(q),"mean",q.mean(0).round(1),"std",q.std(0).round(1))
e=q[:,4]-q[:,3]; e0=q[:,4]-q[:,2]; print("angle %+.1f: follower wrong by %.1f +- %.1f cm (worst %.1f), odometry alone %.1f +- %.1f, yaw %.1f +- %.1f"%(B0,e.mean(),e.std(),abs(e).max(),e0.mean(),e0.std(),(q[:,6]-q[:,5]).mean(),(q[:,6]-q[:,5]).std()))
print("TAG - odo: %.1f cm, yaw tag - odo %.1f deg"%((q[:,4]-q[:,2]).mean(),(q[:,6]-q[:,5]).mean()))
