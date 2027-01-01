import sys; from an import *; sys.path.insert(0,"."); import nav
print("CORRIDOR",nav.CORRIDOR if hasattr(nav,"CORRIDOR") else "?", "HALF_W",getattr(nav,"ROBOT_HALF_W","?"),"HALF_LEN",getattr(nav,"ROBOT_HALF_LEN","?"))
z={k:v for k,v in np.load(sys.argv[1]).items()}; P=z["p"]; R=[r for r in load(sys.argv[2]) if P[0,0]<=r["t"]<=P[-1,0]]; off=np.r_[0,np.cumsum(z["cn"])]
last=-9
for r in R:
    if r.get("dock")!="straight" or any(r["cmd"]) or r["t"]-last<1.5: continue
    last=r["t"]; p=P[abs(P[:,0]-r["t"]).argmin()]; k=np.nonzero(abs(z["ct"]-r["t"]+.4)<.4)[0]; d=np.concatenate([z["c"][off[i]:off[i+1]] for i in k]).astype(np.float32)-p[1:4].astype(np.float32)
    c,s=math.cos(p[4]),math.sin(p[4]); u=c*d[:,0]+s*d[:,1]; w=-s*d[:,0]+c*d[:,1]; h=d[:,2]; m=(u>.3)&(u<1.0)&(abs(w)<.28)&(h>-.22)&(h<.4)
    v=view(r) if r.get("tag") else None
    if not v: continue
    q=np.c_[u,w,h][m]; q=q[q[:,0].argsort()]
    def side(g): return "none" if len(g)<12 else "from %.2f m ahead, %.0f..%.0f cm left, %.0f..%.0f cm high (%d)"%(np.percentile(g[:,0],5),100*g[:,1].min(),100*g[:,1].max(),32+100*g[:,2].min(),32+100*g[:,2].max(),len(g))
    n=q[q[:,0]<v[0]-.07]
    print("%.1f tag %.2f m, he is %.0f cm right of it, turned %.0f | LEFT %s | RIGHT %s"%(r["t"]%1000,v[0],100*v[1],v[2],side(n[n[:,1]>0]),side(n[n[:,1]<0])))
