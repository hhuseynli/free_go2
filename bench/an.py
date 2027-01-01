# every recorded docking of a series: where he stands at the end, where he LIES (the tag is seen while lying), and the wall by LiDAR
import sys,json,math,zlib,glob,re,os
sys.path.insert(0,__import__("os").path.expanduser("~/projects/office_go2/work/wt_v60/go2_brain"))
import numpy as np, dock
wrap=lambda a:math.atan2(math.sin(a),math.cos(a))
def load(f):
    o=[]; z=zlib.decompressobj(31); b=b""; raw=open(f,"rb").read()
    try:
        for i in range(0,len(raw),4096): b+=z.decompress(raw[i:i+4096])
    except zlib.error: pass                      # cut off by a power cut: what is there counts
    for l in b.split(b"\n"):
        try: o.append(json.loads(l))
        except ValueError: pass
    return o
def view(r):
    q=dock.tag_view({"corners":np.array(r["tag"],np.float32),"id":0,"img":(1920,1080)}); return q and q[:3]
def wall(z,t0,t1):
    P=z["p"]; ct,cn=z["ct"],z["cn"]; off=np.r_[0,np.cumsum(cn)]
    p=P[(P[:,0]>=t0)&(P[:,0]<=t1)]; k=np.nonzero((ct>=t0)&(ct<=t1))[0][-60:]
    if len(p)<5 or len(k)<4: return None
    x,y,zz,w=np.median(p[:,1:],0); c_=z["c"]
    d=np.concatenate([c_[off[i]:off[i+1]] for i in k]).astype(np.float32)-np.array([x,y,zz],np.float32); c,s=math.cos(w),math.sin(w)
    u=c*d[:,0]+s*d[:,1]; v=-s*d[:,0]+c*d[:,1]; h=d[:,2]; m0=(h>-.1)&(h<.9)&(u>.4)&(u<2.4)&(abs(v)<1.1); U,V=u[m0],v[m0]
    if len(U)<200: return None
    rg=np.random.RandomState(0); best=(0,)
    for _ in range(1200):
        i,j=rg.randint(len(U),size=2)
        if abs(V[i]-V[j])<.5: continue
        m=(U[i]-U[j])/(V[i]-V[j]); q=U[i]-m*V[i]
        if abs(m)>.8: continue
        n=(abs(U-m*V-q)<.02*math.sqrt(1+m*m)).sum()
        if n>best[0]: best=(n,m,q)
    n,m,q=best
    for _ in range(3): kk=abs(U-m*V-q)<.025; m,q=np.polyfit(V[kk],U[kk],1)
    return math.degrees(math.atan(-m)),q,n/len(U)
if __name__=="__main__":
    R=[]; [R.extend(load(f)) for f in sys.argv[2:]]
    rows=[]
    print("run | walk-in starts: l yaw | standing on the pad: D l yaw | LYING: D l yaw | turned while lying down (odo) | walk-in odo: fwd left | wall-tag deg: measure, settle, lying | A, tries, s")
    for f in sorted(glob.glob("out/%s*.npz"%sys.argv[1]),key=lambda f:int(re.findall(r"(\d+)\.npz",f)[0])):
        z={k:v for k,v in np.load(f).items()}; t0,t1=z["p"][0,0],z["p"][-1,0]; L=[r for r in R if t0<=r["t"]<=t1]
        ph=[r.get("dock") for r in L]; tag=lambda G:[q for q in (view(r) for r in G if r.get("tag")) if q]
        if "lie" not in ph: print(f,"never lay down"); continue
        e=len(ph)-1-ph[::-1].index("lie"); b=e
        while ph[b]=="lie": b-=1
        s=b
        while ph[s]=="settle": s-=1
        w=s
        while ph[w]=="straight": w-=1
        g=w
        while ph[g]=="measure": g-=1
        M,S=L[g+1:w+1],L[s+1:b+1][-8:]
        lying=[r for r in L[b+1:] if (r.get("high") or 1)<.12][8:]
        a,c,d=[np.median(tag(G),0) if tag(G) else [np.nan]*3 for G in (M[-14:],S,lying)]
        ra,rb,rc=[np.median([r["raw"] for r in G],0) for G in (M[-5:],S,lying[-5:] or S)]
        h=ra[2]+math.radians(a[2]); dx,dy=rb[0]-ra[0],rb[1]-ra[1]
        W=[wall(z,G[0]["t"]+x,G[-1]["t"]) if G else None for G,x in ((M,.8),(L[s+1:b+1],.8),(lying,0))]
        amp=z["amp"]; tx=open("out/s_%s.txt"%os.path.basename(f)[:-4]).read(); m=re.search(r"CHARGING ([\d.]+) A after (\d+) s",tx)
        row=[100*a[1],a[2],c[0],100*c[1],c[2],d[0],100*d[1],d[2],math.degrees(wrap(rc[2]-rb[2])),math.cos(h)*dx+math.sin(h)*dy,100*(-math.sin(h)*dx+math.cos(h)*dy)]+[q[0]-t[2] if q else np.nan for q,t in zip(W,(a,c,d))]
        rows.append(row); print("%-4s| %5.1f %5.1f | %.2f %5.1f %5.1f | %.2f %5.1f %5.1f | %5.1f | %.2f %5.1f | %5.1f %5.1f %5.1f | %s A %d retries %s s"%((os.path.basename(f)[:-4],)+tuple(row)+(m and m.group(1),tx.count("trying again"),m and m.group(2))))
    q=np.array(rows,float); np.set_printoptions(precision=1,suppress=True,linewidth=200); print("mean",np.nanmean(q,0)); print("std ",np.nanstd(q,0))
