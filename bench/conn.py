# 30 min, once a second: dispenser status, Neo's app (login page, https), and the router, all from this PC. Only reads.
import threading,time,urllib.request,ssl,json,subprocess,sys
SECS=float(sys.argv[1]); T0=time.time(); X=ssl._create_unverified_context(); log={}
def http(u,to):
    t=time.time(); r=urllib.request.urlopen(u,timeout=to,context=X if u.startswith("https") else None); b=r.read(); return time.time()-t,b
def loop(n,f):
    L=log[n]=[]
    while time.time()-T0<SECS:
        t=time.time()
        try: d,x=f(); L.append((t-T0,1,d,x))
        except Exception as e: L.append((t-T0,0,time.time()-t,type(e).__name__))
        time.sleep(max(0,1-(time.time()-t)))
def disp():
    d,b=http("http://%s/api/status"%__import__("os").environ["DISP"],3); s=json.loads(b); return d,(s.get("rssi"),s.get("uptime_s"))
def app(): d,b=http("https://NEO_ADDRESS:8443/login",3); return d,len(b)
def ping(h):
    def f():
        t=time.time()
        if subprocess.run(["ping","-c1","-W1",h],stdout=subprocess.DEVNULL).returncode: raise TimeoutError
        return time.time()-t,0
    return f
th=[threading.Thread(target=loop,args=a) for a in (("dispenser",disp),("disp ping",ping(__import__("os").environ["DISP"])),("app",app),("neo ping",ping(__import__("os").environ["NEO"])),("router ping",ping(__import__("os").environ["ROUTER"])))]
[t.start() for t in th]; [t.join() for t in th]
for n,L in log.items():
    g=[];cur=None
    for t,ok,d,x in L:
        if not ok: cur=cur or t; end=t+d
        elif cur is not None: g.append((round(cur),round(t-cur,1))); cur=None
    ds=sorted(d for _,ok,d,_ in L if ok)
    print("%-11s %d asks, %.2f %% answered, median %.0f ms, 99%% %.0f ms, gaps (at s, length s): %s"%(n,len(L),100*sum(l[1] for l in L)/len(L),1000*ds[len(ds)//2],1000*ds[int(len(ds)*.99)],g))
r=[x for _,ok,_,x in log["dispenser"] if ok]; print("dispenser signal",min(a for a,_ in r),"to",max(a for a,_ in r),"dBm, restarts:",sum(b[1]<a[1] for a,b in zip(r,r[1:])))
