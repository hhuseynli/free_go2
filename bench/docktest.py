# one docking (or getting off) through the running program, recorded. Runs ON Neo; stdin = heartbeat. usage: docktest.py dock|undock|home NAME [max s]
import sys,time,os,json,threading,math,urllib.request
sys.path.insert(0,"/home/unitree/free_go2/go2_brain")
import numpy as np, robot_io as R
what,name=sys.argv[1:3]; LIM=float(sys.argv[3]) if len(sys.argv)>3 else 170
U="http://127.0.0.1:8080"
def post(p,d): return json.loads(urllib.request.urlopen(urllib.request.Request(U+p,json.dumps(d).encode(),{"Content-Type":"application/json"}),timeout=4).read())
def status(): return json.loads(urllib.request.urlopen(U+"/api/status?app=1",timeout=5).read())["status"]
beat=[time.monotonic()]; C=[];P=[];K=[];A=[];I=[]
def quit(why,code=2):
    if code:
        for _ in range(5):
            try: post("/api/stop",{}); break
            except Exception: time.sleep(.05)
    f="/home/unitree/probe/test/%s.npz"%name
    if C: np.savez_compressed(f,ct=np.array([c[0] for c in C]),cn=np.array([len(c[1]) for c in C]),c=np.concatenate([c[1] for c in C]).astype(np.float16),p=np.array(P),amp=np.array(A),imu=np.array(I))
    try: print("ENDED:",why,flush=True)
    except OSError: pass
    os._exit(code)
def hear():
    while sys.stdin.readline(): beat[0]=time.monotonic()
    beat[0]=-1e9
def guard():
    while True:
        time.sleep(.1)
        if time.monotonic()-beat[0]>3: quit("no heartbeat from the PC")
        if K: quit("remote")
def cloud(m):
    if m.header.stamp.nanosec%2==0 or 1:
        p=R.RobotIO._parse_xyz(m)
        if p is not None and P:
            q=P[-1]; d=np.hypot(p[:,0]-q[1],p[:,1]-q[2]); C.append((time.time(),p[d<2.6]))
def pose(m): P.append((time.time(),m.pose.position.x,m.pose.position.y,m.pose.position.z,R.quat_to_yaw(m.pose.orientation)))
def low(m): A.append((time.time(),m.bms_state.current/1000.))
def sp(m): I.append((time.time(),m.imu_state.rpy[0],m.imu_state.rpy[1],m.imu_state.rpy[2],m.body_height))
def rc(m):
    if max(abs(m.lx),abs(m.ly),abs(m.rx),abs(m.ry))>.15 or m.keys: K.append(1)
R.ChannelFactoryInitialize(0,"eth0"); subs=[]
for a,b,c in (("rt/utlidar/robot_pose",R.PoseStamped_,pose),("rt/utlidar/cloud_deskewed",R.PointCloud2_,cloud),("rt/lf/lowstate",R.LowState_,low),("rt/lf/sportmodestate",R.SportModeState_,sp),("rt/wirelesscontroller",R.WirelessController_,rc)):
    s=R.ChannelSubscriber(a,b); s.Init(c,1); subs.append(s)
threading.Thread(target=hear,daemon=True).start(); threading.Thread(target=guard,daemon=True).start()
time.sleep(1); q=status(); ev=q["events"][-1:] ; seen=set(q["events"])
if q["auto"] or q["remote"] or q["motors"]["state"]!="ok": quit("not ready: %s"%q["motors"])
r=post(*{"dock":("/api/dock",{"on":True,"target_cm":40}),"undock":("/api/undock",{"sure":False}),"home":("/api/home",{"on":True})}[what] if what[:4]!="goto" else ("/api/goto",dict(zip(("on","x","y"),[True]+[float(v) for v in what[5:].split(",")]))))
print("start:",r.get("ok"),r.get("error",""),"battery",q["battery"],"motors",q["motors"]["max"],flush=True)
if not r.get("ok"): quit("refused",0)
t0=time.monotonic(); ppl=0; good=None; idle=0
while time.monotonic()-t0<LIM:
    time.sleep(.5); q=status()
    for e in q["events"]:
        if e not in seen: seen.add(e); print(e,flush=True)
    ppl=ppl+1 if (q["cam"].get("people") or 0)>0 else 0
    if ppl>=3: quit("a person in the camera")
    if q["motors"]["state"]!="ok": quit("motors warm")
    run=(q["dock"].get("run") or {})
    if what!="undock" and q["charging"]:
        good=good or time.monotonic()
        if time.monotonic()-good>6: print("CHARGING %.1f A after %.0f s"%(np.median([a[1] for a in A[-40:]]),good-t0),flush=True); quit("ok",0)
    idle=idle+1 if q["state"]=="STOPPED" else 0
    if idle>=(16 if what in ("dock","home") else 5): print("state:",q["state"],q["info"],run.get("result"),"charging",q["charging"],flush=True); quit("over",0)
quit("time is up")
