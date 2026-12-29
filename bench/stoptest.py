# STOP test through the running program. Runs ON Neo. Lines on stdin are my heartbeat: none for 2.5 s -> STOP and end.
# usage: stoptest.py case:vx,vy,wz:seconds:how ...   how = stop | silent (joystick just goes quiet, as with lost Wi-Fi) | held (joystick keeps sending for 0.3 s after STOP)
import sys,time,os,json,threading,math,urllib.request
sys.path.insert(0,"/home/unitree/free_go2/go2_brain")
import robot_io as R
U="http://127.0.0.1:8080"
def post(p,d):
    return json.loads(urllib.request.urlopen(urllib.request.Request(U+p,json.dumps(d).encode(),{"Content-Type":"application/json"}),timeout=3).read())
def status(): return json.loads(urllib.request.urlopen(U+"/api/status?app=1",timeout=5).read())["status"]
beat=[time.monotonic()]
def hear():
    while sys.stdin.readline(): beat[0]=time.monotonic()
    beat[0]=-1e9
def quit(why):
    for _ in range(5):
        try: post("/api/stop",{}); break
        except Exception: time.sleep(.05)
    try: print("ENDED:",why,flush=True)
    except OSError: pass
    os._exit(2)
def guard():
    while True:
        time.sleep(.1)
        if time.monotonic()-beat[0]>2.5: quit("no heartbeat from the PC")
S=[];P=[];K=[]
def st(m): S.append((time.monotonic(),m.velocity[0],m.velocity[1],m.yaw_speed,m.body_height,m.imu_state.rpy[0],m.imu_state.rpy[1],m.error_code))
def po(m): P.append((time.monotonic(),m.pose.position.x,m.pose.position.y,R.quat_to_yaw(m.pose.orientation)))
def rc(m):
    if max(abs(m.lx),abs(m.ly),abs(m.rx),abs(m.ry))>.15 or m.keys: K.append(1)
R.ChannelFactoryInitialize(0,"eth0"); subs=[]
for a,b,c in (("rt/lf/sportmodestate",R.SportModeState_,st),("rt/utlidar/robot_pose",R.PoseStamped_,po),("rt/wirelesscontroller",R.WirelessController_,rc)):
    s=R.ChannelSubscriber(a,b); s.Init(c,1); subs.append(s)
threading.Thread(target=hear,daemon=True).start(); threading.Thread(target=guard,daemon=True).start()
time.sleep(1.5)
q=status(); print("before:",q["state"],"battery",q["battery"],"motors",q["motors"]["state"],q["motors"]["max"],"remote",q["remote"],"wandering",q["auto"],flush=True)
if not S or not P or q["auto"] or q["remote"] or q["motors"]["state"]!="ok": quit("not ready")
for a in sys.argv[1:]:
    name,v,secs,how=a.split(":"); v=[float(x) for x in v.split(",")]; secs=float(secs)
    p0=P[-1]; t0=time.monotonic(); peak=0
    while time.monotonic()-t0<secs:
        post("/api/joy",dict(zip(("vx","vy","wz"),v)))
        s=S[-1]; peak=max(peak,math.hypot(s[1],s[2])); turn=abs(s[3])
        if math.hypot(P[-1][1]-p0[1],P[-1][2]-p0[2])>.65: break
        if max(abs(s[5]),abs(s[6]))>.6: quit("he tips over")
        if K: quit("remote")
        time.sleep(.08)
    v0=S[-1]; ts=time.monotonic(); ps=P[-1]
    if how!="silent":
        post("/api/stop",{})
        if how=="held":
            pass
    ans=time.monotonic()-ts
    time.sleep(3.5)
    aft=[s for s in S if s[0]>=ts]; mov=[s[0]-ts for s in aft if math.hypot(s[1],s[2])>.08 or abs(s[3])>.15]
    late=[max(math.hypot(s[1],s[2]),abs(s[3])/2) for s in aft if s[0]-ts>1.5]
    rate=len(aft)/3.5; pe=P[-1]
    print("%-8s %-6s speed at STOP %.2f m/s %.2f rad/s | answered %.0f ms | moving until %.2f s | rolled %.0f cm %.0f deg | later max %.2f | walked %.0f cm | %s | %.0f Hz"%(name,how,math.hypot(v0[1],v0[2]),abs(v0[3]),1000*ans,max(mov or [0]),100*math.hypot(pe[1]-ps[1],pe[2]-ps[2]),abs(math.degrees(math.remainder(pe[3]-ps[3],2*math.pi))),max(late or [9]),100*math.hypot(ps[1]-p0[1],ps[2]-p0[2]),status()["state"],rate),flush=True)
post("/api/stop",{}); print("DONE",flush=True); os._exit(0)
