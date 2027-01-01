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
START={"auto":("/api/auto",{"on":True}),"home":("/api/home",{"on":True}),"dock":("/api/dock",{"on":True,"target_cm":40}),"undock":("/api/undock",{}),"wiggle":("/api/gesture",{"name":"wiggle"}),"bow":("/api/gesture",{"name":"bow"}),
  "party":("/api/party",{"on":True,"mode":"classic"}),"disco":("/api/party",{"on":True,"mode":"disco"}),"hello":("/api/action",{"name":"hello"}),"stretch":("/api/action",{"name":"stretch"}),"heart":("/api/action",{"name":"heart"}),
  "dance":("/api/action",{"name":"dance"}),"dance2":("/api/action",{"name":"dance2"}),"content":("/api/action",{"name":"content"}),"scrape":("/api/action",{"name":"scrape"})}
def rates(s,o):          # leaning counts too: how fast body angles change
    return math.hypot(s[1],s[2]),abs(s[3])
for a in sys.argv[1:]:   # name:seconds of real movement before STOP
    name,secs=a.split(":"); secs=float(secs); r=post(*START[name]); t0=time.monotonic(); p0=P[-1]; mov=0.; last=t0
    if not r.get("ok"): print(name,"REFUSED:",r.get("error"),flush=True); continue
    body=name not in ("auto","home","dock","undock")
    while time.monotonic()-t0<40:
        time.sleep(.05); n=time.monotonic(); s=S[-1]; o=[q for q in S if q[0]>s[0]-.3][0]
        go=math.hypot(s[1],s[2])>.15 or abs(s[3])>.4 or body and (max(abs(s[k]-o[k]) for k in (4,5,6))>.03 or s[7]==1006)
        mov=mov+n-last if go else (mov if body else 0.); last=n
        if K: quit("remote")
        if mov>=secs: break
    else: print(name,"never moved long enough",flush=True); post("/api/stop",{}); time.sleep(2); continue
    v0=S[-1]; ts=time.monotonic(); ps=P[-1]; post("/api/stop",{}); ans=time.monotonic()-ts; time.sleep(12 if body else 4)
    aft=[q for q in S if q[0]>=ts-.4]; m=[0.]
    for i,q in enumerate(aft):
        if q[0]<ts: continue
        o=[z for z in aft[:i+1] if z[0]>q[0]-.25][0]
        if math.hypot(q[1],q[2])>.08 or abs(q[3])>.15 or max(abs(q[k]-o[k]) for k in (4,5,6))>.03: m.append(q[0]-ts)
    e=S[-1]; pe=P[-1]
    print("%-8s after %.0f s | at STOP %.2f m/s %.2f rad/s state %s | answered %.0f ms | moving until %.2f s | rolled %.0f cm %.0f deg | ends: height %.2f tilt %.0f/%.0f deg state %s %s"%(name,ts-t0,math.hypot(v0[1],v0[2]),abs(v0[3]),v0[7],1000*ans,max(m),100*math.hypot(pe[1]-ps[1],pe[2]-ps[2]),abs(math.degrees(math.remainder(pe[3]-ps[3],2*math.pi))),e[4],math.degrees(e[5]),math.degrees(e[6]),e[7],status()["state"]),flush=True)
post("/api/stop",{}); print("DONE",flush=True); os._exit(0)
