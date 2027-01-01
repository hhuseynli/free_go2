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
S=[];P=[];K=[];C=[]
import numpy as np
def cl(m):
    p=R.RobotIO._parse_xyz(m)
    if p is not None: C.append((time.monotonic(),p)); del C[:-30]
def st(m): S.append((time.monotonic(),m.velocity[0],m.velocity[1],m.yaw_speed,m.body_height,m.imu_state.rpy[0],m.imu_state.rpy[1],m.error_code))
def po(m): P.append((time.monotonic(),m.pose.position.x,m.pose.position.y,R.quat_to_yaw(m.pose.orientation)))
def rc(m):
    if max(abs(m.lx),abs(m.ly),abs(m.rx),abs(m.ry))>.15 or m.keys: K.append(1)
R.ChannelFactoryInitialize(0,"eth0"); subs=[]
for a,b,c in (("rt/lf/sportmodestate",R.SportModeState_,st),("rt/utlidar/robot_pose",R.PoseStamped_,po),("rt/wirelesscontroller",R.WirelessController_,rc),("rt/utlidar/cloud_deskewed",R.PointCloud2_,cl)):
    s=R.ChannelSubscriber(a,b); s.Init(c,1); subs.append(s)
threading.Thread(target=hear,daemon=True).start(); threading.Thread(target=guard,daemon=True).start()
time.sleep(1.5)
q=status(); print("before:",q["state"],"battery",q["battery"],"motors",q["motors"]["state"],q["motors"]["max"],"remote",q["remote"],"wandering",q["auto"],flush=True)
if not S or not P or q["auto"] or q["remote"] or q["motors"]["state"]!="ok": quit("not ready")
Z=[]
def pz(m): Z.append(m.pose.position.z)
q9=R.ChannelSubscriber("rt/utlidar/robot_pose",R.PoseStamped_); q9.Init(pz,1); time.sleep(.5)
def gap(side):
    """nearest point to the outline of his body (nose .35, tail .39, side .17), only on the side he drives to. m"""
    x,y,w=P[-1][1:]; d=np.concatenate([c[1] for c in C if time.monotonic()-c[0]<1.2])-np.array([x,y,Z[-1]],np.float32); c,s=math.cos(w),math.sin(w)
    u=c*d[:,0]+s*d[:,1]; v=-s*d[:,0]+c*d[:,1]; h=d[:,2]; m=(h>-.22)&(h<.25)
    dx=np.maximum(np.maximum(u-.35,-.39-u),0); dy=np.maximum(np.maximum(v-.17,-.17-v),0); g=np.hypot(dx,dy)
    k=m&(g>.015)&{"f":u>.3,"b":u<-.34,"l":v>.12,"r":v<-.12}[side]
    return float(np.sort(g[k])[4]) if k.sum()>8 else 9.
def drive(v,secs,far):
    p0=P[-1]; t0=time.monotonic(); near=9.; still=None; side="f" if v[0]>0 else "b" if v[0]<0 else "l" if v[1]>0 else "r"; top=0
    while time.monotonic()-t0<secs:
        post("/api/joy",dict(zip(("vx","vy","wz"),v))); s=S[-1]; sp=math.hypot(s[1],s[2]); top=max(top,sp)
        if K: quit("remote")
        if max(abs(s[5]),abs(s[6]))>.6: quit("he tips over")
        if v[2]==0: near=min(near,gap(side))
        mv=math.hypot(P[-1][1]-p0[1],P[-1][2]-p0[2])
        still=(still or time.monotonic()) if sp<.04 and time.monotonic()-t0>.8 else None
        if mv>far or still and time.monotonic()-still>1.: break
        time.sleep(.06)
    held=still is not None; post("/api/joy",{"vx":0,"vy":0,"wz":0}); time.sleep(.5)
    return mv,near,gap(side) if v[2]==0 else 9.,held,top
for a in sys.argv[1:]:      # turn seconds (+ left) : f b l r
    t,d=a.split(":"); t=float(t)
    if t: drive((0,0,math.copysign(1,t)),abs(t),9)
    mv,near,end,held,top=drive({"f":(1,0,0),"b":(-1,0,0),"l":(0,1,0),"r":(0,-1,0)}[d],9,2.2)
    print("%s heading %4.0f deg | walked %.2f m, top %.2f m/s | %s | closest %.2f m, at the end %.2f m"%(d,math.degrees(P[-1][3]),mv,top,"held by the guard" if held else "NOT held",near,end),flush=True)
    back={"f":(-.8,0,0),"b":(.8,0,0),"l":(0,-1,0),"r":(0,1,0)}[d]; drive(back,3.5,min(.8,max(.2,mv-.1)))
post("/api/stop",{}); print("DONE",flush=True); os._exit(0)
