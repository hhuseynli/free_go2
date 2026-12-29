# is anything moving around him? read-only. usage: near.py [windows]
import sys,time,os,json
sys.path.insert(0,"/home/unitree/free_go2/go2_brain")
import numpy as np
from robot_io import *
import robot_io as R
N=int(sys.argv[1]) if len(sys.argv)>1 else 8
C=[];P=[]
def cloud(m):
    p=R.RobotIO._parse_xyz(m)
    if p is not None: C.append((time.monotonic(),p,m.header.frame_id))
def pose(m): P.append((m.pose.position.x,m.pose.position.y,m.pose.position.z,R.quat_to_yaw(m.pose.orientation)))
R.ChannelFactoryInitialize(0,"eth0")
a=R.ChannelSubscriber("rt/utlidar/cloud_deskewed",R.PointCloud2_); a.Init(cloud,1)
b=R.ChannelSubscriber("rt/utlidar/robot_pose",R.PoseStamped_); b.Init(pose,1)
t0=time.monotonic(); W=2.5; time.sleep(N*W+.5)
if not P or not C: print("NO DATA",len(P),len(C)); os._exit(1)
x,y,z,w=P[-1]; mv=max(np.hypot(p[0]-x,p[1]-y) for p in P); G=60; S=.15
H=np.zeros((N,G,G),int); ca,sa=np.cos(w),np.sin(w)
for t,p,f in C:
    k=int((t-C[0][0])/W)
    if k>=N: continue
    d=p-np.array([x,y,z],np.float32); u=ca*d[:,0]+sa*d[:,1]; v=-sa*d[:,0]+ca*d[:,1]
    ok=(d[:,2]>-.12)&(d[:,2]<1.3)&(np.hypot(u,v)>.35)
    i=((u[ok]/S)+G/2).astype(int); j=((v[ok]/S)+G/2).astype(int); g=(i>=0)&(i<G)&(j>=0)&(j<G)
    np.add.at(H[k],(i[g],j[g]),1)
occ=H>=4
def grow(m):
    q=m.copy()
    for a in (-1,0,1):
        for b in (-1,0,1): q|=np.roll(np.roll(m,a,-2),b,-1)
    return q
always=grow((occ.sum(0)>=max(2,N-3)))
out=[]
for k in range(N):
    m=occ[k]&~always&(grow(occ).sum(0)<=N//2)
    c=np.argwhere(m)
    if len(c)>=3: out.append((k,len(c),[round(float(q),1) for q in ((c+.5-G/2)*S).mean(0)]))
print("frames",len(C),"pose",round(x,2),round(y,2),round(w,2),"own movement %.3f m"%mv,"| things that come and go (window, cells, [m ahead, m left]):",out if len(out)>1 else "NONE")
