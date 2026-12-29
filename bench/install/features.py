import json,subprocess,urllib.request,os,sys
os.chdir(os.path.expanduser("~/free_go2/go2_brain"))
s=json.loads(urllib.request.urlopen("http://127.0.0.1:8080/api/status?app=1",timeout=5).read())["status"]
a=subprocess.run("pgrep -af '[w]ander.py' | head -1",shell=True,stdout=subprocess.PIPE).stdout.decode()
e=subprocess.run("pgrep -f '[e]ars.py'",shell=True,stdout=subprocess.PIPE).stdout.decode().strip()
c,l,au=s.get("card") or {},s.get("links") or {},s.get("audio") or {}
def f(ok,n,m=""): print("%-4s %s%s"%("ON" if ok else "OFF",n,": "+str(m) if m!="" else ""))
f(s["auto"],"wandering"); f(s["roam"],"daily life (switch in the app)"); f("--life" in a,"daily life available"); f("--greet" in a,"greeting"); f("--card-for-new" in a,"card for new people")
f("--moods" in a,"moods and habits"); f(s.get("demo_gestures"),"dance/demo gestures"); f("--faces" in a,"face recognition"); f(bool(e),"listening for his name"); f(l.get("stt"),"speech server")
f(au.get("ok"),"speaker","%s sounds %s"%(au.get("clips"),au.get("names"))); f(c.get("online"),"card dispenser"); f(l.get("internet"),"internet"); f(s.get("https"),"https"); f(bool(s.get("push_key")),"phone alerts, app closed")
f(s.get("guard"),"obstacle guard when driving"); f(s.get("cam_obs"),"depth camera for obstacles"); f(s.get("lidar"),"lidar"); f(s.get("cam"),"depth camera", str(s.get("cam"))[:80]); f(s.get("front"),"front camera",str(s.get("front"))[:60]); k=s.get("cars"); f(bool(k and k.get("on")),"cars here",str(k)[:160] if k else "not in this version")
print("battery",s["battery"],"charging",s["charging"],"motors",str(s.get("motors"))[:160]); print("alerts",[q["text"] for q in s["alerts"]][-5:])
