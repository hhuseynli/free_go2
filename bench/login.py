import json,ssl,urllib.request,urllib.error
c=ssl._create_unverified_context(); U="https://%s:8443"%__import__("os").environ["NEO"]
def ask(p,d=None):
    r=urllib.request.Request(U+p,None if d is None else json.dumps(d).encode(),{"Content-Type":"application/json"})
    try: a=urllib.request.urlopen(r,timeout=6,context=c); return a.status,a.read()[:110]
    except urllib.error.HTTPError as e: return e.code,e.read()[:110]
    except Exception as e: return "ERR",repr(e)[:90]
for n,p,d in (("page","/",None),("status","/api/status?app=1",None),("map","/api/scene.json",None),("faces","/api/faces",None),("camera","/api/front.jpg",None),
 ("sound","/api/sound",{"name":"no_such_sound"}),("cars","/api/cars_x",{}),("no password","/api/login",{}),("wrong password","/api/login",{"password":"certainly-wrong-1"}),("forged cookie STOP","/api/stop",{})):
    print("%-18s"%n,*ask(p,d))
