import urllib.request,base64
def one(p):
    r=urllib.request.urlopen("http://127.0.0.1:8080"+p,timeout=8); b=b""
    while len(b)<3000000:
        b+=r.read(4096); a=b.find(b"\xff\xd8"); e=b.find(b"\xff\xd9",a+2) if a>=0 else -1
        if e>0: return b[a:e+2]
for n,p in (("front","/front"),("both","/both")):
    try: print(n, base64.b64encode(one(p)).decode())
    except Exception as x: print(n,"ERR",x)
