"""Exit 0 only when he lies still, STOPPED, with wandering, daily life and the remote off. Read-only.
Reads past a part of the black box cut off by a power loss (the next start can append to the same file)."""
import zlib,json,time,os,glob,sys,urllib.request
p=max(glob.glob(os.path.expanduser("~/free_go2/go2_brain/logs/run_*.gz")),key=os.path.getmtime)
d=open(p,"rb").read(); L=[]; i=d.find(b"\x1f\x8b\x08")
while i>=0:
    o=zlib.decompressobj(31); t=[]; ok=True
    try:
        for k in range(i,len(d),64):
            t.append(o.decompress(d[k:k+64]))
            if o.eof: break
    except zlib.error: ok=False
    for l in b"".join(t).split(b"\n")[-3000:]:
        try: q=json.loads(l)
        except ValueError: continue
        if isinstance(q,dict) and "high" in q: L.append(q)
    i=d.find(b"\x1f\x8b\x08",i+3 if not (ok and o.eof) else k+64-len(o.unused_data))
s=json.loads(urllib.request.urlopen("http://127.0.0.1:8080/api/status?app=1",timeout=4).read())["status"]
L=L[-40:]; age=time.time()-L[-1]["t"] if L else 1e9
low=len(L)==40 and all(q["high"] is not None and q["high"]<.12 and max(map(abs,q["vel"]))<.05 for q in L)
print("before:",s["state"],"auto",s["auto"],"roam",s["roam"],"remote",s["remote"],"height",L and L[-1]["high"],"age %.0f s"%age,"charging",s["charging"],"battery",s["battery"])
sys.exit(0 if -5<age<60 and low and not (s["auto"] or s["roam"] or s["remote"]) and s["state"]=="STOPPED" else 1)
