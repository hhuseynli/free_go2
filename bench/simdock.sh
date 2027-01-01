# simdock.sh <go2_brain folder> <first seed> <n> <kind> <out>: n simulated runs, one line each
cd $1; seq $2 $(($2+$3-1)) | OMP_NUM_THREADS=1 xargs -P ${P:-9} -I{} $HOME/projects/office_go2/work/simenv/bin/python -c "
import sys,json,sim_office
d=sim_office._job((int(sys.argv[1]),sys.argv[2])); print(json.dumps({k:d.get(k) for k in ('seed','kind','ok','why','secs','collisions','end','recover')}))" {} $4 > $5 2>/dev/null
python3 - $5 <<'P'
import json,sys,statistics as s
R=[json.loads(l) for l in open(sys.argv[1]) if l.startswith("{")]; e=[100*r["end"][1] for r in R if r["ok"]]
print(sys.argv[1].split("/")[-1],"runs",len(R),"charged",sum(r["ok"] for r in R),"first try",sum(r["ok"] and not r["recover"] for r in R),"touches",sum(r["collisions"] for r in R),"| left of the pad line %.1f +- %.1f cm (%.1f to %.1f)"%(s.mean(e),s.pstdev(e),min(e),max(e)),"| median %.0f s"%s.median(r["secs"] for r in R),"| failed",[r["seed"] for r in R if not r["ok"]])
P
