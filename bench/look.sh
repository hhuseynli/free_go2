L=${TMPDIR:-/tmp}/look; mkdir -p $L
timeout 40 ssh -o BatchMode=yes -o ConnectTimeout=8 -o HostKeyAlias=${NEO:?his address} unitree@${NEO:?his address} 'python3 -' < ${BENCH:-$HOME/projects/office_go2/work/bench}/look.py | python3 -c "
import sys,base64
for l in sys.stdin:
    n,d=l.strip().split(' ',1)
    print(n,d) if d.startswith('ERR') else open('$L/'+n+'.jpg','wb').write(base64.b64decode(d))"
