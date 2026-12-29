# neo.sh <script> args...: runs ~/probe/test/<script> on Neo with my heartbeat on stdin; the connection going away stops him
S="-o BatchMode=yes -o ConnectTimeout=8 -o HostKeyAlias=${NEO:?his address} -o ServerAliveInterval=2 -o ServerAliveCountMax=2"
s=$1; shift
scp -q $S ${BENCH:-$HOME/projects/office_go2/work/bench}/$s unitree@${NEO:?his address}:probe/test/ || exit 1
F=$(mktemp); (while [ -e $F ]; do echo; sleep .5; done) | timeout ${TMO:-100} ssh $S unitree@${NEO:?his address} "export LD_LIBRARY_PATH=\$HOME/cyclonedds_ws/install/cyclonedds/lib; OMP_NUM_THREADS=1 python3 -u ~/probe/test/$s $*" 2>&1; r=$?; rm -f $F; exit $r
