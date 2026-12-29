# series.sh NAME FROM TO : get off, a small push aside, dock, recorded
cd ${BENCH:-$HOME/projects/office_go2/work/bench}
M=("" "tl:0,0,1:0.45:stop" "sr:0,-1,0:1.3:stop" "tr:0,0,-1:0.45:stop" "sl:0,1,0:1.3:stop")
for k in $(seq $2 $3); do
  echo "##### $1$k $(date +%T)"
  TMO=60 bash neo.sh docktest.py undock u 45 | grep -vE "card\]|Robot, not"
  for t in 1 2 3 4 5 6; do n=$(TMO=30 bash neo.sh near.py 4 | tail -1); echo "$n" | grep -q "NONE" && break; echo "something moves: $n"; sleep 10; done
  echo "$n" | grep -q NONE || { echo "AREA NOT CLEAR, series over"; exit 1; }
  m=${M[$((k%5))]}; [ -n "$m" ] && TMO=30 bash neo.sh stoptest.py $m | grep -E "stop|ENDED"
  TMO=240 bash neo.sh docktest.py dock $1$k 220 | tee out/s_$1$k.txt | grep -vE "card\]|Robot, not"
  grep -q "CHARGING" out/s_$1$k.txt || { echo "NOT CHARGING after $1$k"; F=$((F+1)); [ ${F:-0} -ge 3 ] && exit 1; }
done; echo SERIES DONE
