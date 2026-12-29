#!/bin/bash
# replay.sh <version> <list>: plays "seed kind" lines on that version
W=~/projects/office_go2/work; cd $W/exams/$1/go2_brain || exit 1; rm -f $W/exams/$1_replay.done
OMP_NUM_THREADS=1 xargs -P 13 -L1 sh -c "timeout 900 $W/simenv/bin/python $W/exams/res.py \$0 \$1 2>/dev/null | grep RESULT || echo RESULT \$0 \$1 TIMEOUT" < $2 > $W/exams/$1_replay.txt; echo ok > $W/exams/$1_replay.done
