#!/bin/bash
# exam.sh <name>: full exam of a copy made by snap.sh; writes <name>.log and, at the end, <name>.done
W=~/projects/office_go2/work; cd $W/exams/$1/go2_brain || exit 1; rm -f $W/exams/$1.done
OMP_NUM_THREADS=1 $W/simenv/bin/python sim_exam.py --jobs ${2:-17} > $W/exams/$1.log 2>&1; echo "exit $?" > $W/exams/$1.done
