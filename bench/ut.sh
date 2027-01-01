# unit tests in parallel, one process per test method; run in go2_brain. results in $O
O=${O:-${BENCH:-$HOME/projects/office_go2/work/bench}/ut_out}; rm -rf $O; mkdir -p $O; PY=$HOME/projects/office_go2/work/simenv/bin/python
export O PY OMP_NUM_THREADS=1
$PY - ${*:-$(ls tests | sed -n 's/^\(test_.*\)\.py$/\1/p')} <<'P' > $O/n
import sys,unittest
def walk(s):
    for t in s:
        if isinstance(t,unittest.TestSuite): yield from walk(t)
        else: yield t.id()
sys.path.insert(0,".")
for a in sys.argv[1:]:
    s=unittest.defaultTestLoader.loadTestsFromName("tests."+a)
    for i in walk(s): print(i)
P
sort -u $O/n | xargs -P 20 -I{} sh -c 'timeout 110 $PY -m unittest {} > "$O/{}.out" 2>&1'
echo "tests $(sort -u $O/n | wc -l), OK $(grep -lE '^OK' $O/*.out | wc -l)"; grep -LE '^OK' $O/*.out
