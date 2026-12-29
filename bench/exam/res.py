import sys,os; sys.path.insert(0,os.getcwd())
import sim_office
r=sim_office.play(int(sys.argv[1]),sys.argv[2]); print("RESULT",sys.argv[1],sys.argv[2],"ok" if r["ok"] else "FAILED",r["why"],r["secs"],"touched",r["collisions"])
