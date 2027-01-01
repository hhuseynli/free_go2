# Measuring on Neo

The scripts behind `TESTLOG.md`. They are tools, not part of what runs on him. Before use: `export NEO=<his address>`; working folder `~/projects/office_go2/work` (`BENCH` for another place).

`conn.py` also wants `export DISP=<card dispenser> ROUTER=<router>`.

- `neo.sh <script> ...` copies a script to him and runs it with a heartbeat: no connection, no movement. `near.py` looks whether anybody is around first.
- `stoptest.py`, `stoprun.py`: STOP and lost Wi-Fi. `obst.py`: walls and furniture. `docktest.py`, `series.sh`: recorded dockings. `conn.py`: connection. `login.py`: what is open without a password.
- `an.py`: where he stands and lies on the charger. `gap.py`: has the charger slipped? `believe.py`, `front.py`, `block.py`: why a docking went the way it did.
- `simdock.sh`, `exam/`: simulator and exam. `ut.sh`: unit tests in parallel. `install/`: backup, copy, start, and which features are on.

They move the robot. Keep his area free of people and cars. Recordings stay out of git.
