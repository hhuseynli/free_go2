# Neo: what is measured, and how

Rules: a pass is a **measured result on Neo**, not "command sent" and not a simulator run. Before and after stand side by side. No new features until all of this passes.
Times are the PC's. "Hand" = needs a person. State: OPEN not measured with this list, PART some of it, PASS, FAIL.

| # | Module | How it is measured | Pass mark | State |
|---|---|---|---|---|
| 1a | STOP while he moves | own script on Neo sends the command and reads his speed 20 times a second: joystick in all directions, wandering, going home, docking, gestures, party | 10 of 10: stands within 0.7 s, rolls at most 10 cm, does not move again for 3 s | PASS for joystick, wandering, going home, gestures: 17 of 17. Open: docking, party, his own ready moves (Hello, Heart, Stretch...) |
| 1b | Lost Wi-Fi | the joystick goes silent while he moves | 10 of 10: stands within 1.0 s (0.5 s of that is the waiting time) | PASS 10 of 10 |
| 2a | Obstacles | joystick towards a wall, a chair leg, a box; closest distance by LiDAR and tape | 20 of 20 without touching | PART 14 of 14, by LiDAR; backwards he does not see: tape |
| 2b | Lines on the map | line on the map, joystick across it from both sides | 10 of 10, body stays on his side | OPEN |
| 3a | Docking | charging current in the recording; place from the tag, seen while he lies | 9 of 10 at the first try, 10 of 10 in the end | PART 5 of 5 when the charger has room; 9 tries failed while it stood too close to the wall corner, see below |
| 3b | Place on the charger | same, plus the tape for the middle of the pad | mean within 2 cm of the middle, never more than 5 cm, charging every time | PART, 7 of 10 done: mean 0.1 cm, worst 3.0 cm, 7 of 7 charged |
| 3c | Leaving the charger | gets up, 1 m back, stands | 10 of 10 | PART 5 of 5 |
| 4a | Map keeps still | 5 min standing or playing in one place; the shift in the recording | under 0.10 m and 3 deg | OPEN |
| 4b | Way home | "Go charge" from another place in the room | 9 of 10 | OPEN |
| 4c | Being carried (hand) | put down elsewhere, "Go charge" | 5 of 5 find the charger | OPEN |
| 5a | Motor heat | temperature of all 12 motors through a whole test day | warning comes before 70 deg C, he lies down, goes on when cool | OPEN |
| 5b | Lying down, standing up | body height and tilt | 10 of 10 | PART 5 of 5 |
| 6 | Finding and greeting people (hand) | somebody walks up; sound heard through his microphone | 9 of 10 within 5 s, no greeting without a person in 30 min | OPEN |
| 7a | Cards (hand) | card really taken, his sensor says so | 10 of 10 | OPEN |
| 7b | Dispenser's Wi-Fi | one request a second for 30 min | 99 %, no gap over 5 s | FAIL 98.6 %, longest gap 15 s |
| 8a | Sounds | every sound played once and found in the microphone | all | OPEN |
| 8b | Voice commands | see the microphone session, last | 9 of 10 at the distance we then state | OPEN |
| 9 | Faces (hand) | known people walk up, and somebody unknown | 9 of 10 right, never a wrong name | OPEN |
| 10a | App | all buttons by script, connection for 60 min | no wrong answer, no break over 3 s | PART connection 30 min: no break from Neo's side; buttons open |
| 10b | Alerts, login, working hours | test alert, wrong password, end of the hours | every case right | OPEN |
| 11 | Games, party, tricks | one at a time, dispenser off, 0.8 m free | each ends by itself, STOP within 1 s | FAIL: the two built-in dances; the replacement waits for a passed exam. Until then: no Dance 1, Dance 2, party |

## 1. STOP

**2026-12-29, version 6.2, joystick, beside the charger.** He was really moving when STOP came:

| Move | Speed at STOP | Stands after | Rolled |
|---|---|---|---|
| back | 0.39 m/s | 0.17 s | 5 cm |
| forward | 0.34 m/s | 0.34 s | 3 cm |
| turn left | 1.16 rad/s | 0.24 s | 7 deg |
| turn right | 1.24 rad/s | 0.05 s | 2 deg |
| sidestep left | 0.12 m/s | 0.00 s | 1 cm |
| sidestep right | 0.19 m/s | 0.29 s | 2 cm |
| turn right | 1.14 rad/s | 0.43 s | 1 deg |
| back (from his own recorder) | 0.27 m/s | about 0.1 s | 1 cm |
| turn left | 1.08 rad/s | 0.21 s | 6 deg |
| sidestep right | 0.16 m/s | 0.06 s | 1 cm |

| turn right (third) | 1.18 rad/s | 0.11 s | 3 deg |
| sidestep left (second) | 0.11 m/s | 0.17 s | 1 cm |
| wandering | 0.25 m/s | 0.11 s | 1 cm |
| wandering | 0.27 m/s | 0.25 s | 0 cm |
| going home | 0.22 m/s | 0.16 s | 2 cm |
| gesture wiggle, twice, and bow | leaning | 0.26 to 0.30 s | 1 to 2 cm, straight again |

**Joystick goes silent (lost Wi-Fi), 10 of 10:** forward 0.53 and 0.65 s, back 0.59 and 0.65 s, sideways 0.45 and 0.49 s, turning 0.59, 0.84 and 0.59 s, curve 0.53 s until he stands. At most 25 cm further at 0.38 m/s, 37 deg in a turn.

**The Go2's own dances take no STOP.** From his logs: after STOP he went on for 7.8 s (17:23, 2026-12-28) and 11.0 s (23:27). Fix (29b6587): these two are not used any more, "Dance 1", "Dance 2" and the party
are made of our own body moves. On Neo from 13:56 to 14:43, 2026-12-29, then taken off again (exam); STOP during them not measured. His own Hello went on for 1.3 to 3.2 s after STOP at a party; Heart, Stretch, Happy and Paws together: to be measured.
**Found on the way:** after STOP in a gesture he was not told to stand straight again, only after a party. Fixed in the same commit.

## 3. He lies too far right on the charger

**Before, from 24 older recordings (2026-12-24 to 28), standing on the pad before he lies down:** 8.5 cm right of the tag's middle (spread 1.9), body turned 3.3 deg to the left. In 26 logged dockings he was right of his line every time (1 to 10 cm).
He starts the last 0.7 m about in the middle (0.8 cm), so most of it happens while he walks in.

**2026-12-29, 6.2, "Dock from here" after getting off:** 4 of 4 charged, 23 to 28 s after the start (the first one 89 s, from a bad angle, and the plug was loose). Where he LIES, from the tag, which he still sees then:

| Run | Standing: right of the tag | Lying: right of the tag | Lying: turned |
|---|---|---|---|
| a1 | 4.7 cm | 7.6 cm | -5.0 deg |
| a2 | 8.6 cm | 10.0 cm | -0.9 deg |
| a3 | 7.6 cm | 9.6 cm | -0.1 deg |

**What it is made of** (28 recorded walk-ins replayed): his target line is 4 cm right of the tag (`LINE_L`, once taken from the places that charged, which were all too far right: a circle);
he ends 2 cm right of that line and accepts it; he believes himself 2 cm further left than the tag says at the end. Lying down adds 1 to 3 cm. By LiDAR the pad's edges are about 25 cm left and 23 cm right of the tag, so the tag seems to be in its middle: tape needed.

**Then 9 tries in a row failed (13:39 to 13:44):** the charger had been moved: the corner of the wall was about 35 cm left of the tag before and about 25 cm after. Walking in he needs 24 cm on both sides, and stopped 20 cm short each time. The check was right.
The charger needs at least 35 cm from the middle of the tag to anything on the left and on the right.

## 2. Obstacles

**2026-12-29, 6.2, joystick at full speed (up to 0.64 m/s) towards walls and furniture, 14 directions, no "Cars here":** the guard held him 14 of 14 times, nothing touched. Closest distance by LiDAR: median 0.13 m, smallest 0.03 m, at an angle to a wall. Behind him he sees nothing, so one of the 14 (backwards) has no distance.

### 3b, fix in the making (not on Neo)

- The angle he measures from 1.1 m is corrected by 1.4 deg (`FAR_YAW`), and he steers harder back to his line while he walks in. 155 docking tests passed.
- 30 simulated dockings, the same seeds: before 5.1 cm too far right (spread 3.7), after 1.9 cm (spread 3.2); 30 of 30 charged both times, nothing touched.
- **The aim is now the middle of the tag** (`LINE_L` 4 cm -> 0). The owner sees him right of the pad too, and the pad's edges are even around the tag. Where he may lie down stays as it was, from real chargings (`CHARGE_L`).
  155 docking tests passed. The same 30 simulated dockings: 30 charged, nothing touched. The simulator still has the old 4 cm built in (`chg_c`), so the place itself can only be measured on Neo.
- He also slides to the right while lying down (1 to 6 cm). To be seen after the install whether that needs its own fix.

**b0, 2026-12-29 14:26, charger moved away from the corner, old steering, "Go charge" from 1.6 m away:** first try, 7.8 A after 44 s. Standing 4.3 cm, lying 10.4 cm right of the tag, turned -3.0 deg.

**Install order, a mistake:** 29b6587 (own dances, straightening after STOP) went on Neo at 13:56 after unit tests only. It touches what happens after STOP, so it needed the full exam first. He drove one trip home with it. The exam was started at 14:28 and he did not move until it was over.

**Full exam of the dance fix and the docking fix: NOT PASSED.** Five new situations failed: mission 6004700, restart_other 6004709 (finds a map of another office), goto 6004704, turns 6004717, guard 6004700. restart_other 9 of 10 and guard 14 of 15 are below 97 %.
Version 6.2 fails the same five in exactly the same way (each run twice on both versions), so the two fixes did not cause them. The rule counts all the same: the dance fix came off Neo again at 14:43. They are in `sim_cases.json` now.
The unit test `test_tricks_stroll` failed once in the exam and passed 5 of 5 on both versions afterwards: how often it misses by chance is still to be counted.

**Installed 14:43: 6.2 plus only the docking fix (84c4522).** Level 2: 155 docking tests passed, 30 of 30 simulated dockings charged, nothing touched, the known failure 6004248 fails as on 6.2. First try in the simulator 7 of 30, 6.2 gets 10 of 30: 9 more tries without charging, as the simulated pad charges best 4 cm to the right. Decided by the real pad.

## 7b and 10a. Connection, 30 minutes, one request a second from the PC (2026-12-29, 13:41 to 14:12)

| What | Answered | Gaps |
|---|---|---|
| dispenser, its status page | 98.6 % | 15, the longest 15 s; signal between -51 and -79 dBm, no restart |
| dispenser, ping | 94.7 % | |
| Neo's app over https | 99.5 % | one of 6 s (my own restart of his program); three of 3 s in which the router did not answer the PC either |
| router, ping | 99.6 % | |

So the dispenser's own Wi-Fi is weak, not Neo's and not the router's. Neo's app did not break off by itself in these 30 minutes; why it did for the owner is still open.
One copy over ssh ended with "message authentication code incorrect": a packet arrived damaged. Neo's Wi-Fi stick (MediaTek, driver mt76x2u) has checksums switched off in hardware, so the system does them; his counter showed 0 bad segments. Seen once: to be watched.

## 3b, after the fix (84c4522), 2026-12-29, 14:45 to 14:54

| Run | Tries | Standing: from the tag's middle, + = right | Lying | Lying: turned | Current (battery 85 to 87 %) |
|---|---|---|---|---|---|
| c1 | 1 | -0.2 cm | 0.0 cm | -6.4 deg | 2.9 A |
| c2 | 1 | 0.3 cm | -0.9 cm | 0.6 deg | 2.6 A |
| c3 | 1 | 1.4 cm | 2.6 cm | -0.1 deg | 2.8 A |
| c4 | 2, too close to the tag | -3.3 cm | -3.0 cm | 13.9 deg | 3.1 A |
| c5 | 1 | 2.1 cm | 1.1 cm | -4.7 deg | 3.4 A |
| c6 | 1 | -3.6 cm | 1.9 cm | -11.1 deg | 3.6 A |
| c7, second start at 15:12, from 43 cm beside the line | 1 | -1.2 cm | -0.7 cm | -3.3 deg | 6.0 A at 79 % |

Mean 0.1 cm (before 7.6 to 10.4 cm), worst 3.0 cm, 7 of 7 charged, 6 of 7 at the first try. The current is normal for this battery level: in the old place 86 to 87 % took as long (1.4 to 1.7 min).
Still weak: how far he walks in (33 to 42 cm before the tag, 40 wanted; once too far, as on 6.2 too), and he turns up to 14 deg while lying down.

**First start of c7: ended by the Go2, not by the docking.** 14:54:47, 1 m before the tag, walking slowly and level: all legs went soft (state 1001, battery current 3.9 -> 1.3 A), he sank down. No command from this program, no key of the remote seen, motors at most 42 deg C.
Looks like an emergency stop from outside. Cause open; the series was stopped. At 15:12 he stood up and docked normally.

**Does the charger slip?** (owner's hint.) It stands loose on foam mats and the tag is fixed to its frame, so he follows it when it moves. Distance from the tag to the wall corner on its left, both seen at the same moment, error about 2 to 3 cm:
a1 39, a2 34, a3 35, a4 27 cm; moved by the owner; b0 69, c1 66, c2 68, c3 68, c4 67, c5 67, c6 63 cm. So probably yes, towards the corner, a few cm at a time: the 10 cm of a1 to a4 can be his own work, not only the plugging in.
Aiming at the tag does not help against the pad moving away until the corner is in his way. That needs something against slipping under it.

## 2026-12-30: his own Wi-Fi network (second Go2, adapter MediaTek mt76x2u, kernel 5.10.104-tegra)

| Test | Result |
|---|---|
| Opens by itself without a known network | yes, 1 of 1 |
| Open and close without a phone | 4 of 4 opened, 3 of 3 closed |
| A phone joins | **FAIL 0 of 2**: the Jetson freezes in the same second (cable silent too), the watchdog (BCCPLEXWDT) restarts it |
| The same with disable_usb_sg=1 | the second of the two: no help |

Switched off, and wifi_setup.sh refuses it with this adapter.
