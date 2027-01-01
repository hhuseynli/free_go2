# Neo in the showroom

**Cars:** Neo cannot protect cars yet. His LiDAR sees low bumpers, glass and dark paint badly. Until that is built and proven, he only runs in a
taped-off area without cars. What exists is a first version that looks for cars with the front camera ("Cars here" in the app, off by default, only tried in the
simulator and on pictures). It changes nothing in the sentence above. How it is measured first: "First test beside a real car", below.

## Before the first start (Jetson)

```bash
cd ~/free_go2 && git fetch && git checkout neo-next
cd go2_brain
pip3 install --user pywebpush          # alerts with the app closed (needs internet)
python3 faces.py --get-models          # known people (needs internet)
python3 check.py                       # what is ready, what is missing
sudo ./wifi_setup.sh                   # once, optional: lets the app change his Wi-Fi network. Read it first
```

Sounds: WAV files in `go2_brain/sounds/`. The start of the name decides when it is played: `bark hi happy no yes intro party yawn bye`, also
`curious idle sit card` and `hello_<name>`. Several of a kind (`hi_pat_1.wav`, `hi_2.wav`) are mixed, never the same twice in a row. `hi_morning_...` only from 5 to 11
o'clock, `hi_evening_...` from 18 to 24, by the time zone set with the working hours. `card_...`: said when a card is out and waits to be taken; silent without
the file. Greetings and card sentences: at most 3.2 s. A changed sound needs a new file name.
After `hi_pat_...` ("stroke me") he stands still 7 s longer before the card, so that people can come and do it (`PAT_S` in `greet.py`).

**Login:** the app needs one password. Open the app right after the first start and choose it: until then nothing works but STOP, and whoever comes first
chooses it. A phone stays logged in for half a year. STOP works without a login, also on the login page. Forgotten: `python3 login.py reset` on Neo, restart, choose a
new one. More -> Login: change it (all other phones are out then) or log out. On the plain `http` address the password can be read by somebody who listens in on
the Wi-Fi: better choose and type it on the `https` address (`/setup`).

He greets the same stranger once in 4 minutes (told apart by the colours of the clothes, in memory only), somebody new 15 s after the last greeting at the
earliest. A raised hand, waving or "come here" always counts.

Speech: the speech-to-text runs on the robot itself (`~/neptun/stt`, see README, Neo). With a microphone on the robot, its name goes into `showroom.env`:

```
MIC=plughw:2,0
```

## Test in this order, remote in hand. Do not go on if a step fails

| # | What | How | Good when |
|---|---|---|---|
| 1 | STOP | app, drive slowly with the joystick, press STOP while holding it | stops, stays stopped |
| 2 | Lost Wi-Fi | hold the joystick, switch the phone's Wi-Fi off | stops within about half a second |
| 3 | Lying down and sitting | app: Lie down, Stand up. Then `--life` for a few minutes | the dispenser stays level and firm |
| 4 | Docking, 3 times | "Go charge" | charging each time |
| 5 | Leaving the charger | `./run_showroom.sh --undock-soc <now + 2>` | gets up, backs out, walks on |
| 6 | Commands | type `stretch`, `hello`, `heart`, `come here` | does it; note "did not accept" |
| 7 | Meeting people | walk up to it; raise one hand | looks **up**, card, introduction |
| 8 | Party | app: Party (dance only with `--demo-gestures`) | ends by itself, STOP works in the middle |
| 9 | Speech | hold to talk (https), all three languages | right command most times |
| 10 | Faces | app: More, Faces, add 2 people who agreed in writing; a third stays unknown, appears under New faces and is forgotten 30 minutes later | no wrong names |
| 11 | Both cameras | app, phone upright, Camera; somebody stands 2 m in front | shoes to face in one picture |
| 12 | Carried away | wandering off, carry him 3 m, let him live, "Go charge" | finds the charger |
| 13 | Three hours with everything on | somebody stays near | no rescue, no collision |

## A new place (from 6.0)

- **New map:** clear the map and let him wander. He first walks about the whole place, room by room, then he strolls ("Getting to know the place" in the app). Doors open, one person with him.
  A doorway must leave about 5 cm on both sides of him, with "Cars here" on 30 cm.
- **Send him somewhere:** Map page, tap the floor, Go. STOP, the joystick, the remote or "Stop walking there" end it. He does not go to places that he cannot reach.
- **"Cars here" on:** he keeps 25 cm more distance from everything, except around the charger. The LiDAR sees the lower edge of a car, the doors and bumpers stick out over it, and
  the camera on his back cannot see things at its own height.

## First test beside a real car

Two people, one with the remote in hand all the time. An own old car or one with a soft cover, not one for sale. Taped area otherwise empty. Wandering off, Neo off the
charger. **He does not walk by himself in steps 1 to 4.** Write down every number. Stop at the first step that fails.

1. Neo stands 3 m from the side of the car and looks at it. App: More, "Cars here" on. Within 5 s it says "1 car", and the Map page shows it where it stands. If the
   line says that he cannot look for cars, the model or the camera is missing: stop here (`python3 check.py`).
2. Standing still, set down by hand: 3 m, 2 m, 1.5 m and 1 m from the side, the front, the back and one corner. Each time tap "Forget the cars", wait 10 s, and measure with a tape from his body to
   the nearest part of the car, bumper included. **Good when the car is there every time and the app never says more metres than the tape.** Do the same in front of a door only (no wheel in the picture, 1 m):
   on pictures this was missed most often.
3. No car in front of him, half a turn away: no new car on the map in 5 minutes. People, a desk and a poster of a car in front of him: write down what he takes for a car.
4. With the remote (not the app) walk him slowly once round the car, 1.5 m away, back to the start. The outline must stay on the car: again the tape against the number, on all
   four sides. The remote ignores all zones, so whoever drives keeps the distance.
5. Only if 1 to 4 were good every time: lay soft cushions against the car, no thicker than 25 cm. Drive him with the joystick of the app, slowly, towards the car, a thumb on STOP. He must stop by himself at least
   0.45 m from the car, long before the cushions. Ten times, from different sides.
6. Letting him walk by himself near a car comes after that, on another day, with the numbers of steps 1 to 5 looked at.

## Setting up the room

1. Put the charger against a wall, 2 m free in front of it. Tag at its place, no lamp shining on it.
2. `./run_showroom.sh --fresh-map`, dock once by hand ("Dock from here"), so it knows the charger.
3. Drive once round the room with the joystick, or let it explore.
4. **Glass, low cars, steps:** the LiDAR sees them badly. Drive up to each, about half a metre away, facing it, and press "Add a line" on the
   Map page. Then drive at it slowly and check that it stops. A strip of tape on glass at 20-40 cm height helps as well.
   Stairs and edges need a real barrier too: do not rely on a line alone.
5. Children and pets: somebody stays near.
6. At the entrance, a sign that a robot with cameras is walking here. Only people with written consent are stored by name.

## Every morning, 2 minutes

1. Dry floor, nothing new in his area, tape still there, no cars inside.
2. Dispenser on, cards in. Remote charged and in somebody's pocket.
3. App: battery above 80 %, no alert. Walk him 1 m with the joystick, press STOP: he stops at once.
4. Hand in front of the camera: the picture in the app moves.

## Every day

- Start: `./run_showroom.sh`, look at the app: it finds Neo, no "He cannot see", cards are there. Press "Let him live".
- Fill the cards. In the evening: "Go charge", then `./run_showroom.sh stop`.
- The remote is always within reach. STOP in the app needs Wi-Fi, the remote does not.

## When something is wrong

| What | Do |
|---|---|
| Alert "His legs are hot" | leave him lying until it goes away. If it keeps coming: walk less, have the motor checked |
| Stands still, "He cannot see" | `./run_showroom.sh stop`, start again |
| Cannot find the charger | nobody in front of it? Else drive it there, "Dock from here" |
| Does not know where it is | let it walk a few minutes. Else Clear map, dock once, draw the lines again |
| Looks down at people instead of up | `LOOK_UP` in `greet.py`: other sign |
| In a game he leans away from the raised hand | `POSES` in `play.py`: other sign of the first number |
| No game after the greeting | Events in the app say why ("No game: ..."). Off/on: More, Games with visitors |
| He does no tricks by himself | they are switched on in the app; Events say why one did not begin or ended ("Trick over: ..."). Room, distances and temperatures: the table `KINDS` in `tricks.py` |
| Alert "does not stand normally after a trick" | look at him, remote in hand. Stand up. All trick switches are off now; that trick has to be tried again |
| Too lazy, too busy | the tables at the top of `life.py` |
| One module makes trouble | start without its option (see `run_showroom.sh`), the rest goes on |
