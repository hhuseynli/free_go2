# Go2 EDU + RealSense visualisation

`realsense_viewer.py` runs on the Jetson and shows 4 panels in one window:

| RGB picture + distance measuring | Depth map (coloured) |
|---|---|
| **Local obstacle map** (from above) | **Global map** (with Go2 odometry) |

## Installation (Jetson)

```bash
sudo apt install python3-opencv python3-numpy
pip3 install pyrealsense2        # if there is no aarch64 wheel, build librealsense from source:
#   cmake .. -DBUILD_PYTHON_BINDINGS=true -DFORCE_RSUSB_BACKEND=true -DPYTHON_EXECUTABLE=$(which python3)
# For the global map (optional):
#   git clone https://github.com/unitreerobotics/unitree_sdk2_python && pip3 install -e unitree_sdk2_python
```

Check: `rs-enumerate-devices` should list the camera.

## Starting

```bash
# With a monitor connected to the Jetson:
python3 realsense_viewer.py

# Without a screen (over SSH) — open http://<jetson-ip>:8080 in a browser:
python3 realsense_viewer.py --no-gui --web

# Global map with Go2 odometry (the interface is the network card towards the robot):
python3 realsense_viewer.py --web --go2-iface eth0

# With IMU data from a D435i / D455:
python3 realsense_viewer.py --imu
```

## Calibrate the camera mount

For a correct map, set these to match the real mount:

- `--cam-height 0.30` — height of the camera above the floor (m)
- `--cam-pitch 0` — if the camera is tilted down, in degrees (e.g. `15`)
- `--cam-x 0.30` — how far the camera is ahead of the body centre (m)

To check: put the robot on an empty floor. Everything on the local map should be **green**.
If the floor shows up red, `--cam-height` or `--cam-pitch` is wrong.

Height range that counts as an obstacle: `--obs-min-h 0.08 --obs-max-h 0.80`.

## Keys

`q`/`ESC` quit · `s` snapshot (`snapshots/`) · `r` reset the global map · left click — distance of a point

## Wandering + camera + control (`go2_brain/wander.py`)

The robot wanders at random (avoiding obstacles with the Go2's own LiDAR) or follows the person who raises a hand
(RealSense camera); at the same time it can be driven from a phone/PC or with the remote. The panel is one page: the
camera on top (colour + depth, detected people), below it side by side the LiDAR radar (LiDAR red, camera obstacles
orange) and the LiDAR map, then the joystick. The picture streams only while the page is visible.

Wandering and following do not run at the same time (switching one on switches the other off).
Without a camera the program still works (LiDAR only, no following). Camera obstacle points are added to the LiDAR
(can be switched off in the panel, or with `--no-cam-obstacles`); to not open the camera at all: `--no-camera`.

```bash
cd ~/free_go2/go2_brain
./run_wander.sh            # start (wandering off) -> http://<jetson-ip>:8080 in a browser
./run_wander.sh --auto     # start wandering at once
./run_wander.sh --dry-run  # test: no motion command goes to the robot
./run_wander.sh stop       # stop
```

- Take over with the joystick / keyboard (W/S/A/D, Q/E); 3 s after releasing it wandering goes on.
- As soon as the remote is touched the program sends no commands and the remote has control; 3 s after releasing it wandering goes on.
- `Space` = STOP (wandering and following off), `G` = wandering on/off, `T` = following on/off.
- Two cameras (`sight.py`). The RealSense on the back looks about 45 deg up: faces, raised hands and distance of people within about
  2 m. The Go2's own front camera looks straight ahead: people from about 1 m to 5 m, children, and the names of furniture; it has no
  depth, so the LiDAR tells how far. The RealSense's IMU measures its angle; without an IMU give `--cam-up 45` (`run_showroom.sh` does;
  `CAM_UP=` in `showroom.env` changes it). `wander.log` says "Depth camera looks 45 deg up". `--no-front-camera`: the RealSense alone.
  Mounted like this the RealSense does not see low things on the floor: only the LiDAR does.
  Enrol faces with `faces.py` while wander.py is stopped, so that it can use the same camera that recognises them later.
- Following (RealSense only, within about 2 m to start): raise a hand for ~1 s -> the robot follows at 1.5 m; raise both hands for 1 s -> it lets go; without camera
  data for 0.5 s it stops. Its speed is the "Wander / follow" slider.
- Options: `--speed 0.3 --manual-speed 0.5 --resume-after 3 --no-pauses --need-panel`,
  camera: `--follow-dist 1.5 --model models/yolov8n-pose.engine --cam-height --cam-x 0.30` (`python3 wander.py --help`).
- Test without a robot (on a PC): `python3 wander.py --sim --auto` (`--sim-scene tight` - narrow room: 0.75 m door, 0.9 m corridor).
  The panel shows a map from above: the robot's path, places of jitter (purple) and of collisions (red).
- Wander planner (`nav.Wanderer`): every 100 ms ~65 arcs are checked 1.2 m+ ahead with the robot's rectangular body
  (corners too), it passes narrow places; the side for turning on the spot does not change until the robot has moved 0.4 m.
- Dead end: when the robot is told to go forward and does not move for 2 s (or has no room to turn) it backs up along its
  trail (the LiDAR does not see behind - obstacles there come from the memory of the last 15 s), turns where there is room
  and does not go towards the dead end for 20 s / 1 m. Test: `python3 wander.py --sim --auto --sim-scene deadend`.
- **gridnav.py (the main planner since 2026-12-15):** lasting map in 5 cm cells in the odometry frame (noise is filtered:
  a cell becomes an obstacle only with repeated points and is cleared when the LiDAR sees behind it; the floor plane is
  fitted robustly; false "ramp" points right below the LiDAR are dropped). Real shape of the Go2: body+head ±0.10 m,
  legs ±0.165 m, rear knees up to -0.39 m. Goal: a reachable, little visited place with room to turn around (≥0.45 m);
  the path keeps away from obstacles (Dijkstra) and DWA follows it. No goals in dead ends (narrow pockets without room to
  turn); reversing is only a last resort. The map is shown in the panel (/api/map.png), saved to `maps/last.npz` every
  30 s and used again at the next start if the place matches (`--fresh-map` - start anew). Without a pose the old nav.Wanderer runs.
- **Occupancy grid + path planning (`gridnav.py`, used when there is odometry - the LiDAR pose):**
  - Lasting map in 5 cm cells (odometry frame). A cell becomes an obstacle when several frames confirm it and is cleared
    only when the LiDAR sees behind it - edges do not flicker; obstacles behind the robot are remembered.
    Floor height from the lowest points of each 25 cm area; for the floor right below the LiDAR (the ray points
    steeply down, the error is large) the height limit is higher.
  - The body shape was measured (thigh 0.72, calf -1.52 rad): body+head ±0.10 m (-0.24..+0.33), front legs
    0..+0.28, rear legs -0.39..-0.11 (the rear knees stick out behind), width ±0.165. All checks use this shape.
  - Goal: a reachable, little visited cell with room to turn on the spot (≥0.45 m). The path (Dijkstra) tries to stay
    ~0.65 m away from obstacles - enters corners in a wide arc. No goals in narrow pockets (dead ends) -> it does not go in.
    Reversing carries a heavy penalty and is only a last resort.
  - The map is saved to `maps/last.npz` (every 30 s); when the program starts again and the robot is in the same place it
    goes on with it. If not (the robot was restarted), the old map is set aside and `mapfind.py` looks for the robot's
    place on it while it wanders. The panel has a "Map" card and a "Clear map" button. `--fresh-map` - do not load the old one.
  - Simulation test: `python3 wander.py --sim --auto --sim-scene deadend` (it does not enter the dead ends).
- The Go2's built-in obstacle avoidance (ObstaclesAvoid) is switched OFF while wander.py runs (it blocks forward and
  backward motion at ~0.3 m, so the robot could not get out of a dead end); it is put back as it was when the program stops.
  To leave it on: `./run_wander.sh --keep-builtin-avoid`.

## Neo: voice commands and the charging cycle

- `./run_ears.sh` listens on a microphone (`--mic`, `python3 ears.py --list`) with the GigaAM speech-to-text of the
  neptun-voice-assistant project, on the robot itself, no cloud. Every sentence is heard as any language, Azerbaijani, Russian and
  English, and matched by sound across the alphabets, so mixed sentences work ("Neo, иди сюда, gəl"). The voice is not a safety stop:
  a short "stop" is missed now and then. Keep the remote at hand.
  Speech-to-text on the Jetson: `voice/deploy/install_stt_robot.sh` in that project puts it in `~/neptun/stt`.
- Other programs can send words too: `POST /api/voice {"text": "Neo, stretch", "bearing": 0.5}` (`bearing` is optional: rad,
  + = left of the nose, from a microphone array). The panel has a text box for trying it without a microphone.
- Commands (English, Russian, Azerbaijani; list in `neo.py`): stop, come here, stretch, hello, sit, stand up, dance, heart, walk, go home,
  give a card, speak, follow me. "Neo" alone: it stands still and listens for 8 s. "Stop" works without the name. "Neo Motors" is not a call.
- Answers are sounds from `sounds/`, chosen by the start of the file name: `yes*`, `no*`, `happy*`, `bye*`, `bark*` (any `bark*` stands in for a missing one).
- Come here: looks around for a person, walks up to about 1.4 m, goes round furniture on the map, stays 10 s.
- Charged to 90% (`--undock-soc`): it stands up, backs off the pad and goes on wandering, if wandering was on before. STOP, Sit and "Wander OFF" cancel that.
- The LiDAR is off while charging and comes back on at 85%; the map is kept meanwhile. To leave it on: `--lidar-on-charging`.
- Below 25% it tries the way home again (with growing pauses) after a trip was interrupted, for example by the remote.

## Meeting people (`--greet`, off by default)

- While wandering: somebody within 2.5 m in front for 0.8 s -> it stops, turns to them, looks up (body pitch), makes a sound and wiggles. Then 60 s pause.
- One raised hand (up to 4 m, 0.7 s) -> the same with a card. Happy only if the card was taken; "no" sound if the dispenser is empty or blocked.
- Sounds: `hi*`, `happy*`, `no*` in `sounds/`. The remote, joystick, STOP and "Neo" end a meeting at once.

## Moods, idle habits, party mode

- `--moods`: sleepy (battery at 35% or less: slower), excited (1 min after a card was taken: faster), curious (30 s after meeting somebody).
  Sounds named `<kind>_<mood>*` are preferred, e.g. `hi_sleepy1.wav`, else any `<kind>*`.
- `--idle-habits`: every 45-100 s, when nobody was seen for 8 s and there is 0.8 m of room: look around, tilt the head, stretch or sit.
- Party button / "Neo, party": hello, side to side, up and down, cross step, both at once, heart (on the beat of our tune); the dance too with `--demo-gestures`. Music: `party*.wav` in `sounds/`.
  A move the firmware does not know is skipped. STOP, joystick and remote end it.

## New and known people

| Who | Without a raised hand | With one raised hand |
|---|---|---|
| New, or the face is not clear | sound, wiggle; with `--card-for-new` a card and the introduction | card and the introduction |
| Known (`--faces`) | "Salam, <as written in the app>!", else the usual sound; no card | the same, no card |

- As soon as somebody is stored, he first looks who it is, silent for 2 s at most after turning to the person, and then greets. Both cameras count.
- "Salam, ...!" is spoken once by the speech program in `~/neo_tts` (`hello.py`) and kept in `go2_brain/faces/hello/`, not in git. Without it: the usual greeting.
  The text is used exactly as written in the app. The names of these sounds are numbers, and the app's status does not list them.
- The introduction is `intro*.wav` in `sounds/` (about 15 s, at most 25 s). It plays after the card was taken.
- Nobody gets two cards: strangers are told apart by the colours they wear, for 20 minutes, in memory only.
- New faces: whoever he meets and does not know appears in the app under More, Faces, "New faces", with up to 3 small pictures. Somebody can give the face a name there (only with
  consent in writing), or press Forget. Until then it is in memory only, never in a file, a log, the status or a push message, and forgotten 30 minutes after he last saw it, at the
  end of the working hours and at a restart; at most 12. Everybody who opens the page sees these pictures. Limits: top of `faces.py`.
- The same new face in other light is joined by itself (`JOIN`), also later, when new pictures lie between two of them. Shown twice all the same? Open one of them,
  "Same person as another new face". Two people joined by mistake can only be forgotten.
- Who is it: 3 pictures of one person are enough at once. "New" needs 5 pictures without a match; after one match he looks on for up to 3 s, and then all pictures together decide
  (`TOGETHER`, `TWO`). Pictures taken while he turns can show somebody he knows, never somebody new. The log has one line for each look, without names: pictures of each camera,
  pixels between the eyes, sharpness, likeness, votes. Eyes under 25 px or sharpness under 40: the camera or the distance. Both good and the likeness under 0.46: too few photos.
- Photos: best are 3 to 5 of each person, from the front, from different days and in different light, plus "Let him look at ..." on that person's page: 12 pictures from his own cameras, from below as he
  sees people. If they do not resemble the photos, he asks before he keeps them. The page says who has fewer than 3 clearly different sets; one photo and its mirror are one.
- Of several uploaded photos the good ones are kept; the app says for each other one what is wrong with it.
- He gets better at people he knows: when he is sure (0.60, and 0.20 above the second best), at most 2 new sets of numbers per meeting are kept, 8 in all, apart from those given at
  the start (`learned` in `people.json`). They count only for a face that resembles the ones given at the start. Older versions of the program ignore them.
- A new face is somebody he knows: open it, "This is somebody he knows", choose the person. Up to 2 sets of it are kept like learned ones, so they too count only for a face that
  resembles the ones given at the start; a face that does not (below `OTHER`), or that is more like somebody else, is refused. Its pictures are kept (`joined`) only if that person agreed to
  photos, and only in places the own photos leave free. The wrong person? "Forget what he learned" in that person's form removes all learned and joined sets and pictures.
- Why he learns nothing: a line at the end of the page Faces, and at most once an hour one in the log, without names: how many pictures were not sharp enough (`SHARP`, only those
  with nothing else wrong), nothing new, not sure enough. Counted since the last start.
- After a greeting he stands still up to 8 s while somebody is within 1.5 m, so that people can stroke him (`PET_S` in `greet.py`).
- Faces: YOLO (the pose model that finds people) finds eyes and nose, SFace says who it is; works with the Jetson's OpenCV 4.1. On public pictures (LFW)
  as exact as OpenCV's own face finder: 99.4 %. `faces.py --get-models`, then `--enroll NAME --consent`. Only with written consent. Stored in `go2_brain/faces/` on the Jetson, not in git.

## People and robots (`robots.py`)

YOLO takes humanoid robots and shop dummies for people. `robots.py` tells them apart. A robot gets no greeting, no card and no question
about its face, and the app shows it as a robot. For following, coming, docking and obstacles it counts as a person, as before.

- Every picture: how sure YOLO is of eyes and nose, skin colour of head and hands (17 numbers).
- While it is not decided, about 3 times a second: what SFace makes of the face (its 128 numbers are used once and forgotten; nothing is saved).
- Several looks at the same place count together. Not decided yet: no new greeting. No SFace model: only a clear robot is a robot.
- A raised hand (0.65 s), a wave or calling "Neo" always counts as a person, for 90 s. From where he was called is not known: everybody not decided yet counts,
  and if he sees nobody but "robots", the nearest one. The "hold to talk" button in the app does not count.
- A robot that he does not see any more is forgotten after 2 minutes. No robot gets the paw, a wave back or a game either.

Both parts are logistic regressions; `robots.json` holds their weights. Learned from pictures with these licences: COCO val2017 (CC BY, CC BY-SA,
no known restrictions, US government), Open Images V7 classes Robot and Mannequin (CC BY 2.0), Wikimedia Commons and Openverse/Flickr (CC, public domain).
No picture from the office was used. Result per picture, 8-fold cross-validation, pictures not seen while learning:

| | figures | taken for a person | taken for a robot | open |
|---|---|---|---|---|
| people, face visible | 661 | 90.6 % | 6.7 % | 2.7 % |
| robots, face visible | 140 | 3.6 % | 92.1 % | 4.3 % |
| dummies, face visible | 133 | 0.8 % | 97.0 % | 2.3 % |
| dummies, wax and dolls with a lifelike face | 185 | 16.8 % | 74.1 % | 9.2 % |
| people, no face visible | 561 | 67 % | 5.3 % | 28 % |
| robots, no face visible | 96 | 8.3 % | 50 % | 42 % |
| dummies, no face visible | 183 | 3.8 % | 61.7 % | 34 % |

Claude labelled the pictures from contact sheets, so a few labels may be wrong. Still to be confirmed on Neo with the robots of the office, above all the ones in clothes.

## What stays on the map (`memory.py`)

Tables, chairs, sofas, plants, screens, bags and fridges stay in the app's map while he looks elsewhere, and after a restart if the map itself was found again
(`maps/things.json`, 60 things at most). One goes when he saw its place clearly and empty 5 times. People and robots are never stored. The planner does not use it.
Without an object model (`models/objects.engine`) only tables and chairs on four thin legs get a name, from the LiDAR.
"Clear map" clears the things too; `--fresh-map` puts the old ones into the archive.

## Speaking to Neo

- In the app: More, Faces: add somebody (only with written consent, wandering off), from 1 to 6 photos or standing in front of him; how he greets them, note, more photos, remove.
  The phone makes the photos small before it sends them; the robot keeps numbers of the face and, if the person agreed to that too, 3 small photos (about 5 kB each), never the pictures sent.
  All of it stays in `faces/people.json` on the Jetson; the app gets names, greetings, notes and the small photos. There is no login: whoever is on the Wi-Fi can see and change the list.
- Camera in the app: phone upright = both cameras as one tall picture, shoes to face (`both.py`, `/both`); sideways = the wide front camera.
  The angle between the cameras is fixed in `both.py`: fit it again if the upper camera is moved.
- Hold to talk in the app (needs HTTPS): the phone sends the recording to `/api/talk`; the name "Neo" is not needed there.
- A microphone on the robot: `./run_ears.sh --mic plughw:2,0`. Here the name is needed. It does not listen while Neo itself makes a sound.
- Both use the same speech-to-text on the robot (see above), so they work without internet.

## Without network, and alerts

| Gone | Goes on | Does not work |
|---|---|---|
| Internet | everything on the robot, the app and cards over the local Wi-Fi | push messages wait, after 15 minutes they are dropped |
| Wi-Fi | wandering, charging, greeting, faces, sounds, the remote | cards ("no" sound), app, speech. **STOP in the app cannot reach the robot: keep the remote near** |
| Speech-to-text | everything else | speech |

- Alerts in the app: fell over, battery under 15%, cannot reach or leave the charger, no LiDAR, dispenser empty, jammed or offline, program error.
- On phones with the app closed: `pip3 install --user pywebpush` on the Jetson and the app over HTTPS.
- Neo cannot report that it is offline itself; an open app shows "Disconnected".

## Living like a dog (`--life`)

- Instead of exploring all the time: a stroll to a place it knows (it likes places where it met people), standing and looking around, sitting,
  a nap of 1-3 minutes. Sleepy: more naps; excited: more strolls. In a new room it explores about 10 m first.
- It naps only beside a wall or furniture (0.5-0.95 m), not in the middle, and not while people are near.
- It gets up for somebody close, a raised hand, "Neo", a voice command (then does it), or when it has to charge. STOP: it stays down.
- Sounds: `yawn*`, `sit*`, `idle*`, `curious*`. The rhythm is in the table at the top of `life.py`.

## The phone app

- Open `http://<jetson-ip>:8080` on the phone, then "Add to home screen". The old panel is at `/classic`.
- Home (what he does, his battery in the O), Talk, Give card, Map, More, and full-screen driving behind GO: two joysticks, four pictures (tap the small one to swap), STOP always in reach.
- **Around him** (Map and driving): one 3D scene instead of sensor pictures. `scene.py` puts the sensors together: walls and furniture from the LiDAR map, four thin posts in a
  rectangle = legs of a chair or table, people from the depth camera (the LiDAR keeps their place when he turns away), names from an object model. For the picture only: nothing here
  moves the robot, and the planner does not read it. Drag turns, two fingers zoom, the button at the top right shows the whole room. The LiDAR and depth pictures are still at `/classic`.
- Neo in the app is Unitree's own Go2 model (`phone/go2.bin`, BSD-3) moved by his real joint angles (`rt/lf/lowstate`). 3D engine: three.js, served by the robot, no internet needed.
- **Names for things** (optional): YOLO26m, 640 x 384, `spotter.py`. `./get_objects.sh pc` on a PC downloads it from Ultralytics' release page and prepares it, then copy the files it
  names to `models/` on the Jetson and run `./get_objects.sh` there: it builds `models/objects.engine`, checks that it finds the same as on the PC and says how long a look takes.
  It looks once a second while somebody has the app open, else every 5 s. Missing or broken file: shapes without names, nothing else changes; the log says so.
  A name shows after 3 sure looks (2 when very sure). Furniture that the edge of the picture cuts off gives no new name and changes none. People and robots are left to the pose model and `robots.py`.
  YOLO26 is AGPL-3.0: check that before selling this.
- **"Cars here"** (More, off by default): a first version, not measured beside a real car. **He does not protect cars: he only runs in an area without cars.** With it on, `cars.py` turns the
  boxes of the same model, the LiDAR and the depth camera into closed outlines with a margin (0.45 m, more the longer he has walked without seeing the car, 0.3 m more when not sure). They go into the map as occupied
  floor (`GridMap.zones`), so planner, `check_cmd()` and docking avoid them; `Cars.guard()` checks every command once more. He walks at most 0.3 m/s, never by himself without a working
  camera and model, and leaves the charger only when somebody has looked behind him. Kept in `maps/cars.json`. Simulator: `sim_office.py run --kind cars`, exam group `cars` (one touch of a car fails the exam).
- STOP repeats until the robot confirms it. Without an answer it says so: then use the remote.
- **HTTPS** (hold to talk, push messages, full install on Android): `--tls-cert fullchain.pem --tls-key privkey.pem`, then `https://<name>:8443`.
  With Tailscale: `tailscale cert <machine>.<tailnet>.ts.net` makes both files. Keep them outside this folder.
  Without a name of your own: `./make_cert.sh` on the Jetson (phones warn once), then `https://<IP>:8443`.
- **After a reboot**: `./start_at_boot.sh on` starts everything by itself, standing still, wandering off. `off` ends that.
- There is no login: whoever is on the Wi-Fi can drive. Keep the robot off the guest network.
- His own network: in no Wi-Fi for a minute, he opens `NEO-ROBOT` (always the same name, password and address). Join it with a phone, open http://10.42.0.1:8080 and
  choose a network under Wi-Fi. He looks for networks he knows every 3 minutes, but not while a phone is in it. A service of its own (`neo-hotspot`), so it works without
  Neo's program. `sudo ./wifi_setup.sh` sets it up and asks for the password; `sudo ./wifi_setup.sh hotspot` changes it. Not in his own network: internet, card dispenser.
  **Off with the present adapter** (MediaTek mt76x2u): the Jetson freezes when a phone joins (measured twice, 2026-12-30). The setup refuses it there.
- Instead, `sudo ./wifi_setup.sh phone`: he knows `NEO-SETUP`. Open a hotspot with this name and password on a phone; he joins it when no other network he knows is there.
  Then open `http://ubuntu.local:8080` on that phone and choose a network under Wi-Fi.
- Wi-Fi page (More, Wi-Fi): networks of Neo and of the card dispenser. Looking works at once; changing Neo's network needs `sudo ./wifi_setup.sh` once on the robot
  (undo: `sudo ./wifi_setup.sh undo`). It gives his user four fixed commands of a small root helper (`wifi_helper.py`), for wlan0 only. A new network gets 25 s to work, else he
  goes back by himself, also when `wander.py` died. His address changes with the network: the app shows where to find him, and phones with alerts are told.
  The https certificate and the app icon belong to the old address: run `./make_cert.sh` again and do `/setup` on the phone again.
