#!/usr/bin/env python3
"""
Go2 Wander + Camera + Control
============================
The robot walks around by itself in random directions (avoiding obstacles with a LiDAR map) or
follows a person who raises a hand (Intel RealSense camera); you can take over at any time:

  1. Web panel (phone/laptop browser, http://<jetson-ip>:8080), two parts:
       - "Wander": radar, LiDAR map
       - "Camera": colour + depth picture, detected people, state of the following
       - virtual joysticks (touch screen) or keyboard: W/S forward-back, A/D sideways, Q/E turn
       - when the joystick is released the robot stops, and --resume-after seconds later it goes on wandering/following
       - Wander ON/OFF, Follow ON/OFF, STOP, speed, "Stand up / Sit / Hello" commands
  2. Unitree remote: as soon as a stick/button is touched the program STOPS sending commands, the remote has full control.
     Wandering goes on --resume-after seconds after the remote is released.

Safety:
  - wander commands go through nav.safety_filter (not closer than 0.25 m to an obstacle, slower from 1 m on)
  - with "guard" on, manual driving is not allowed to run into an obstacle ahead either (can be switched off in the panel)
  - no joystick signal for 0.5 s (network lost) -> the manual command is cleared, the robot stops
  - without LiDAR data wandering stops
  - --need-panel: wandering also stops when the web panel is closed (3 s)
  - while following, the robot stops when there is no camera data for 0.5 s
  - camera obstacle points are added to the LiDAR (emergency stop for close obstacles); --no-cam-obstacles switches that off
  - --dry-run: everything works, but NO motion command is sent to the robot

Start (Jetson):          ./run_wander.sh            (or: python3 wander.py --iface eth0)
Without a robot (PC):    python3 wander.py --sim --auto   ->  http://localhost:8080
"""
import os

# The librealsense OpenMP threads spin for nothing (~400% CPU on the Orin Nano). One thread is enough.
# Must be set BEFORE numpy/cv2/pyrealsense2 are imported.
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import collections
import json
import copy
import io
import math
import random
import signal
import socket
import sys
import threading
import time
import wave
from urllib.parse import parse_qs
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

import alerts
import dock40
import blackbox
import both
import faults
import heat
import homing
import life
import figures
import login
import memory
import mapfind
import measure
import moods
import dock_space
import ears
import gestures
import greet
import hello
import neo
import play
import robots
import tricks
import undock
import work
import cars
import walls
import wifi

from nav import ROBOT_HALF_LEN, ROBOT_HALF_W, Follower, Obstacles, Wanderer, dock_filter, safety_filter, speed_factor
from scene import Scene
from sight import FRONT_H
from gridnav import FP_OUTLINE, FP_PTS, HALF_W, GridMap, GridWanderer, MapLock, check_cmd

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, "maps")
MAP_FILE = os.path.join(MAP_DIR, "last.npz")
MAP_SAVE_SEC = 30.0
PAW_CLEAR, PAW_ROOM = 0.6, 0.45      # m free ahead of him and around his middle to lift a paw
DEAF_S = 6.0                 # s told to walk and not budging: a stop, then again. Short stalls are normal, the real ones took 16 to 80 s
ASIDE = "aside.npz", "aside_dock.json"        # the last map that did not fit after a restart, and its charger

JOY_LATE = 0.6         # s: a joystick command that was under way longer than this is not obeyed (internet: it may come after the finger let go)
JOY_TIMEOUT = 0.5      # s: without a signal from the web joystick for this long the manual command is cleared
PANEL_TIMEOUT = 3.0    # s: for --need-panel
CAM_STALE = 0.5        # s: camera results older than this are not used (following stops)
CARD_GONE_S = 8.0        # s: the dispenser does not answer for this long: greet without a card
LYING_MODES = (5, 6, 7)  # SportModeState.mode: 5 lieDown, 6 jointLock, 7 damping -> the robot is on the floor

# name -> (name in the panel, seconds without motion commands, does it switch wandering off)
ACTIONS = {
    "stand": ("Stand up", 4.0, False),
    "sit": ("Sit", 3.0, True),
    "hello": ("Hello", 5.0, False),
    "stretch": ("Stretch", 6.0, False),
    "heart": ("Heart", 8.0, False),
    "dance": ("Dance", 25.0, False),
    "dance2": ("Dance 2", 40.0, False),        # others measured 37 s on theirs, 17 for the first one; not measured on ours
    "content": ("Happy", 8.0, False),
    "scrape": ("Paws together", 10.0, False),
}
TRICKS = ("hello", "stretch", "heart", "dance", "dance2", "content", "scrape")       # the body leaves its normal pose
ROOMY = ("dance", "dance2", "content", "scrape")      # ready moves of the Go2 of which nobody has measured how far he goes: moods.READY_ROOM
DANCE_ROOM = 0.8       # m, robot centre to the nearest obstacle
WALK_READY, READY_MOVE = 100, 1006    # state (error_code) after every stop and walk: here the Go2 says yes to a body pose and does not move / a dance, Hello...
POISE_S, POISE_AGAIN = 3.0, 0.4       # He leans in 1013, the balancing stand, and 1091, a pose. Right after a stop he does not take the request for it (2026-12-26:
                                      # ten gestures, the first one lost every time, the second one taken within 0.1 s): so it is sent until his state changes. s
HALT_S = 20.0                         # a dance takes no stop: it went on for 14 s after STOP (2026-12-26). So long it is asked again
FACE_LOOKS = 3         # clear pictures of a face while he stands still: so many must there be before he greets, also when he does not know whose it is
CARS_NO = "Not with cars around: he can wander off or fall while he does it"
TRICKING = "He is doing a trick. Press STOP first"
SITTING = "He is sitting. Stand him up first"
CROSS_ROOM, CROSS_AWAY = 0.6, 0.35      # m: the cross step ends when something is this close, or when he has wandered this far off
UNDOCK_SOC = 90        # %, then it leaves the charger and goes on wandering
VOICE = {              # command -> (request path, body)
    "stop": ("/api/stop", {}), "walk": ("/api/auto", {"on": True}), "charge": ("/api/home", {"on": True}),
    "undock": ("/api/undock", {}),
    "card": ("/api/card", {}), "party": ("/api/party", {"on": True}), "follow": ("/api/track", {"on": True}), "play": ("/api/play", {"now": True}),
    **{k: ("/api/action", {"name": k}) for k in ("stretch", "hello", "sit", "stand", "heart", "dance")},
}


def clip(v, lo, hi):
    return max(lo, min(hi, v))


def manual_filter(cmd, obs):
    """Soft guard for manual driving: slows down towards obstacles on the sides it can see.
    Motion to the side the LiDAR does not see (behind) is not blocked - the operator can see it."""
    vx, vy, wz = cmd
    notes = []
    if not obs.has_lidar:
        return cmd, ["no LiDAR - the guard does not work"]

    def lim(v, ang, need_seen):
        if v == 0.0 or (need_seen and not obs.seen(ang)):
            return v
        c = obs.clear(ang)
        k = speed_factor(c, v)
        if k < 1.0:
            notes.append("obstacle {:.2f} m".format(c))
        return v * k

    vx = lim(vx, 0.0, False) if vx > 0 else lim(vx, math.pi, True)
    vy = lim(vy, math.pi / 2, True) if vy > 0 else lim(vy, -math.pi / 2, True)
    return (vx, vy, wz), notes


class Controller:
    https = 0                              # port of the encrypted address, 0 = none (serve())

    def __init__(self, args, robot):
        self.args = args
        self.robot = robot
        self.lock = threading.Lock()      # shared state
        self.cmd_lock = threading.Lock()  # order of commands to the robot (Move / StopMove / actions)
        self.gen = 0                      # grows on STOP/action -> an old Move is not sent

        self.auto = args.auto
        self.track = False                # following the person who raises a hand (camera)
        self.cam_obs = not getattr(args, "no_cam_obstacles", False)
        self.auto_speed = args.speed
        self.manual_speed = args.manual_speed
        self.guard = True
        self.joy = (0.0, 0.0, 0.0)
        self.joy_t = 0.0
        self.shots = {w: Shots(lambda w=w: self.both_frames(w)) for w in (False, True)}
        self.joy_last, self.joy_stop = {}, -1e9      # page -> number of its newest command; when STOP was pressed
        self.heartbeat = 0.0
        self.busy_until = 0.0
        self.trick_until = 0.0           # Heart stands it on its hind legs: the odometry turns 170 deg, no map meanwhile
        self.busy_name = ""

        now = time.monotonic()
        self.last_manual = 0.0
        self.last_remote = 0.0
        self.wanderer = Wanderer()          # old planner - only without odometry (pose)
        self.grid = GridMap()
        self.gw = GridWanderer(self.grid)
        self.lock_map = MapLock(self.grid, lambda m: self.log(m))
        self.view, self.pose = None, None
        self.map_pending = False            # the map loaded from the disk has not been checked yet
        self.map_saved_t = now
        self.pad = homing.Pad(None if getattr(args, "sim", False) else os.path.join(MAP_DIR, "dock.json"), self.log)
        self.walls = walls.Walls(None if getattr(args, "sim", False) else os.path.join(MAP_DIR, "walls.json"), fresh=getattr(args, "fresh_map", False))
        self.cars = cars.Cars(None if getattr(args, "sim", False) else os.path.join(MAP_DIR, "cars.json"), fresh=getattr(args, "fresh_map", False), log=lambda m: self.log(m))
        self.car_eye, self.leave, self.leave_gen, self.car_was, self.car_why = None, None, 0, False, None      # car_eye: the Spotter (or the simulator's camera)
        self.things = memory.Memory(None if getattr(args, "sim", False) else os.path.join(MAP_DIR, "things.json"), self.log,
                                    hold=lambda: self.map_pending, fresh=getattr(args, "fresh_map", False))      # for the picture in the app only
        self.home = None                   # homing.Homing while going back to the charger
        self.low_since = None
        self.low_tries = 0
        self.roam = False                  # wandering was wanted: go on with it after charging
        self.leave_since = self.lost_since = None      # charged / charge lost since
        self.leaving = False               # getting off the charger, also between two tries
        self.leave_next = 0.0
        self.play_set = play.Switch(None if getattr(args, "sim", False) else play.PATH)
        self.play, self.play_gen, self.play_rest = None, 0, -1e9      # play.Play during a game; no new one before play_rest
        self.people_now = []               # for the black box
        self.pass_t, self.pass_said, self.no_paw = None, -1e9, None    # somebody near is not greeted: since, last told; why he keeps his paw down
        self.trick_set = tricks.Switches(None if getattr(args, "sim", False) else tricks.PATH)
        self.tricks = tricks.Chooser(now)  # which one next, on a stroll
        self.trick, self.trick_gen = None, 0       # tricks.Trick: a cross step by himself or a stand on two legs, until he is back on four
        self.gait = tricks.Gait()          # the gait he strolls in now, when it is not the normal one
        self.open_hands, self.bow_t = gestures.Open(), -1e9      # two hands held out towards him; when he answered that last
        self.sit, self.sat = None, False   # greet.Sit while he sits to see a face; he was left sitting (STOP, remote)
        self.balance_t = None              # (when, gen): balance stand after he got up
        self.trick_n = 0                           # how many were asked for: the same refusal twice is told twice
        self.trick_at, self.trick_note = None, ""  # where it began; what became of the last one, for the app
        self.raw_pts = None
        self.play_want = -1e9              # asked to play: until then he looks for the person
        self.step_gen = self.gen           # gen when this step began: what the step starts belongs to it, so a STOP in the middle of the step ends it
        self.tilt_t, self.tilt_for, self.tilt_n = None, 0.0, 0         # his head to one side while he listens
        self.said = {}                     # the last sound of each kind: not twice the same
        self.play_temp, self.hail, self.paw_rest = None, gestures.Wave(), -1e9      # hail: somebody waves while he walks about. paw_rest: the paw stays down until then
        self.wave_rest = -1e9
        self.come = None                   # neo.Come while walking to the person who called
        self.come_gen = 0
        self.spot = greet.Spot()
        self.greet = None                  # greet.Greet while meeting somebody
        self.greet_gen = 0
        self.faces = None                  # faces.FaceID, set in main() with --faces
        self.who_t, self.alone, self.hi = None, True, None      # this greeting: since when he knows the face, nobody else was in the picture; greeted by name: (time, name)
        self.look_out = threading.Event()  # he meets somebody: the picture for the app is kept up to date, so that a name finds its person
        self.cards = greet.Cards(self._like)
        self.met = greet.Met(self._like)   # who was greeted a while ago
        self.card_out, self.card_said = False, -1e9        # a card waits to be taken; when he said so
        self.colours = None                # what the person in front wears
        self.greet_card = None             # result of the card for this person: None while it is under way
        self.mood = moods.Mood()
        self.idle = moods.Idle(now)
        self.car_air = cars.Air()
        self.life = life.Life(now, log=lambda m: self.log(m))         # with --life: how a dog spends its day
        self.heat = heat.Heat(getattr(args, "motor_hot", heat.HOT))
        self.faults_on, self.card_fails = {}, 0      # what is in the alerts already
        self.was_lying = True              # a step ago
        self.down_t = -1e9                 # when it was last told to lie or sit
        self.rest = None                   # life.Rest while it sits or lies
        self.habit_t = 0.0
        self.pending = None                # a voice command that waits until it stands
        self.show = None                   # moods.Show: party mode or an idle habit
        self.show_gen = 0
        self.body_t, self.body_on, self.body_want = 0.0, False, None
        self.poised_t = self.poise_at = self.poise_off = -99.0      # the balancing stand: first asked for, last asked for, not again before
        self.halt = None                # (when, gen): STOP came during a dance
        self.leaned = False              # a body pose was sent, and no stop since
        self.deaf_t = self.deaf_at = None
        self.deaf_last = -1e9
        self.cross_at = None             # where the cross step began; None: it is off
        self.hold_until = 0.0              # stand still and listen before going on
        self.called_until = 0.0
        self.heard = ""
        self.greeted = {}                 # name -> when he greeted somebody he knows, in memory only
        self.block_log_t = 0.0
        self.dock_alone = False            # docking started by its own button, not on the way home
        self.home_blind = self.dock_blind = None
        self.events = []
        if not getattr(args, "sim", False) and not getattr(args, "fresh_map", False) and os.path.exists(MAP_FILE):
            try:
                self.grid.load(MAP_FILE)
                self.lock_map.fix = self.grid.fix
                self.map_pending = True
                self.pad.load()            # same coordinates as the map: valid only if the map still matches
            except Exception as e:  # noqa: BLE001
                print("map not loaded:", e, flush=True)
        self.finder = None                 # mapfind.Finder while it looks for the old map
        self.joined = None                 # the old map was taken back, but it has not charged there yet: can be undone
        if not getattr(args, "sim", False) and not getattr(args, "fresh_map", False):
            self._load_aside()
        if not self.map_pending:           # no map from before: its things have no place either
            self.things.lost(keep=False)
        self.trust = mapfind.Trust(self.grid if self.map_pending else None)      # notices when it is not where it thinks
        self.clear_map = False             # asked for in the app
        self.off_pad, self.up_since = False, None      # stood up from the charger by hand, or carried: lying somewhere else is not docked
        self.work = work.Work(None if getattr(args, "sim", False) else work.PATH)            # manual, or by itself between two times of the day
        self.over_t = self.closed_err = None         # after working hours: since when, and why he is not on his charger
        self.stay = False                  # somebody sent it to the charger: it stays there until somebody wants it to walk
        self.jump = mapfind.Jump()         # put down somewhere else, also on a map too young for trust
        self.home_wanted = False           # lost on the way home: go on as soon as it knows the place again
        self.pause_until = 0.0
        self.next_pause = now + random.uniform(20, 45)
        self.moving = False
        self.state = ""
        self.status = {}
        self.motion_mode = "?"
        self.charging_last = None
        self.lights = None                 # lights.Lights (the coloured light on his head), set in main()
        self.audio = None                  # AudioPlayer (Go2 speaker), set in main()
        self.alerts = alerts.Alerts(background=False)      # with push messages in main()
        self.links = None                  # alerts.Links, set in main()
        self.alert_t, self.alert_since = 0.0, {}
        self.disp = None                   # Dispenser (card dispenser over Wi-Fi), set in main()
        self.login = None                  # login.Login, set in main()
        self.wifi = None                   # wifi.Wifi: his own network, set in main()
        self.dock_sens = None              # dock.DockSensors (front camera), made on first use
        self.both = {}                   # both.py: one picture out of two cameras, upright and wide
        self.dock_on = False               # shadow docking: computes and shows, NEVER sends motion
        self.dockrun = None                # dock40.DockRun while docking (real motion), kept after for status
        self.measure = None                # measure.Measure: how the robot really moves (Measure button)
        self.box = None                    # blackbox.BlackBox, set in main()
        self.dock_info = ""
        self.lidar_sw = None
        self.loop_ms = 0.0
        self.follower = Follower(getattr(args, "follow_dist", 1.5))
        self.cam, self.scan_xy = None, None
        if not getattr(args, "no_camera", True):
            from camera_worker import CameraWorker
            self.cam = CameraWorker(args, self.log, sim=getattr(args, "sim", False), scan=lambda: self.scan_xy, stand=self._stand,
                                    busy=lambda: self.dock_sens is not None and self.dock_sens.enabled.is_set(), was=self._stood)
            if not self.cam.ok:
                self.cam = None
        if self.cam is not None and not getattr(args, "sim", False):
            try:
                self.cam.kinds = robots.Kinds(self.log)      # who is a person and who a robot: for greeting, faces and the app only
            except (OSError, ValueError, KeyError) as e:
                self.log("Person or robot: not told apart, {!r}".format(e))
        self.scene, self.spotter, self.trace = Scene(self.things), None, collections.deque(maxlen=80)
        if self.cam is not None and not getattr(args, "sim", False):
            from spotter import Spotter
            self.spotter = Spotter(self.cam.cam, getattr(args, "objects", ""), self.log, self._stood, self.cam)
            self.car_eye, self.spotter.docking = self.spotter, self._dock_frame
            threading.Thread(target=self._keep_looking, name="things", daemon=True).start()
        threading.Thread(target=self._poll_motion_mode, daemon=True).start()

    # ------------------------------------------------------------ helpers
    def log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line, flush=True)
        with self.lock:
            self.events = (self.events + [line])[-14:]

    def _poll_motion_mode(self):
        while True:
            try:
                self.motion_mode = self.robot.motion_mode()
            except Exception as e:  # noqa: BLE001
                self.motion_mode = "error:{}".format(e)
            time.sleep(5.0)

    def _sport_mode(self):
        st = getattr(self.robot, "state", None)
        try:
            return int(st.mode) if st is not None else None
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ main loop
    def run(self):
        period = 1.0 / self.args.rate
        while True:
            t0 = time.monotonic()
            self.began = t0, threading.get_ident()
            try:
                self.step(t0)
            except Exception as e:  # noqa: BLE001
                self._dock_abort("Controller error")
                self.log("ERROR: {!r} - stopping".format(e))
                self.alerts.add("error", "Neo stopped because of a program error: %s" % repr(e)[:120], urgent=True)
                self._send_stop(force=True)
                time.sleep(0.5)
            self.began = None
            dt = time.monotonic() - t0
            self.loop_ms = 0.8 * self.loop_ms + 0.2 * dt * 1000
            time.sleep(max(0.0, period - dt))

    began = None                # (since when, thread) while a step runs
    SLOW_S = 0.7                # a step takes 0.04 s

    def watch_loop(self):
        """Own thread. On 2026-12-28 single steps took up to 12 s, for 402 s of an 18 minute run, and nothing in the log said so.
        While he walks blind like that he is stopped, and the log says where the step hangs, once a minute."""
        told, last = -1e9, None
        while True:
            time.sleep(0.1)
            b, now = self.began, time.monotonic()
            if b is None or b is last or now - b[0] < self.SLOW_S:
                continue
            last = b
            if self.moving and not self.args.dry_run and not self.robot.remote_active() and self.cmd_lock.acquire(timeout=0.3):
                try:
                    if self.began is b and self.moving:
                        self._send_stop(force=True)
                finally:
                    self.cmd_lock.release()
            if now - told > 60.0:
                told, f, at = now, sys._current_frames().get(b[1]), []
                while f is not None and len(at) < 5:
                    at.append("%s:%d" % (os.path.basename(f.f_code.co_filename), f.f_lineno))
                    f = f.f_back
                self.log("SLOW: one step takes more than %.1f s, at %s" % (self.SLOW_S, " < ".join(at)))

    def step(self, now):
        a = self.args
        if self.clear_map:
            self.clear_map = False
            self.reset_map()
        raw = self.robot.pose() if hasattr(self.robot, "pose") else None
        raw_pose, view = raw, self._update_map(raw, now)
        pose = self.pose                       # on the map, drift taken out
        # raw LiDAR (emergency stop, panel points): with a map the last frame alone is enough (fast)
        try:
            raw_pts = self.robot.lidar_points_base(latest_only=self.view is not None)
        except TypeError:
            raw_pts = self.robot.lidar_points_base()
        cam = self.cam.latest() if self.cam is not None else None
        cam_ok = cam is not None and cam[1] < CAM_STALE
        cam_snap = cam[0] if cam_ok else None
        obs = Obstacles(raw_pts, cam_snap["pts"] if (cam_snap is not None and self.cam_obs) else None)
        self.raw_pts = raw_pts
        remote = self.robot.remote_active()
        if remote:
            self.last_remote = now
        sport_mode = self._sport_mode()
        st = self.robot.state                 # sport_mode always reads 0 on our Go2: go by the height too
        lying = sport_mode in LYING_MODES or (st is not None and st.body_height < 0.2)

        if self.cars.on:
            self._cars_watch(now, view, pose, obs, remote, lying)
        with self.lock:
            gen = self.step_gen = self.gen
            joy, joy_t = self.joy, self.joy_t
            auto, guard, track = self.auto, self.guard, self.track
            auto_speed, man_speed = self.auto_speed, self.manual_speed
            busy, busy_name = now < self.busy_until, self.busy_name
            panel_ok = now - self.heartbeat < PANEL_TIMEOUT

        joy_on = now - joy_t < JOY_TIMEOUT and max(abs(v) for v in joy) > 0.02
        if joy_on:
            self.last_manual = now
        if joy_on or remote:
            self.play_want = -1e9              # somebody drives him: no game out of the blue when they let go
            self.leave = None
        resume_at = max(max(self.last_manual, self.last_remote, self.busy_until) + a.resume_after, self.hold_until)
        if auto:
            self.roam = True

        charging = self.robot.charging()
        self._check_heat(now, lying, remote, joy_on, busy, auto)
        if pose is not None and view is not None and not self.map_pending and pose[3] == self.grid.src:
            self.pad.learn(charging, pose, now)
        if self.joined is not None:
            self._check_joined(charging, now)
        if self.home_wanted and (remote or joy_on or not self.auto):
            self.home_wanted = False
        elif self.home_wanted and not self._tricking() and self.finder is None and self.pad.pose is not None and self._go_home() is None:
            self.home_wanted = False
        if charging:
            self.low_tries = 0
        standing_by = (self.roam and not track and not lying and not remote and not joy_on and not busy
                       and now - max(self.last_manual, self.last_remote) > 10.0
                       and not any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure)))
        if not self._tricking():                   # on two legs nothing else begins: a few seconds later is soon enough
            self._check_low_battery(auto or standing_by, charging, now)
            self._check_work(charging, lying, remote or joy_on or busy, now)
            self._check_leave(charging, lying, remote or joy_on or busy, now)
        if self.dock_alone and self.dockrun is not None and not self.dockrun.active():
            self.dock_alone = False            # could not dock from where it was started: go to the charger on the map
            if self.dockrun.phase == "failed" and self.dockrun.result.startswith(homing.Homing.RETRY):
                self.log("Docking from here failed: " + (self._go_home() or "going to the charger on the map"))
        home = self.home
        if home is not None and home.active() and (remote or joy_on or busy):
            self._home_cancel("remote" if remote else "joystick" if joy_on else "panel action")

        gr = self.greet
        if gr is not None and gr.active() and (remote or joy_on or busy or lying and self.sit is None or not auto or gen != self.greet_gen
                                               or now < self.hold_until):
            self._greet_end(now, remote=remote)
        if self.sat and not remote and not busy and (auto or joy_on or track):
            busy, busy_name = self._get_up(gen, now), "Getting up"
        if self.balance_t is not None and now >= self.balance_t[0]:
            (_, g), self.balance_t = self.balance_t, None
            with self.cmd_lock:
                if g == self.gen and not remote:
                    self.robot.action("balancestand")
        self._rest_check(auto, lying, remote, joy_on, charging, dr_docked=self.dockrun is not None and self.dockrun.phase == "docked", st=st, now=now)
        meeting = getattr(a, "greet", False) and auto and self.rest is None and not lying and not remote and not self.home_wanted
        pl = self.play
        if pl is not None and pl.active():
            why = ("remote" if remote else "joystick" if joy_on else "STOP" if gen != self.play_gen else "something else to do" if busy or lying or now < self.hold_until
                   or home is not None and home.active() else self._no_play(play.ROOM))
            if why is not None:
                self._play_end(now, why, remote)
        if self.cam is not None:
            self.cam.set_seek(meeting or self._tricking() or auto and self.trick_set.on or pl is not None and pl.active() or now < self.play_want or self.rest is not None or self.come is not None and self.come.active())
        self.mood.update(now, getattr(self.robot, "battery", None), charging)
        self._card_watch(now)
        if cam_snap is not None and cam_snap.get("wears") is not None:
            self.met.look(now, cam_snap["wears"])                # every picture: so he knows them also when they turn round
        sh = self.show
        if sh is not None and sh.active() and (remote or joy_on or gen != self.show_gen or now < self.hold_until
                                               or self.home is not None and self.home.active()
                                               or cam_snap is not None and not sh.asked and cam_snap.get("persons")):
            busy = self._show_end(remote, stopped=gen != self.show_gen, now=now) or busy
            busy_name = self.busy_name
        cm = self.come
        if cm is not None and cm.active() and (remote or joy_on or busy or lying or gen != self.come_gen
                                               or self.home is not None and self.home.active()):
            self._come_end("Interrupted", ok=None)

        ms = self.measure
        if ms is not None and ms.active() and (remote or joy_on or busy or lying or gen != self.measure_gen):
            ms.fail("remote" if remote else "joystick" if joy_on else "interrupted")
            self._measure_end()

        if self.halt is not None:
            self._halting(remote, now)
        self._music_watch(now, busy, remote)
        self._trick_watch(cam_snap, cam_ok, obs, remote, joy_on, busy or lying and not self._tricking(began=True), now)

        cmd = None          # None -> send nothing, "stop" -> StopMove, tuple -> Move
        notes, info = [], ""
        dr = self.dockrun
        self._home_eye_off(home, dr)
        if dr is not None and (remote or joy_on or busy):
            if dr.active():
                self._dock_abort("remote" if remote else "joystick" if joy_on else "panel action")
            elif dr.phase == "docked" and dr.lidar_off and remote:
                dr.lidar_off = False                   # someone drives it off the pad: LiDAR at once
                self._dock_action("lidar_on")
        if remote:
            state, info = "REMOTE", "The app waits until the remote is put down"
            self.moving = False          # the remote has control, no StopMove from here
        elif self._tricking():                                   # before the joystick and everything else: on two legs no Move
            state, info = "TRICK", self.trick.info()
            cmd = "stop" if self.trick.phase == "check" else None
            if self.trick.phase == "on" and self.trick.kind.walk and view is not None:                # a try of a gait: a few steps
                cmd, notes = check_cmd(view, pose, (self.trick.kind.walk if self._room() > tricks.CROSS_ROOM + 0.15 else 0.0, 0.0, 0.0), obs.xy)      # little room: on the spot
        elif busy:
            state, info = "ACTION", busy_name + " in progress"
        elif joy_on:
            state = "MANUAL"
            raw = (joy[0] * man_speed, joy[1] * man_speed * 0.6, joy[2] * (0.8 + man_speed))
            if not guard:
                cmd, notes = raw, []
            elif view is not None:
                cmd, notes = check_cmd(view, pose, raw, obs.xy, horizon=0.5)
            else:
                cmd, notes = manual_filter(raw, obs)
            info = "Driving by joystick"
        elif self.leave is not None:
            state, (cmd, info, notes) = "CAR", self._leave_step(gen, lying, obs, pose, now)
        elif dr is not None and dr.active():
            state = "DOCK"
            with self.cmd_lock:
                if self.gen == gen and dr is self.dockrun and dr.active():
                    cmd, info, notes = self._dock_step(dr, obs, view, pose, cam_snap)
                    self.dock_info = info
        elif ms is not None and ms.active():
            state = "MEASURE"
            cmd, info, notes = self._measure_step(ms, obs, view, pose, raw_pose, now)
        elif home is not None and home.active():
            state = "HOME"
            cmd, info, notes = self._home_step(home, dr, obs, view, pose, lying, auto_speed, now)
        elif cm is not None and cm.active():
            state = "COME"
            cmd, info, notes = self._come_step(cm, cam_snap, obs, view, pose, auto_speed, now)
        elif sh is not None and sh.active():
            state, info = "SHOW", sh.name[0].upper() + sh.name[1:]
            self._show_step(sh, gen, now)                    # sends nothing else: a stop command would end the trick
        elif self.rest is not None:
            state, info = "REST", {"sit": "Sitting", "nap": "Taking a nap"}[self.rest.kind]
            self._rest_step(cam_snap, gen, now)              # sends nothing else while it is down
        elif gr is not None and gr.active():
            state = "GREET"
            cmd, info, notes = self._greet_step(gr, cam_snap, obs, view, pose, now)
        elif pl is not None and pl.active():
            state, cmd, info = "PLAY", "stop", pl.info       # "stop": sent once, if he was moving
            self._play_step(pl, cam_snap, gen, now)
        elif now < self.play_want and not lying and self._play_start(self._partner(cam_snap), now, asked=True):
            state, cmd, info = "PLAY", "stop", self.play.info
        elif meeting and now >= resume_at and view is not None and obs.has_lidar and self._hands_out(cam_snap, obs, now):
            state, cmd = "TRICK", "stop"
            info = self.trick.info() if self._tricking() else "Play bow"
        elif meeting and now >= resume_at and view is not None and obs.has_lidar and self._waves(cam_snap, now):
            state, cmd, info = "PLAY", "stop", self.play.info
        elif meeting and now >= resume_at and view is not None and obs.has_lidar and not self.hail.maybe(now) and not self._hands_coming(now) and self._meets(cam_snap, now):
            state, cmd, info = "GREET", "stop", self.greet.info
        elif track and now >= resume_at:
            if lying or (a.need_panel and not panel_ok) or cam_snap is None:
                state, cmd = "WAITING", "stop"
                if lying:
                    info = "He is lying down. He has to stand up first"
                elif cam_snap is None:
                    info = "No camera data - following stopped"
                else:
                    info = "The web panel is closed (--need-panel)"
            else:
                state = "FOLLOW"
                if self.state != "FOLLOW":
                    self.log("Following started - waiting for a person to raise a hand")
                raw = self.follower.step(cam_snap["ang"], cam_snap["dist"], auto_speed, cam_snap["search"])
                if view is not None:
                    cmd, notes = check_cmd(view, pose, raw, obs.xy)
                else:
                    cmd, notes = safety_filter(raw, obs)
                info = cam_snap["msg"] + (" | {:.2f} m".format(cam_snap["dist"]) if cam_snap["dist"] else "")
        elif auto and now >= resume_at and (lying or (a.need_panel and not panel_ok) or not obs.has_lidar):
            state, cmd = "WAITING", "stop"
            if lying:
                info = "He is lying down. He has to stand up first"
            elif not obs.has_lidar:
                info = "No LiDAR data"
            else:
                info = "The web panel is closed (--need-panel)"
        elif auto and now >= resume_at:
            state = "WANDER"
            if self.state not in ("WANDER", "LIFE", "SHOW", "GREET", "PLAY", "REST", "TRICK"):
                self.wanderer.reset()            # the trail and the obstacle memory stay
                self.gw.reset()
                self.next_pause = now + random.uniform(20, 45)
                self.log("Wandering started")
            habit = None
            alive = getattr(a, "life", False) and view is not None and len(self.grid.trail) >= life.KNOWN and pose[3] == self.grid.src
            alive = alive and self.finder is None                    # first it has to know where it is: that takes walking
            if alive and self._own_trick(cam_snap, obs, now):
                state, cmd, info = "TRICK", "stop", self.show.name if self.show is not None and self.show.active() else self.trick.info()
            elif alive:
                state = "LIFE"
                cmd, info, notes = self._life_step(cam_snap, obs, view, pose, auto_speed, now)
            elif getattr(a, "idle_habits", False) and view is not None and not self.wanderer.busy() and self.gw.stuck_acc == 0.0:
                habit = self.idle.pick(now, bool(cam_snap is not None and cam_snap["people"]), self.mood.name)
            if alive:
                pass
            elif habit is not None and self.heat.state == "ok" and self._room() >= DANCE_ROOM:
                self._start_show(habit, moods.HABITS[habit], now, self.step_gen)
                info, cmd = habit, "stop"
            elif not a.no_pauses and now >= self.next_pause and not self.wanderer.busy() and self.gw.stuck_acc == 0.0:
                self.pause_until = now + random.uniform(2.0, 5.0)
                self.next_pause = self.pause_until + random.uniform(20, 45)
                info, cmd = "standing, looking around", "stop"
            elif now < self.pause_until:
                info, cmd = "standing, looking around", "stop"
            elif view is not None:
                v = self.mood.speed(auto_speed, a.max_speed) if getattr(a, "moods", False) else auto_speed
                raw = self.gw.step(view, pose, v, now, self.robot.velocity())
                cmd, notes = check_cmd(view, pose, raw, obs.xy)
                info = self.gw.msg
            else:
                raw = self.wanderer.step(obs, self.robot.yaw(), auto_speed, now, self.robot.velocity(), pose)
                cmd, notes = safety_filter(raw, obs, keep_arc=True, rear_known=self.wanderer.rear_ok)
                info = self.wanderer.msg
        else:
            cmd = "stop"
            if auto or track:
                state, info = "WAITING", "back to {1} in {0:.0f} s".format(
                    max(0.0, resume_at - now) + 0.49, "following" if track else "wandering")
            else:
                state, info = "STOPPED", "Wandering is off - drive with the joystick or the remote"

        if state == "STOPPED" and lying and self._too_hot():
            info = "Cooling down"
        if isinstance(dr, undock.Undock) and self.leaving and not dr.active():
            self._left(dr, now)
        if dr is not None and dr.phase == "docked" and not remote:
            with self.cmd_lock:
                if dr is self.dockrun:
                    self._monitor_charge(dr, now)
        if view is None and (state != "WANDER" or now < self.pause_until):
            self.wanderer.observe(obs, pose, now)  # collect trail/memory while driving by hand too (old planner)

        cmd = self._walk_style(cmd, state, cam_snap, obs, now)
        if self.cars.on and isinstance(cmd, tuple):
            cmd, why = self._cars_gate(cmd, state, pose, now, obs)
            if why is not None:
                notes, info = list(notes) + [why], why if cmd == "stop" else info
        if isinstance(cmd, tuple) and max(abs(c) for c in cmd) < 1e-3:
            cmd = "stop"
        self.gw.sent = cmd if isinstance(cmd, tuple) else (0.0, 0.0, 0.0)

        if state != self.state and self.state:
            if state == "REMOTE":
                self.log("Remote touched - the remote has control")
            elif state == "MANUAL":
                self.log("Driving by joystick")
        self.state = state

        self._tilt(now, state, remote or lying)

        # ---- send ----
        with self.cmd_lock:
            with self.lock:
                stale = self.gen != gen
            if not stale:
                if cmd == "stop":
                    self._send_stop()
                elif cmd is not None and self._deaf(cmd, raw_pose, now):
                    self._send_stop(force=True)              # this turn a stop, the next one walks
                elif cmd is not None:
                    if not a.dry_run:
                        self.robot.move(*cmd)
                    self.moving = True

        shown = cmd if isinstance(cmd, tuple) else (0.0, 0.0, 0.0)
        if self.box is not None:
            guests = self._guests(cam_snap) if cam_snap is not None else []
            self.people_now = [[round(q[0], 2), None if q[1] is None else round(q[1], 1), "greet" if q in guests else "not"] for q in (cam_snap.get("persons") or [])] if cam_snap is not None else []
            self.box.put(blackbox.frame(self, raw_pose, pose, shown, state, charging, remote))
        if now - self.alert_t >= 1.0:
            self.alert_t = now
            self._check_alerts(now, obs, charging, lying, st)
        self._update_status(now, state, info, notes, shown, obs, remote, sport_mode, resume_at, cam_snap)

    # ------------------------------------------------------------ map
    def _update_map(self, pose, now):
        dr = self.dockrun
        if (pose is not None and pose[3:4] == ("sport",) and self.grid.src == "lidar" and self.view is not None and dr is not None
                and (dr.phase == "docked" or isinstance(dr, undock.Undock) and dr.active() and dr.phase != "move")):
            return self.view                   # LiDAR off on the pad: the other odometry would wipe the map. It lies still, so wait
        clouds = self.robot.take_clouds() if hasattr(self.robot, "take_clouds") else []
        if now < self.trick_until and not self.robot.remote_active():
            return self.view                   # it stands in one place: go on with the map from before the trick
        lk = self.lock_map
        docking = self.dockrun is not None and self.dockrun.active()       # it follows its own line: no jumps now
        if pose is not None and pose[3:4] == ("lidar",):
            lk.stand(pose, self.robot.velocity(), now)
        else:
            lk.quiet()
        for pts, cp in clouds:
            pts, cp = lk.points(pts), lk.pose(cp)
            if self.map_pending:
                before = lk.fix
                self._verify_map(pts, cp)
                if lk.fix != before:                    # another place: the old correction is gone, start clean
                    continue
            elif cp[3:4] == (self.grid.src,):
                lk.update(pts, cp, now, hold=docking)
            looks = not self.map_pending and cp[3:4] == (self.grid.src,) and self._stands() and not lk.turning(now)      # three maps lost in five minutes, each time in a fast turn (2026-12-28)
            moved = looks and not isinstance(self.dockrun, undock.Undock) and self.jump.check(pts, cp, self.grid, now)
            looks = looks and (not docking or self.dockrun.phase == "search")
            lost = looks and self.trust.check(pts, cp, self.grid, now, keep=self.joined is not None)
            if lost and not moved and self.joined is None and self.jump.since <= self.trust.good_t:
                self.log("The walls fit badly, but nobody carried him: he keeps his map")
                self.trust.here(self.grid, now)
                lost = False
            if moved or lost:
                self._lost(now, self.jump.grid if moved else None)
                self.view, self.pose = None, None                    # one step without a map, then a new start
                return None
            self.grid.update(None if lk.spinning(now) else pts, cp, now)      # crooked walls closed the way to the corridor
        self.grid.fix = lk.fix
        raw, pose = pose, lk.pose(pose)
        if pose is None or self.grid.ox is None or self.grid.ground_z is None:
            self.view, self.pose = None, pose
            return None
        if self.finder is not None:
            self._find_map(pose, now)
            if self.finder is None:                                   # the maps were joined: this pose is in the old numbers
                pose = lk.pose(raw)
        if not clouds:
            self.grid.update(None, pose, now)
        if not self.map_pending:
            self.walls.refresh(self.grid, now)
        self.cars.refresh(self.grid)
        self.grid.air = 0.0
        if self.cars.on and not docking and self.leave is None:
            room = 9.0
            if self.view is not None and self.pose is not None:
                c, s = math.cos(pose[2]), math.sin(pose[2])
                room = float(self.view.dist_at(pose[0] + c * FP_PTS[:, 0] - s * FP_PTS[:, 1], pose[1] + s * FP_PTS[:, 0] + c * FP_PTS[:, 1]).min()) + self.view.air
            self.grid.air = self.car_air.step(now, pose, self.state in ("WANDER", "LIFE", "HOME"), room)
        self.grid.air_free = tuple(self.pad.pose[:2]) + (cars.AIR_PAD,) if self.pad.pose is not None else None
        self.view, self.pose = self.grid.local(pose[0], pose[1], now), pose
        if not getattr(self.args, "sim", False) and now - self.map_saved_t > MAP_SAVE_SEC and not self.map_pending:
            self.map_saved_t = now
            threading.Thread(target=self._save_map, daemon=True).start()
        return self.view

    def _verify_map(self, pts, cp):
        """Map loaded from the disk: is the robot in the same place (odometry not reset)? If not: archive it, start a new map."""
        if len(cp) > 3 and cp[3] != self.grid.src:
            score = 0.0
        else:
            score = self.grid.match_score(pts, cp)
            if score is None:
                return
        self.map_pending = False
        if score >= 0.70:                              # one scan: a wrong place reached 0.47. Unsure -> mapfind.py searches
            self.log("The saved map fits ({:.0f}%) - going on with it".format(score * 100))
        else:
            old = copy.copy(self.grid)                 # clear() gives the grid new arrays, these stay
            self._set_aside(old)
            self.scene.clear()
            self.life.new_place()
            self.grid.clear()
            self.lock_map.reset()
            self.pad.forget()
            self.trust = mapfind.Trust()
            self.jump.reset()
            self.log("The saved map does not fit here ({:.0f}%): {}".format(
                score * 100, "looking around to find my place on it" if self.finder else "starting a new one"))

    # The map from before a restart is kept until the robot finds its place on it again (mapfind.py)
    def _load_aside(self):
        m, d = (os.path.join(MAP_DIR, f) for f in ASIDE)
        if not os.path.exists(m):
            return
        try:
            old, pad = GridMap(), homing.Pad(d)
            old.load(m)
            pad.load()
            self.finder = mapfind.Finder(old, pad.pose)
        except Exception as e:  # noqa: BLE001
            print("old map not loaded:", e, flush=True)

    def _drop_aside(self):
        """No longer needed: into the archive."""
        self.finder = self.joined = None
        for f in ASIDE:
            try:
                os.replace(os.path.join(MAP_DIR, f), blackbox.unused(os.path.join(MAP_DIR, time.strftime("old_%Y%m%d_%H%M%S") + f[5:])))
            except OSError:
                pass

    def _set_aside(self, old):
        """The saved map does not fit. Keep it to look for, unless an older one that knows the charger is waiting."""
        self._lost_places(keep=not (self.finder is not None and self.finder.pad is not None and self.pad.pose is None))
        try:
            if self.finder is not None and self.finder.pad is not None and self.pad.pose is None:
                os.replace(MAP_FILE, blackbox.unused(os.path.join(MAP_DIR, time.strftime("old_%Y%m%d_%H%M%S.npz"))))
                return
            self._drop_aside()
            os.replace(MAP_FILE, os.path.join(MAP_DIR, ASIDE[0]))
            if self.pad.pose is not None:
                os.replace(self.pad.path, os.path.join(MAP_DIR, ASIDE[1]))
            self.finder = mapfind.Finder(old, self.pad.pose)
        except Exception as e:  # noqa: BLE001
            print("old map not kept:", e, flush=True)

    def _lost_places(self, keep):
        """The lines and the things go with their map: it waits (keep), or it is thrown away and an older one waits on."""
        self.things.lost(keep)
        m = self.cars.lost(keep)
        if m:
            self.log("%d car%s went with a map that is gone: he has to see them again" % (m, "" if m == 1 else "s"))
        n = self.walls.lost(keep)
        if n:
            self.log("%d line%s he must not cross went with a map that is gone: draw them again" % (n, "" if n == 1 else "s"))

    def _stands(self):
        st = self.robot.state
        return st is None or st.body_height >= 0.2

    def _lost(self, now, before=None):
        """What it sees does not fit the map any more. The old map was the wrong one: take them apart. Or somebody carried
        it: keep the map as it was before, start a new one and look for the place on the old one while wandering.
        before: it changed from one second to the next (mapfind.Jump), this is the map up to then."""
        going = self._homeward()
        if self.dockrun is not None and self.dockrun.active():
            going = True
            self._dock_abort("not where I thought")
        if self.home is not None and self.home.active():
            self._home_cancel("not where I thought")
        self.home_wanted = self.home_wanted or going
        self.jump.reset()
        if self.joined is not None and before is None:
            self.log("This is not the place on the old map I took it for - looking around again")
            self._take_apart(now, walk=going or self.roam)            # after STOP he stays where he is
            return
        self.log("I am not where I thought (carried?) - looking around to find my place")
        f, pad = self.finder, self.pad.pose
        if self.joined is not None and self.joined["finder"].pad is not None:      # not proved by charging yet: back to the old map as it was
            f, self.joined = self.joined["finder"], None
            self.finder = mapfind.Finder(f.grid, f.pad)
            self._lost_places(keep=True)                              # the lines are in the numbers of that map
        elif f is not None and f.pad is not None and pad is None:       # the older map knows the charger, this one is worth nothing
            self.finder = mapfind.Finder(f.grid, f.pad)
            self._lost_places(keep=False)
        else:
            self._lost_places(keep=True)
            old = before if before is not None else self.trust.grid   # the copy from before
            self._drop_aside()
            try:
                os.makedirs(MAP_DIR, exist_ok=True)
                old.save(os.path.join(MAP_DIR, ASIDE[0]))
                if pad is not None and self.pad.path and os.path.exists(self.pad.path):
                    os.replace(self.pad.path, os.path.join(MAP_DIR, ASIDE[1]))
            except OSError as e:
                print("old map not kept on disk:", e, flush=True)
            self.finder = mapfind.Finder(old, pad)
        try:
            if os.path.exists(os.path.join(MAP_DIR, ASIDE[0])):       # it waits there; with the numbers from before the carry a restart could take it for true
                os.remove(MAP_FILE)
        except OSError:
            pass
        self.grid.clear()
        self.lock_map.reset()
        self.gw.reset()
        self.pad.forget()
        self.scene.clear()
        self.life.new_place()
        self.trust = mapfind.Trust()
        if going:
            with self.lock:
                self.auto = True

    def _take_apart(self, now, walk=True):
        j = self.joined
        self.scene.clear()
        self.life.new_place()
        self.walls.apart()
        self.cars.apart()
        self.things.lost()                                            # all of them wait: what is not there is forgotten when he looks
        self._swap_map(j["new"], mapfind.inverse(j["T"]))
        self.walls.store()
        self.pad.forget()
        self.joined, self.finder = None, j["finder"]
        self.finder.not_there(j["T"], now + 600.0)
        self.trust = mapfind.Trust()
        if walk:
            with self.lock:
                self.auto = True                                      # it has to walk to find out where it is

    def _in_background(self, job):
        threading.Thread(target=job, daemon=True).start()

    def _find_map(self, pose, now):
        """Every few seconds, in the background: where on the old map is this? Then the old map and its charger are back."""
        f = self.finder
        if self.map_pending or self.home is not None and self.home.active() or self.dockrun is not None and self.dockrun.active():
            return
        T = f.result
        if T is None:
            if f.due(pose, now, self.pad.pose is not None):
                self._in_background(f.start(self.grid, pose, now, self.pad.pose))
            return
        new, old, charged = copy.copy(self.grid), copy.deepcopy(f.grid), self.pad.pose is not None
        mapfind.merge(old, new, T)
        self._swap_map(old, T)
        self.walls.found()
        self.cars.found()
        self.things.found()
        self.pad.move(mapfind.apply(T, self.pad.pose) if self.pad.pose is not None else f.pad, pose[3])
        self.log("Found my place on the old map" + (": the charger is known again" if self.pad.pose is not None else ""))
        self.finder = None
        self.joined = dict(new=new, finder=f, T=T)
        self.trust = mapfind.Trust(f.grid)                            # the untouched old one: does it fit wherever it walks?
        if charged or f.pad is None:                                  # nothing left to prove
            self._drop_aside()
        self.map_saved_t = now
        self._in_background(self._save_map)                           # at once: the charger on the disk is already in the numbers of this map

    def _swap_map(self, grid, T):
        """Another map from now on; T: numbers of the present one -> of that one."""
        version = self.grid.version
        self.jump.reset()
        self.grid.__dict__.update(grid.__dict__)
        self.grid.version = version + 1
        fix = mapfind.apply(T, self.lock_map.fix)
        self.lock_map.reset()
        self.lock_map.fix = self.grid.fix = fix
        self.walls.move(T)
        self.cars.move(T)
        self.things.move(T)
        self.scene.clear()
        self.life.new_place()
        self.gw.reset()

    def _check_joined(self, charging, now):
        """Two rooms can look alike. It charged: the maps belong together. The charger is not there: take them apart."""
        if self.pad.since is not None and charging and now - self.pad.since > self.pad.HOLD_S:
            return self._drop_aside()
        h = self.home
        if h is None or not h.active() or h.phase != "wait" or h.rounds < 2:
            return
        if self.trust.proved():                      # everything else fits: the tag is only hidden, keep waiting for it
            return
        h.phase = "failed"
        h.result = "The charger is not here - this may be another room. Looking around again"
        self.log(h.result)
        self._take_apart(now)
        self.home_wanted = True

    def _save_map(self):
        try:
            os.makedirs(MAP_DIR, exist_ok=True)
            if self.walls.fresh:                     # --fresh-map: lines and charger of the old place must not come back with the new map
                self.walls.save()
                self.cars.save()
                if self.pad.pose is None:
                    self.pad.forget()
            fresh = self.things.fresh
            self.grid.save(MAP_FILE)
            if fresh or self.things.dirty:           # always those of this map, also after a power cut
                self.things.save()
        except Exception as e:  # noqa: BLE001
            print("map not saved:", e, flush=True)

    def map_png(self):
        g = self.gw
        h = self.home
        path = h.path if h is not None and h.phase == "go" else g.path if g.goal is not None else None
        return self.grid.render(path, g.goal, charger=self.pad.pose)

    def _stand(self):
        """For the front camera: (nose up in rad, its height above the floor, None when he does not stand)."""
        st = self.robot.state
        try:
            up, h = -float(st.imu_state.rpy[1]), float(st.body_height)
        except (AttributeError, TypeError, ValueError, IndexError):
            return 0.0, None
        return up, FRONT_H if h > .24 else None

    def _was(self, t):
        """Where it stood at time t (time.time()): the camera's pictures are a moment old."""
        T = list(self.trace)
        for (ta, a), (tb, b) in zip(T, T[1:]):
            if ta <= t <= tb:
                k = (t - ta) / max(tb - ta, 1e-6)
                d = (b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi
                return a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), a[2] + k * d
        return None

    def _stood(self, t):
        """The same, for a picture from just now: where it stands."""
        return self._was(t) or self.grid.pose

    def _look_around(self, now):
        last = self.cam.latest() if self.cam is not None else None
        snap = last[0] if last is not None else None
        if getattr(self.args, "sim", False) and hasattr(self.robot, "visitor"):
            snap = self.robot.visitor()
        return self.scene.look(now, self.grid, self.scan_xy, snap, getattr(self.args, "cam_x", 0.3), self.spotter.last if self.spotter is not None else None, self._was)

    THINGS_S = 5.0                # nobody looks at the app: a look at the things around this often is enough
    scene_t = -1e9                # the app asked for the picture of the room

    def _keep_looking(self):
        """So that he also knows the things he walks past while nobody has the app open. No motion, and nothing that moves him reads it."""
        while True:
            self.look_out.wait(self.THINGS_S)
            self.look_out.clear()
            while self._names_open():                        # so that a name stays with its person also while nobody looks at the app
                time.sleep(0.25)
            try:
                now = time.monotonic()
                if now - self.scene_t > 3.0 and self._stands() and not self.map_pending and self.grid.pose is not None:
                    self.spotter.watch(1.0)
                    self._look_around(now)
                if self.things.due(now) and not self.map_pending:
                    self.things.save()
            except Exception as e:  # noqa: BLE001  a picture for the app: nothing else waits for it
                self.log("Things: {!r}".format(e))

    def _names_open(self):
        """Somebody is being recognised, or has a name in the picture: then the picture is brought up to date here when no app asks for it."""
        gr = self.greet
        if self.faces is None or self.cam is None or not (gr is not None and gr.active() and gr.first or self.scene.named()):
            return False
        try:
            now = time.monotonic()
            if now - self.scene_t > 0.3:
                self.cam.watch(1.0)
                self._look_around(now)
            return True
        except Exception as e:  # noqa: BLE001  a picture for the app: nothing else waits for it
            self.log("Names: {!r}".format(e))
            return False

    def _own(self, name):
        """For the app, only somebody he still knows -> {"name"} and "fig", the key of the own figure, when there is one."""
        if self.faces is None or name not in self.faces.book.people:
            return {}
        fig = figures.Figures.beside(self.faces.book.path).key(name)
        return dict(name=name, **({"fig": fig} if fig is not None else {}))

    def figure(self, key):
        f = self.faces
        return None if f is None else figures.Figures.beside(f.book.path).get(key, f.book.people)

    def _who_is_there(self, gr, who, cam_snap, now):
        """He knows this face: the person in the picture gets the name, when there is only one. For the app only."""
        if cam_snap is not None and len(cam_snap.get("maybe", cam_snap.get("persons")) or []) > 1:
            self.alone = False                       # whose face was it?
        if not isinstance(who, tuple) or self.who_t is not None and now - self.who_t > 1.0:
            return
        self.who_t = now if self.who_t is None else self.who_t
        near, pose = self._guest(cam_snap), self._stood(cam_snap["t"]) if cam_snap is not None and "t" in cam_snap else self.grid.pose
        if not self.alone or near is None or near[1] is None or pose is None:
            return
        self.who_t = -1e9                            # once
        self.scene.call(now, who[1], *self.scene.at(pose, getattr(self.args, "cam_x", 0.3) + near[1], near[1] * math.tan(near[0])))

    HI_S = 7.0                # so long the app shows whom he greets by name

    def scene_json(self, have=0, me=False):
        """For the app: what is around Neo, Neo himself with his joints, his way. All in map metres. me: only himself, no camera work."""
        now = time.monotonic()
        q = self.robot.joints() if hasattr(self.robot, "joints") else None
        hi = self._own(self.hi[1]) if self.hi is not None and now - self.hi[0] < self.HI_S else {}
        hi = {"hi": hi} if hi else {}
        if me:
            p = self.grid.pose
            return dict({"q": q, "state": self.state, "pose": None if p is None else [round(float(v), 3) for v in p[:3]]}, **hi)
        if self.cam is not None:
            self.cam.watch()
        if self.spotter is not None:
            self.spotter.watch()
        self.scene_t = now
        pose = self._look_around(now)
        out, h, g, pad = self.scene.json(have), self.home, self.gw, self.pad.pose
        out.update(hi, people=[dict({k: v for k, v in p.items() if k != "name"}, **(self._own(p["name"]) if "name" in p else {})) for p in out["people"]])
        path = h.path if h is not None and h.phase == "go" else g.path if g.goal is not None and self.state in ("WANDER", "LIFE") else None      # an old way is no way
        out.update(pose=None if pose is None else [round(float(v), 3) for v in pose[:3]], q=q, state=self.state,
                   charger=None if pad is None else [round(float(v), 2) for v in pad[:3]],
                   path=[[round(float(a), 2), round(float(b), 2)] for a, b in (path or [])[::3]],
                   lines=[[round(float(v), 2) for v in w] for w in self.walls.lines])
        if isinstance(h, homing.Goto) and h.active():
            out["goto"] = dict(x=round(h.goal[0], 2), y=round(h.goal[1], 2))
        if pose is not None:
            view = self.view
            out["names"] = both.names(pose, out["people"], (self.scene.made or {}).get("things", []), (lambda a: view.ray(pose[0], pose[1], np.array(a), 5.0)) if view is not None else None)
        if self.cars.on:
            out["cars"] = self.cars.json()
        return out

    def reset_map(self):
        if self.home is not None and self.home.active():
            self._home_cancel("the map was cleared")
        self._drop_aside()
        self.pad.forget()                            # its place was written in the numbers of the old map
        self.trust, self.home_wanted = mapfind.Trust(), False
        self.jump.reset()
        self.grid.clear()
        self.walls.clear()
        self.cars.clear()
        self.things.clear()
        self.scene.clear()
        self.life.new_place()
        self.lock_map.reset()
        self.gw.reset()
        try:
            os.remove(MAP_FILE)
        except OSError:
            pass
        self.log("Map cleared - building a new one")

    def _viz(self, view, pose):
        """For the panel: around the robot (body frame) - obstacles on the map, free area, path, goal."""
        x, y, yaw = pose[0], pose[1], pose[2]
        c, s = math.cos(yaw), math.sin(yaw)

        def body(px, py):
            dx, dy = np.asarray(px) - x, np.asarray(py) - y
            return c * dx + s * dy, -s * dx + c * dy
        ii, jj = np.nonzero(view.occ)
        wx = view.ox + (ii + 0.5) * 0.05
        wy = view.oy + (jj + 0.5) * 0.05
        bx, by = body(wx, wy)
        near = np.hypot(bx, by) < 4.3
        bx, by = bx[near], by[near]
        if len(bx) > 2500:
            k = np.random.choice(len(bx), 2500, replace=False)
            bx, by = bx[k], by[k]
        angs = np.radians(np.arange(0, 360, 5)).astype(np.float32)
        free = view.ray(x, y, yaw + angs)
        out = {"occ": np.round(np.stack([bx, by], 1), 2).tolist(), "free": np.round(free, 2).tolist(),
               "fp": FP_OUTLINE}
        g = self.gw
        for key, pts in (("path", g.path[::2] if g.goal is not None else []), ("arc", g.arc)):
            if pts:
                a, b = body([p[0] for p in pts], [p[1] for p in pts])
                out[key] = np.round(np.stack([a, b], 1), 2).tolist()
        if g.goal is not None:
            a, b = body(g.goal[0], g.goal[1])
            out["goal"] = [round(float(a), 2), round(float(b), 2)]
        return out

    def _deaf(self, cmd, raw, now):
        """After a body pose (Euler) the Go2 ignores every Move until it gets a StopMove: seen on 2026-12-24, ten times out of ten,
        up to 80 s of standing. So a stop goes first, and also when it does not budge for another reason."""
        if self.leaned:
            self.deaf_t = None
            return True
        if raw is None or max(abs(cmd[0]), abs(cmd[1])) < 0.15 and abs(cmd[2]) < 0.3:
            self.deaf_t = None
            return False
        at, last, self.deaf_last = self.deaf_at, self.deaf_last, now
        if (self.deaf_t is None or now - last > 0.5 or raw[3:4] != at[3:4] or math.hypot(raw[0] - at[0], raw[1] - at[1]) > 0.04 or abs(math.remainder(raw[2] - at[2], 2 * math.pi)) > 0.06):
            self.deaf_t, self.deaf_at = now, raw
            return False
        if now - self.deaf_t < DEAF_S:
            return False
        self.deaf_t = None
        self.log("He does not follow the walk command: a stop, then again")
        return True

    def _send_stop(self, force=False):
        if self.moving or force:
            if not self.args.dry_run:
                self.robot.stop()
            self.leaned = False
            if self.gait.now is not None:                        # robot.stop() ends every gait too
                self.gait.now, self.gait.off_t = None, time.monotonic()
        self.moving = False

    def _update_status(self, now, state, info, notes, cmd, obs, remote, sport_mode, resume_at, cam_snap=None):
        if self.grid.pose is not None:
            self.trace.append((time.time(), tuple(self.grid.pose[:3])))
        xy = obs.xy
        self.scan_xy = xy                                  # all of it: legs are only a few points among those of the walls
        if len(xy) > 600:
            xy = xy[np.random.choice(len(xy), 600, replace=False)]
        xy = xy[np.hypot(xy[:, 0], xy[:, 1]) < 4.5] if len(xy) else xy
        angs = np.radians(np.arange(0, 360, 5)).astype(np.float32)
        clr = obs.clearance(angs) if obs.has_lidar else np.zeros(len(angs), np.float32)
        dbg = self.robot.debug() if hasattr(self.robot, "debug") else None
        cxy = cam_snap["obs_xy"] if cam_snap is not None else np.zeros((0, 2), np.float32)
        if len(cxy) > 300:
            cxy = cxy[np.random.choice(len(cxy), 300, replace=False)]
        charging = self.robot.charging() if hasattr(self.robot, "charging") else None
        if charging != self.charging_last:
            if self.charging_last is not None or charging:
                self.log("Charging: " + {True: "YES", False: "no", None: "unknown"}[charging])
            self.charging_last = charging
        dock_st = self._dock_shadow(now)
        with self.lock:
            self.status = {
                "state": state, "info": info, "notes": notes,
                "auto": self.auto, "guard": self.guard, "track": self.track, "cam_obs": self.cam_obs, "play": self.play_set.on, "tricks": self._tricks_json(),
                "cam": self.cam.status() if self.cam is not None else None,
                "cpts": np.round(cxy, 2).tolist(),
                "auto_speed": self.auto_speed, "manual_speed": self.manual_speed,
                "max_speed": self.args.max_speed, "dry_run": self.args.dry_run,
                "need_panel": self.args.need_panel,
                "resume_in": round(max(0.0, resume_at - now), 1), "resume_after": self.args.resume_after,
                "remote": remote, "battery": getattr(self.robot, "battery", None),
                "battery_ma": getattr(self.robot, "battery_ma", None), "charging": charging,
                "audio": self._sounds(),
                "card": self.disp.status() if self.disp is not None else None,
                "dock": dock_st,
                "measure": None if self.measure is None else {"active": self.measure.active(), "text": self.measure.result or self.measure.name()},
                "home": {"known": self.pad.pose is not None, "active": self._homeward(),
                         "info": self.home.info if self.home is not None and not isinstance(self.home, homing.Goto) else ""},
                "goto": dict(x=round(self.home.goal[0], 2), y=round(self.home.goal[1], 2), phase=self.home.phase, info=self.home.info) if isinstance(self.home, homing.Goto) else None,
                "motion_mode": self.motion_mode, "sport_mode": sport_mode,
                "lidar": obs.n_lidar, "front": round(obs.clear(0.0), 2) if obs.has_lidar else None,
                "cmd": [round(c, 2) for c in cmd], "loop_ms": round(self.loop_ms),
                "pts": np.round(xy, 2).tolist(), "clr": np.round(clr, 2).tolist(),
                "events": list(self.events), "sim": dbg,
                "nav": self.gw.debug() if self.view is not None else self.wanderer.debug(),
                "grid": self._viz(self.view, self.pose) if self.view is not None else None,
                "map_v": self.grid.version,
                "walls": len(self.walls.lines), "cars": self._cars_status(), "motors": self.heat.json(), "https": self.https, "alerts": self.alerts.list(), "links": self.links.state if self.links is not None else None,
                "push_key": self.alerts.push.key if self.alerts.push is not None else "",
                "mood": self.mood.name if getattr(self.args, "moods", False) else "",
                "excited": [int(round(self.mood.level * 100)), self.mood.word()] if getattr(self.args, "moods", False) else None,
                "party": [[k, m["title"], m["secs"], m["room"]] for k, m in moods.MODES.items()],
                "demo_gestures": getattr(self.args, "demo_gestures", False), "heard": self.heard, "listening": now < self.called_until,
                "work": self.work.status(), "roam": self.roam, "undock_soc": getattr(self.args, "undock_soc", UNDOCK_SOC),
                # why he stands: on the charger, told to stay there, lying down
                "pad": charging is True or self.dockrun is not None and self.dockrun.phase == "docked" and not self.off_pad, "stay": self.stay, "lying": bool(self.was_lying),
            }

    # ------------------------------------------------------------ dock (shadow)
    def _dock_shadow(self, now):
        """Show the same visual plan as the controller, without sending commands."""
        dr = self.dockrun
        active = dr is not None and dr.active()
        run = None if dr is None else {"phase": dr.phase, "active": active, "attempt": 1,
                                       "info": self.dock_info, "result": dr.result, "lidar_off": dr.lidar_off}
        out = {"on": self.dock_on or active, "shadow": self.dock_on, "run": run,
               "target_cm": round(dock40.TARGET_M * 100), "tag_id": 0}
        if not out["on"] or self.dock_sens is None:
            return out
        tags, err = self.dock_sens.latest(after=dr.started if active else 0.0)
        tag = None
        if tags:
            import dock
            tag = dict(tags[-1])
            tag["pose"] = [round(x, 3) for x in (dock.tag_view(tag) or ())[:3]]
        out.update(plan=dock40.plan(tags), err=err, tag=tag)
        return out

    def front_frames(self):
        """Front camera with the dock tag drawn on it, for the panel (MJPEG). None in simulation."""
        if getattr(self.args, "sim", False):
            return None
        return self._dock_sensors().frames()

    def both_frames(self, wide=False):
        """Front camera and the camera that looks up as one picture, for the app: tall, or wide for a phone held sideways. Without the second one: the front camera."""
        if self.cam is None:
            return self.front_frames()
        sensors = self._dock_sensors()
        with self.lock:
            if wide not in self.both:
                self.both[wide] = both.BothStream(sensors, self.cam.cam, both.WIDE if wide else both.TALL)
        return self.both[wide].frames()

    def view_json(self, wide=False):
        """Which direction is where in that picture, for the names in it. None: there was no picture yet."""
        s = self.both.get(wide)
        return s.both.layout if s is not None and s.both is not None else None

    def _dock_sensors(self):
        import dock
        with self.lock:
            if self.dock_sens is None:
                self.dock_sens = dock.DockSensors(self.robot, log=self.log)
            return self.dock_sens

    def _start_dock(self):
        """Start only from idle. Serialize admission with STOP and all posture commands."""
        if self.args.sim:
            return "No docking in simulation"
        why = self._cars_no(time.monotonic()) or self._car_at_charger()
        if why:
            return why
        sensors = self._dock_sensors()
        with self.cmd_lock:
            if self.dockrun is not None and self.dockrun.active():
                return "Already docking"
            if self.robot.remote_active() or self.auto or self.track or self.moving or time.monotonic() < self.busy_until:
                return "Stop other movement first"
            st = self.robot.state
            if (st is None or self.robot.age(self.robot.state_t) > 0.5 or not st.body_height >= 0.2
                    or self._sport_mode() in LYING_MODES):
                return "He is lying down. Stand him up first"
            if self.robot.charging() is not False:
                return "Already charging or battery data unavailable"
            if self.robot.age(self.robot._cloud_t) > 0.5:
                return "No fresh LiDAR"
            with self.lock:
                self.gen += 1
                gen = self.gen
            if not self.args.dry_run:
                code = self.robot.action("balancestand")
                if code != 0:
                    return "BalanceStand failed (%s)" % code
            if gen != self.gen or self.robot.remote_active():
                return "Docking cancelled"
            sensors.set_enabled(True)
            if self.disp is not None:
                self.disp.set_light(0, 0, 0)
            self.dock_info = "Starting"
            self.dockrun = dock40.DockRun(time.monotonic(), log=self.log)
            if self.home is not None and self.home.phase == "dock":
                self.dockrun.dir = self.home.side                      # look first where the code was
            self.dockrun.detour = self.pad.pose is not None and self.pose is not None and self.pose[3] == self.pad.src
            self.log("DOCK 40 cm started" + (" [dry-run]" if self.args.dry_run else ""))

    def _homeward(self):
        """On the way to the charger, not to a place somebody tapped."""
        return self.home is not None and self.home.active() and not isinstance(self.home, homing.Goto)

    def _go_to(self, x, y):
        """Walk to a place tapped on the map and stand there. -> error or None"""
        now = time.monotonic()
        if self._homeward() or self.leaving or any(q is not None and q.active() for q in (self.dockrun, self.measure)):
            return "He is busy with the charger. Wait or press STOP first"
        if self.robot.charging() is not False:
            return "He is on his charger. He has to get off first"
        why = self._cars_no(now)
        if why:
            return why
        if self._tricking() or self.sat:
            return TRICKING if self._tricking() else SITTING
        if self.view is None or self.pose is None or self.map_pending:
            return "No map position yet"
        if self.robot.remote_active() or now < self.busy_until:
            return "Stop other movement first"
        if not self._stands() or self._sport_mode() in LYING_MODES:
            return "He is lying down. Stand him up first"
        if self.heat.state == "hot":
            return "His legs are hot. Let him rest"
        if self.args.dry_run:
            return "DRY-RUN: nothing is sent to the robot"
        trip = homing.Goto(self.grid, self.gw, (x, y), self.pose[3], now, log=self.log)
        if not trip.reach(self.pose, now):
            return "He knows no way there"
        with self.cmd_lock:
            with self.lock:
                self.auto = self.track = False
                self.gen += 1
            self._send_stop(force=True)
            self.home = trip
        self.log("Walking to a place on the map, %.1f m away" % math.hypot(x - self.pose[0], y - self.pose[1]))
        return None

    def _go_home(self):
        """Return to the charger from anywhere on the map, then dock. Returns an error text or None."""
        if self._homeward() or self.dockrun is not None and self.dockrun.active():
            return "Already on its way"
        charging = self.robot.charging()
        if charging is not False:
            return "Already charging" if charging else "No battery data"
        why = self._cars_no(time.monotonic()) or self._car_at_charger()
        if why:
            return why
        if self.pad.pose is None:
            return ("Still finding my place on the old map. Let me wander a bit first." if self.finder is not None and self.finder.pad is not None
                    else "He does not know where his charger is yet. Drive him in front of it, then More, Dock from here")
        if self.view is None or self.pose is None or self.map_pending or self.pose[3] != self.pad.src:
            return "No map position yet"
        if self.robot.remote_active() or time.monotonic() < self.busy_until:
            return "Stop other movement first"
        st = self.robot.state
        if st is not None and (not st.body_height >= 0.2 or self._sport_mode() in LYING_MODES):
            return "He is lying down. Stand him up first"
        with self.cmd_lock:
            with self.lock:
                self.auto = self.track = False
                self.gen += 1
            self._send_stop()
            self.home = homing.Homing(self.grid, self.gw, self.pad, time.monotonic(), log=self.log)
        self.log("Going back to the charger")
        return None

    def _home_cancel(self, why):
        with self.cmd_lock:
            if self.home is None or not self.home.active():
                return
            with self.lock:
                self.gen += 1
            self.home.fail("Aborted: " + why)
            if why != "remote":
                self._send_stop(force=True)

    def _check_low_battery(self, auto, charging, now):
        soc = getattr(self.robot, "battery", None)
        if not auto or charging is not False or soc is None or soc > homing.LOW_SOC:
            self.low_since = None
            return
        if self.low_since is None:
            self.low_since = now
        if now - self.low_since >= min(10.0 * 2 ** self.low_tries, 300.0):     # longer after every trip that failed
            err = self._go_home()
            self.stay = False                  # its own idea: back to wandering when it is charged
            if err is None:
                self.work.extra = False        # asked to walk after hours: until the battery is low, not all night
            self.low_since = now + 50.0        # ask again in a minute if it could not start
            if err is None:
                self.low_tries = min(self.low_tries + 1, 6)
            self.log("Battery %d%%: " % soc + (err or "going back to the charger by itself"))

    # ------------------------------------------------------------ working hours
    def _check_work(self, charging, lying, busy, now):
        docked = lying and self.dockrun is not None and self.dockrun.phase == "docked" and not self.off_pad
        on = charging is True and lying or docked
        if not self.work.off():
            self.over_t = self.closed_err = None
        elif on:                                                   # at home, his day is over: he stays, whatever the battery or the current says
            self.closed_err = None
            if self.roam or self.leaving:
                with self.lock:
                    self.auto = self.roam = self.leaving = False
                    self.stay = True
                self.log("Working hours are over: he stays on the charger")
        self.over_t = (self.over_t or now) if self.work.off() else None
        if self.over_t is not None and self.faces is not None:     # the day is over: whoever nobody named is forgotten
            self.faces.new.clear()
        busy = busy or now - max(self.last_manual, self.last_remote) < 10.0      # somebody was driving just now
        busy = busy or self.rest is not None or self.heat.state == "hot"         # lying down to cool: that comes first
        busy = busy or self._wifi_busy() is not None                             # nobody could press STOP in the app
        busy = busy or self.args.dry_run or self.track or any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure, self.come, self.show, self.greet, self.play, self.trick))
        todo = self.work.step(now, self.roam, on, busy)
        if todo == "start":
            with self.lock:
                if self.work.held():                           # STOP came in between
                    return
                self.roam, self.stay = True, False             # _check_leave gets him off as soon as he is charged
            self.log("Working hours: he starts when he is charged")
        elif todo == "home":
            looking = self.auto and (self.home_wanted or self.finder is not None)
            if looking and now - self.over_t < 900.0:          # lost: he looks for his place first, then he goes home
                self.home_wanted = True
                return
            err = self.closed_err = self._go_home()
            if err is None:
                self.stay = True
                if self.work.held():                           # STOP came in between
                    self._home_cancel("STOP")
            else:                                              # no way home known: he does not walk on after hours
                with self.cmd_lock:
                    with self.lock:
                        self.auto = False
                        self.gen += 1
                    self._send_stop()
            self.log("Working hours are over: " + (err or "going to the charger"))

    # ------------------------------------------------------------ off the charger again
    def _check_leave(self, charging, lying, busy, now):
        """Charged: get off the pad and go on wandering. The charge current is gone although it is not full: off and dock again."""
        up = not lying and charging is False
        self.up_since = (self.up_since or now) if up else None
        if charging is True or self.dockrun is None or self.dockrun.phase != "docked":
            self.off_pad = False
        elif up and now - self.up_since > 3.0:
            self.off_pad = True
        if not self.roam or self.args.dry_run or any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure)):
            self.leave_since = self.lost_since = None
            return
        soc, limit = getattr(self.robot, "battery", None), getattr(self.args, "undock_soc", UNDOCK_SOC)
        dr = self.dockrun
        docked = dr is not None and dr.phase == "docked" and not self.off_pad
        if self.heat.state == "hot":
            return                                                # it is lying well where it is
        if self.leaving:
            if now >= self.leave_next and not busy:
                self._start_undock("Trying again", now)
            return
        full = not self.stay and lying and soc is not None and soc >= limit and (charging is True or docked)
        lost = lying and docked and charging is False and not full and soc is not None and soc < limit      # full: the charger switches the current off by itself
        self.leave_since = (self.leave_since or now) if full else None
        self.lost_since = (self.lost_since or now) if lost else None
        if busy:
            return
        if full and now - self.leave_since >= 10.0:
            self._start_undock("Charged to %d%%" % soc, now)
        elif lost and now - self.lost_since >= 60.0:
            self.log("The charge current is gone - getting up to dock again")
            self._start_undock("No charge current", now)

    def _get_off(self, sure):
        """The button: off the charger now, whatever the battery says. Returns an error text or None."""
        now, dr = time.monotonic(), self.dockrun
        if self.robot.remote_active():
            return "The remote is in use"
        if any(q is not None and q.active() for q in (self.home, dr, self.measure)) or now < self.busy_until:
            return "Stop other movement first"
        if self.robot.charging() is not True and not (dr is not None and dr.phase == "docked"):
            return "Neo is not on the charger"
        if self.args.dry_run:
            return "DRY-RUN: nothing is sent to the robot"
        why = self._cars_no(now, lying=True)
        if why:
            return why
        self._start_undock("Asked to", now, asked=True, sure=sure)

    def _start_undock(self, why, now, asked=False, sure=False):
        if self.cars.on and not asked:                 # he backs off it, and there he sees nothing: somebody has to look whether a car is there
            if not self.car_ask:
                self.car_ask = True
                self.log(why + ". Cars here: somebody has to look behind him, then tap Get off")
            self.leaving, self.leave_since, self.lost_since = False, None, None
            return
        self.car_ask = False
        self._dock_sensors()
        self._dock_action("lidar_on")
        with self.cmd_lock:
            with self.lock:
                if not self.roam and not asked:     # STOP came in between
                    return
                self.auto = False                   # on again when it is off the pad
                self.gen += 1
            self.leaving, self.leave_since, self.lost_since = True, None, None
            self.dockrun = undock.Undock(now, log=self.log, why=why, asked=asked, sure=sure)
        self._bark("bye")

    def _left(self, dr, now):
        if dr.phase == "left":
            self.leaving = False
            if dr.why == "No charge current":
                self.log(self._go_home() or "Docking again")
            with self.lock:
                if self.roam and not (self.home is not None and self.home.active()):
                    self.auto = True
        elif dr.result.startswith("Aborted") or dr.asked:
            self.leaving = False
        else:
            self.leave_next = now + 60.0
            dr.result += ". Next try in a minute"
            self.log(dr.result)
            self.dockrun = None

    # ------------------------------------------------------------ cars (cars.py)
    car_turn, car_turned = None, -1e9   # (direction to look in, since when, from where); when he last did that
    car_held, car_helpless = None, False    # (since when, x, y) he is about here on the way home; he has asked for help
    car_ask = False                   # he would like to get off the charger, but somebody has to look behind him first

    def _dock_frame(self):
        s = self.dock_sens
        return (s.raw, s.raw_at) if s is not None and s.enabled.is_set() else (None, 0.0)

    def _cars_no(self, now, lying=False):
        """Cars are expected here: why he does not walk by himself now, or None. lying: he looks when he stands."""
        c, eye = self.cars, self.car_eye
        if not c.on:
            return None
        if eye is None:
            return "Cars here, but his camera is off: he does not walk by himself"
        if not eye.ok:
            return "Cars here, but he cannot recognise cars (no object model): he does not walk by himself"
        if self.map_pending or c.old:
            return "Cars stand here and he does not know where he is. Drive him until he does"
        if lying:
            return None
        if self.view is None or self.pose is None:
            return "Cars here, but he has no map position"
        q = eye.car_look
        if q is None or now - q["t"] > cars.LOOK_OLD:
            return "Cars here: his front camera has not looked for cars just now"
        return None

    def _car_at_charger(self):
        return "A car is too close to the charger" if self.cars.on and self.pad.pose is not None and self.cars.covers(self.pad.pose) else None

    def _cars_watch(self, now, view, pose, obs, remote, lying):
        """Every step while cars are expected: new looks, and whether he is in a zone."""
        c, eye = self.cars, self.car_eye
        self.car_ask = self.car_ask and lying
        if eye is not None:
            eye.cars = True
        if self.dock_sens is not None:
            self.dock_sens.keep = True
        self.car_why = self._cars_no(now, lying)
        if view is None or pose is None or self.map_pending or pose[3:4] != (self.grid.src,):
            return
        if self.robot.remote_active() or now >= self.trick_until:
            c.tick(now, pose, self.robot.velocity())
        q = eye.car_look if eye is not None else None
        if q is not None and q["t"] > c.took and not c.busy and now - q["t"] < cars.LOOK_OLD:
            co, si, xy = math.cos(pose[2]), math.sin(pose[2]), np.asarray(obs.xy, float).reshape(-1, 2)
            xy = xy[np.hypot(xy[:, 0], xy[:, 1]) < 6.]
            pts = np.stack((pose[0] + co * xy[:, 0] - si * xy[:, 1], pose[1] + si * xy[:, 0] + co * xy[:, 1]), 1)
            c.busy = True

            def job():
                try:
                    c.take(q, self.grid, pts[::len(pts) // 1500 + 1])
                except Exception as e:  # noqa: BLE001  the cars he knows stay, but without new looks he must not walk
                    c.took = q["t"]
                    self.log("Cars: {!r}".format(e))
                    if eye is not None:
                        eye.car_look = None
                finally:
                    c.busy = False
            self._in_background(job)
        k = self.car_held
        if self.home is None or self.home.phase not in ("go", "explore") or k is None or math.hypot(pose[0] - k[1], pose[1] - k[2]) > .8:
            if self.car_held is not None and self.car_helpless:
                self.alerts.over("car help")
            self.car_held, self.car_helpless = (now, pose[0], pose[1]), False
        elif now - k[0] > 120. and not self.car_helpless:          # the ways between the cars are too narrow, or he cannot look where he has to go
            self.car_helpless = True
            if not self._homeward():
                self._home_cancel("the cars are in the way")
            else:
                self.log("On the way to the charger he does not get past the cars")
                self.alerts.add("car help", "Neo does not get past the cars to his charger. Walk him there with the remote", urgent=True)
        q = c.inside(pose)
        busy = [n for n, k in (("home", self.home), ("dock", self.dockrun), ("come", self.come), ("greet", self.greet), ("play", self.play), ("show", self.show), ("measure", self.measure))
                if k is not None and k.active()]
        if q is not None and not self.car_was and not lying:
            self.log("A car is closer than it may be (%.1f m, he wants %.1f m)%s" % (max(q[1], 0.), q[0].margin(), "" if remote else ": he stops"))
            self.alerts.add("car in", "Neo stands too close to a car (%.1f m). Look after him, best with the remote" % max(q[1], 0.), urgent=True)
        elif q is None and self.car_was:
            self.alerts.over("car in")
        self.car_was = q is not None and not lying
        if q is not None and not lying and self.leave is None and (busy or self.auto or self.track) and now - max(self.last_manual, self.last_remote) > self.args.resume_after:
            self._home_cancel("a car is too close")
            self._dock_abort("a car is too close")
            if self.measure is not None and self.measure.active():
                self.measure.fail("a car is too close")
                self._measure_end()
            with self.cmd_lock:
                with self.lock:
                    self.gen += 1                                  # ends whatever he was doing
                    self.leave_gen, self.play_want = self.gen, -1e9
                self._send_stop(force=True)
                self.leave = cars.Leave(now, c.steps)
            self._set_track(False, "a car is too close")
            self.gw.reset()
            self._bark("no")
        if "home" in busy or "dock" in busy and not isinstance(self.dockrun, undock.Undock):
            why = self._car_at_charger() if self.dockrun is None or self.dockrun.phase != "lie" else None
            if why:
                self._home_cancel(why)
                self._dock_abort(why)
                self.log(why)

    def _leave_step(self, gen, lying, obs, pose, now):
        """A zone turned up around him: stands, then back the way he came. He stops for good when that does not help."""
        lv = self.leave
        if gen != self.leave_gen or lying or pose is None:              # STOP, or somebody took over
            self.leave = None
            return "stop", "Standing beside a car", []
        cmd = lv.step(now, pose, self.cars.inside(pose, slack=-.05) is None)
        if lv.phase == "out":
            self.log("Far enough from the car again")
            self.leave = None
            self.gw.reset()
            return "stop", "Far enough from the car again", []
        if lv.phase == "stuck":
            self.alerts.add("car stuck", "Neo cannot get away from a car by himself. Walk him away with the remote", urgent=True)
            return "stop", "Too close to a car. Walk him away with the remote", []
        if cmd == "stop":
            return cmd, "A car is too close: he stops", []
        if not obs.has_lidar:
            return "stop", "Waiting for LiDAR", []
        if now - lv.moved > lv.LOOK_S:
            return self.cars.look_at(now, pose), "No way back: he looks at the car again", []
        return cmd, "Going back the way he came, away from a car", []

    def _cars_gate(self, cmd, state, pose, now, obs):
        """The last check of every walk command while cars are expected. It takes motion away, or turns him on the spot to look first. -> (command or "stop", note or None)"""
        c, alone = self.cars, state != "MANUAL"
        if alone and self._cars_no(now) is not None:
            return "stop", self._cars_no(now)
        if pose is None or self.view is None or self.map_pending:
            return cmd, "No map position: he does not know where the cars are" if c.list or c.old else None       # by joystick only: somebody drives him
        note = None
        if alone:
            v = math.hypot(cmd[0], cmd[1])
            if v > cars.SPEED:
                cmd = (cmd[0] * cars.SPEED / v, cmd[1] * cars.SPEED / v, cmd[2])
            at = self.car_eye.car_look["pose"][2]
            if cmd[0] > .02 and abs(math.remainder(at - pose[2], 2 * math.pi)) > cars.TURNED:
                cmd, note = (0., 0., cmd[2]), "looks for cars there first"
            elif (cmd[0] < -.02 or abs(cmd[1]) > .04) and c.unseen(now, pose, cmd, stood=self.leave.stood if self.leave is not None else None):
                if state in ("WANDER", "HOME") and self.car_turn is None and now > self.car_turned + 6.:       # else he would stand here for good
                    self.car_turn = pose[2] + math.atan2(cmd[1], cmd[0]), now, pose[2]
                cmd, note = (max(cmd[0], 0.), 0., cmd[2]), "has not looked for cars there lately"
            if self.car_turn is not None:                              # turns there and looks, then he may
                a, t, a0 = self.car_turn
                held = now - t > 1.5 and abs(math.remainder(pose[2] - a0, 2 * math.pi)) < .15      # caught on something: not now, and not again soon
                a = math.remainder(a - pose[2], 2 * math.pi)
                turn = (0., 0., math.copysign(.5, a))
                if state not in ("WANDER", "HOME") or abs(a) < .35 or now - t > 9. or held or check_cmd(self.view, pose, turn, obs.xy, margin=min(.05 - self.view.air, 0.))[0] != turn:      # on the spot he needs 5 cm of the extra air
                    self.car_turn, self.car_turned = None, now + 25. * held
                else:
                    cmd, note = turn, "looks for cars there first"
        if c.inside(pose, slack=-.10) is not None:                 # in a zone the map is full of obstacles and check_cmd() cannot tell a wall: once more without
            bare = self.grid.local(pose[0], pose[1], now, zones=False)
            cmd, more = check_cmd(bare, pose, cmd, obs.xy)
            note = more[0] if more else note
        cmd, more = c.guard(pose, cmd, back=self.leave is not None)
        return cmd if max(abs(v) for v in cmd) > 1e-3 else "stop", more or note

    def _cars_status(self):
        c = self.cars
        if not c.on:
            return {"on": False}
        q = c.nearest(self.pose) if self.pose is not None and self.view is not None else None
        return {"on": True, "n": sum(k.sure for k in c.list), "maybe": sum(not k.sure for k in c.list), "near": None if q is None else round(max(q[1], 0.), 1), "why": self.car_why}

    # ------------------------------------------------------------ dog life
    def _life_step(self, cam_snap, obs, view, pose, speed, now):
        lf = self.life
        people = bool(cam_snap is not None and cam_snap.get("persons"))
        soc = getattr(self.robot, "battery", None)
        awake = isinstance(soc, (int, float)) and soc <= life.WAKE_SOC
        if lf.now is None or now >= lf.until and lf.now == life.LINGER:
            lf.choose(now, self.mood.name, may_nap=not people and not awake)
            self.log("Life: " + lf.now)
        if lf.now == life.STROLL and not lf.whole:
            raw = lf.survey(now, self.grid, self.gw, view, pose, self.mood.speed(speed, self.args.max_speed) if getattr(self.args, "moods", False) else speed, self.robot.velocity())
            if raw is None:
                self.log("He has been everywhere he can get to (%.0f s, %d places left out)" % (now - lf.began, len(lf.left_out)))
                lf.begin(life.STROLL, now, self.mood.name)
                return "stop", "Thinking where to go", []
            lf.until = now + 15.0
            cmd, notes = (raw, []) if raw == "stop" else check_cmd(view, pose, raw, obs.xy, horizon=lf.look())
            return cmd, "Getting to know the place", notes
        if lf.now in (life.STROLL, life.NAP):                    # to a nap it walks first: to a quiet place by a wall
            v = self.mood.speed(speed, self.args.max_speed) if getattr(self.args, "moods", False) else speed
            if lf.explore and now < lf.until:                    # it knows no place to stroll to: see more of the room
                cmd, notes = check_cmd(view, pose, self.gw.step(view, pose, v, now, self.robot.velocity()), obs.xy)
                return cmd, "Looking around the room", notes
            raw = None if lf.explore else lf.stroll(now, self.grid, self.gw, view, pose, v, self.robot.velocity(), nap=lf.now == life.NAP)
            if raw is not None:
                if raw == "stop":
                    return "stop", "Thinking where to go", []
                cmd, notes = check_cmd(view, pose, raw, obs.xy, horizon=lf.look())
                return cmd, "Going for a nap" if lf.now == life.NAP else "Taking a stroll", notes
            if lf.now == life.NAP and life.NAP_ROOM[0] <= self._room() <= life.NAP_ROOM[1] + 0.15 and not people:
                self._rest_down(life.NAP, now, self.step_gen)
                return "stop", "Lying down", []
            if lf.now == life.NAP:
                lf.begin(life.LINGER, now, self.mood.name)
            elif lf.goal is None and not lf.explore:
                lf.explore = True
                self.gw.reset()
                return "stop", "Thinking where to go", []
            else:
                lf.choose(now, self.mood.name, may_nap=not people and not awake)
            self.log("Life: " + lf.now)
            return "stop", "Standing", []
        if lf.now == life.SIT:
            if awake or self._room() < life.NAP_ROOM[0]:
                lf.begin(life.LINGER, now, self.mood.name)
            else:
                self._rest_down(life.SIT, now, self.step_gen)
            return "stop", "Sitting down", []
        if now >= self.habit_t:                                  # standing about: small things every now and then
            self.habit_t = now + random.uniform(6.0, 16.0)
            if self._room() >= DANCE_ROOM:
                h = random.choice(["look around", "tilt the head", "look around"] + ["stretch"] * (self.heat.state == "ok"))
                self._start_show(h, moods.HABITS[h], now, self.step_gen)
        return "stop", "Standing and looking", []

    def _check_heat(self, now, lying, remote, joy_on, busy, auto):
        """Leg motors: warm - no tricks. Hot - it lies down where it is, before the Go2 switches its motors off by itself, and stays down
        until they are cool. Somebody who drives, and the last metre onto the charger, are not interrupted."""
        h, t = self.heat, self.robot.temps() if hasattr(self.robot, "temps") else None
        t = t if isinstance(t, (list, tuple)) else None
        dr = self.dockrun
        docking = dr is not None and dr.active()
        sank = (lying and not self.was_lying and not remote and not busy and not docking and self.rest is None and now - self.last_remote > 5.0
                and now - self.down_t > 8.0 and not (self.show is not None and self.show.active()) and not self._tricking() and self.sit is None and not self.sat)
        self.was_lying = lying
        err = self.robot.faults() if hasattr(self.robot, "faults") else None
        winding = isinstance(err, tuple) and isinstance(err[0], list) and any(isinstance(c, int) and c & 0x10 for c in err[0])       # the Go2 itself says so (motor error 0x10)
        new = h.update(now, t, sank, winding)
        if new is not None:
            self.log("Motors %s: %s %s deg C%s" % (new, h.name, h.max, ", and it went down by itself" if sank else ""))
        if h.state == "warm" and self.show is not None and self.show.active() and self.show.name == "party":
            self.log("Party over: the leg motors are warm")
            self._show_end(remote, stopped=False, now=now)
        if h.state != "hot" or lying or remote or joy_on or busy or docking or self.args.dry_run or now - max(self.last_manual, self.last_remote) < 3.0 or self.rest is not None or self._tricking():
            return                                                # on two legs: _trick_watch brings him down first, then he lies down
        going = self._homeward()
        if self.home is not None and self.home.active():
            self._home_cancel("motors are hot")
        if self.measure is not None and self.measure.active():
            self.measure.fail("motors are hot")
            self._measure_end()
        if self.come is not None and self.come.active():
            self._come_end("My legs are hot", ok=None)
        if self.greet is not None and self.greet.active():
            self._greet_end(now)
        if self.play is not None and self.play.active():
            self._play_end(now, "hot")
        if self.show is not None and self.show.active():
            self._show_end(False, stopped=True, now=now)
        self._set_track(False, "motors are hot")
        with self.lock:
            self.gen += 1
            auto = self.auto = auto or going and self.roam
        if auto:                                                  # a nap: _rest_step gets it up again when they are cool
            self.home_wanted = self.home_wanted or going
            self._rest_down(life.NAP, now)
            return
        with self.cmd_lock:
            self._send_stop(force=True)
            self._level()
            self.down_t = now
            self.robot.action("standdown")
        with self.lock:
            self.busy_until, self.busy_name = now + 3.0, "Lying down"

    def _too_hot(self):
        return "His legs are hot. Let him lie and cool down" if self.heat.state == "hot" else None

    def _rest_down(self, kind, now, gen=None):
        """gen: not when STOP came since then. Without it (his legs are hot) he lies down in any case."""
        if self.args.dry_run:
            self.life.begin(life.LINGER, now)
            return
        with self.cmd_lock:
            if gen is not None and self.gen != gen:
                return
            self._send_stop(force=True)
            self._level()
            self.down_t = now
            code = self.robot.action(life.Rest.DOWN[kind])
        if code != 0:
            self.log("The robot did not accept '%s' (code %s)" % (life.Rest.DOWN[kind], code))
            self.life.begin(life.LINGER, now)
            return
        self.life.until = now + random.uniform(*life.SECONDS[kind])
        self.life.nap_t = self.life.until if kind == life.NAP else self.life.nap_t
        self.rest, self.sat = life.Rest(kind, now, self.life.until), False
        self._bark("yawn" if kind == life.NAP else "sit")

    def _rest_check(self, auto, lying, remote, joy_on, charging, dr_docked, st, now):
        if self.rest is not None and not auto:
            self.rest = self.pending = None                      # STOP or wandering off: it stays as it is
        elif self.rest is not None and (remote or joy_on):
            self.rest.until = now + 3.0                          # somebody took it: after that it gets up again
        elif (self.rest is None and auto and lying and getattr(self.args, "life", False) and charging is False and not dr_docked
              and not remote and not joy_on and now - self.last_remote > 3.0 and now >= self.busy_until and not self.args.dry_run
              and not (self.dockrun is not None and self.dockrun.active()) and not (self.show is not None and self.show.active()) and not self._tricking() and self.sit is None and not self.sat
              and st is not None and max(abs(float(st.imu_state.rpy[0])), abs(float(st.imu_state.rpy[1]))) < 0.5):
            self.rest = life.Rest(life.NAP, now, now)            # it lies on the floor and should live: get up

    def _rest_step(self, cam_snap, gen, now):
        r = self.rest
        soc = getattr(self.robot, "battery", None)
        someone = r.notice(now, self._guests(cam_snap, "maybe") if cam_snap is not None else [])
        wake = (now < self.hold_until or self.pending is not None or isinstance(soc, (int, float)) and soc < life.WAKE_SOC
                or someone and now - self.spot.last > self.spot.AGAIN_S)
        if self.heat.state == "hot":
            wake, r.until = False, max(r.until, now + 1.0)         # whoever comes or calls: it stays down
        with self.cmd_lock:
            if self.gen != gen:
                return
            act = r.step(now, wake)
            if act not in (None, "over"):
                self.robot.action(act)
        if act == "over":
            self.rest = None
            self.life.begin(life.LINGER, now, self.mood.name)
            todo, self.pending = self.pending, None
            if todo is not None:
                threading.Thread(target=self._command, args=todo, daemon=True).start()

    # ------------------------------------------------------------ alerts
    def _check_codes(self, d):
        """Every error code goes to the app: refused commands, motors, LiDAR, battery, dispenser."""
        rb = self.robot
        no = rb.take_refused() if hasattr(rb, "take_refused") else None
        for name, code in no if isinstance(no, list) else ():
            if name == "stop" and code == -1:                # lying or just getting up it has nothing to stop: seen 2026-12-23
                v = rb.velocity()
                if not self._stands() or isinstance(v, tuple) and math.hypot(*v[:2]) < 0.1 and abs(v[2]) < 0.2:
                    self.log("Go2 did not take a stop, it stands or lies still anyway")
                    continue
            self.alerts.add("code:%s:%s" % (name, code), faults.refused(name, code), False)
        f = rb.faults() if hasattr(rb, "faults") else None
        on = faults.active(*f) if isinstance(f, tuple) else {}
        for kind in set(self.faults_on) - set(on):
            self.log("Over: " + self.faults_on[kind])
            self.alerts.over(kind)
        for kind, text in on.items():
            self.alerts.add(kind, text, urgent=not kind.startswith("lidar"))
        self.faults_on = on
        n, why = d.get("failed") or 0, (d.get("last") or {}).get("result")
        if n > self.card_fails and why not in ("empty", "no_card_out"):       # those two have their own alert
            self.alerts.over("card:%s" % why)
            self.alerts.add("card:%s" % why, "No card: %s (%s)" % (faults.CARD.get(why, "error in the dispenser"), why), False)
        self.card_fails = n

    def _check_alerts(self, now, obs, charging, lying, st):
        """Once a second: what a person has to do something about, after it lasted for a while."""
        soc = getattr(self.robot, "battery", None)
        soc = soc if isinstance(soc, (int, float)) else None
        d = self.disp.status() if self.disp is not None else None
        d = d if isinstance(d, dict) else {}
        dev = d.get("device") or {}
        try:
            self._check_codes(d)
        except Exception as e:  # noqa: BLE001  only messages: they must never stop the robot
            self.alerts.add("codes", "Error codes cannot be read: %s" % repr(e)[:120], False)
        cam = self.cam.status() if self.cam is not None and hasattr(self.cam, "status") else None
        cam_err = cam.get("error") if isinstance(cam, dict) else None
        sound = self.audio.status() if self.audio is not None else None
        sound_err = sound.get("error") if isinstance(sound, dict) else None
        mode = str(self.motion_mode or "")
        rpy = getattr(getattr(st, "imu_state", None), "rpy", None)
        try:
            fell = rpy is not None and max(abs(float(rpy[0])), abs(float(rpy[1]))) > 1.0 and now >= self.trick_until      # Heart: on its hind legs
        except (TypeError, ValueError, IndexError):
            fell = False
        code = getattr(st, "error_code", None)                    # 2000 and more: standing up or down, a trick - also from the remote (2011, 2026-12-23)
        trick = isinstance(code, int) and 2000 <= code < 3000
        home = self.home if not isinstance(self.home, homing.Goto) else None
        near = self.cars.nearest(self.pose) if self.cars.on and self.pose is not None and self.view is not None and not lying else None
        for kind, bad, secs, urgent, text in (
                ("fell", fell, 15 if trick else 2, True, "Neo fell over"),
                ("hot", self.heat.state == "hot", 0, True, "His legs are hot, so he lies down. He needs at least 5 minutes"),
                ("warm", self.heat.state == "warm", 0, False, "His legs are getting warm: no tricks until they cool down"),
                ("battery", soc is not None and soc <= 15 and charging is False, 20, True, "Battery %s%%: %s" % (soc, "he is on his way to the charger" if home is not None and home.active() else "tap Charge or carry him to the charger")),
                ("home", home is not None and home.phase in ("wait", "failed") and charging is not True
                 and not str(home.result).startswith("Aborted"), 60, True, "He cannot reach his charger. Clear the way, then tap Charge"),
                ("closing", self.closed_err is not None, 0, True, "Working hours are over, but Neo is not on his charger: %s" % self.closed_err),
                ("no temps", self.roam and not (hasattr(self.robot, "temps") and self.robot.temps() is not None), 10, False, "He cannot feel how warm his legs are. Restart him if this stays"),
                ("leaving", self.leaving and self.leave_next > now and self.dockrun is None, 1, True, "Something is behind him. Clear 1.5 m so he can get off the charger"),
                ("lidar", self.roam and not obs.has_lidar and not lying, 15, True, "He cannot see around him, so he stands still. Restart him if this stays"),
                ("empty", dev.get("cards_available") is False, 5, False, "No cards left. Fill the dispenser"),
                ("jam", (d.get("last") or {}).get("result") == "no_card_out", 1, False, "A card is stuck. Open the dispenser and take it out"),
                ("cards", d.get("online") is False, 60, False, "The card dispenser does not answer. Is it switched on and in the Wi-Fi?"),
                ("cam", bool(cam_err), 10, False, "Depth camera: %s" % cam_err),
                ("sound", bool(sound_err), 3, False, "Speaker: %s" % sound_err),
                ("mode", mode.startswith("error:"), 20, True, "He cannot walk now. Restart him if this stays (motion service: %s)" % mode[6:].strip()),
                ("car near", near is not None and near[2] < cars.NEAR_M, 0, False, "Neo is close to a car"),
                ("car eye", self.cars.on and self.car_why is not None and (self.roam or home is not None and home.active()), 8, True, str(self.car_why)),
                ("car behind", self.cars.on and self.car_ask and charging is not False, 0, False, "Neo wants to leave the charger. Look whether a car stands behind him, then tap Get off"),
                ("stt", self.links is not None and self.links.state.get("stt") is False, 60, False, "He does not understand speech now. Use the buttons in the app")):
            if not bad:
                if self.alert_since.pop(kind, None) is not None:
                    self.alerts.over(kind)
            elif now - self.alert_since.setdefault(kind, now) >= secs:
                self.alerts.add(kind, text, urgent)

    # ------------------------------------------------------------ party mode and idle habits
    def _room(self):
        v, p = self.view, self.pose
        return 0.0 if v is None or p is None else float(v.dist_at(np.array(p[0]), np.array(p[1])))

    def _beside(self):
        """m free around his body where he stands: for what he does with his feet on the spot. _room() counts from his middle, all around."""
        v, p = self.view, self.pose
        if v is None or p is None:
            return 0.0
        x = np.linspace(HALF_W - 0.39, 0.33 - HALF_W, 5)         # his middle line: body and legs reach from -0.39 to 0.33 (gridnav.FOOTPRINT)
        return float(np.min(v.dist_at(p[0] + x * math.cos(p[2]), p[1] + x * math.sin(p[2])))) - HALF_W

    def _start_show(self, name, steps, now, gen=None):
        self.show = moods.Show(now, name, steps)
        self.show_gen = self.gen if gen is None else gen
        self.log("Party!" if name == "party" else name if name.startswith("Gesture") else "Idle: " + name)

    # ------------------------------------------------------------ tricks by himself, standing on two legs (tricks.py)
    def _tricking(self, began=False):
        t = self.trick
        return t is not None and (t.began() if began else t.active())

    def _own_trick(self, cam_snap, obs, now):
        """On a stroll, now and then. -> True when one begins."""
        c = self.tricks
        if (not self.trick_set.on or self.life.now != life.STROLL or cam_snap is None or cam_snap.get("persons") or cam_snap.get("people")
                or self.pending is not None or now < max(self.called_until, self.hold_until, self.play_want)):
            c.people(now)                                        # somebody is there or waits for him
            return False
        if self.gw.stuck_acc != 0.0:                             # he hesitates: not now, but that is not somebody walking by (8 s)
            c.seen_t = max(c.seen_t, now - c.ALONE_S + 2.0)
            return False
        def may(k):
            return (self._no_trick(k, cam_snap, True, obs, now) is None if k in tricks.KINDS
                    else self.heat.state == "ok" and self._room() >= DANCE_ROOM and not self.args.dry_run)
        k = c.pick(now, self.trick_set.may("legs") if self.trick_set.legs else [], may)
        if k is None:
            return False
        if k in tricks.SMALL:
            self._start_show(k, tricks.SMALL[k], now, self.step_gen)
        else:
            self.trick, self.trick_gen = tricks.Trick(now, k), self.step_gen
        return True

    def _try_trick(self, name):
        """The buttons in the app: each big one once, somebody watches. -> error or None. The conditions are checked in step()."""
        now, k = time.monotonic(), tricks.TRY.get(name)
        if k is None:
            return "Unknown trick"
        if self.auto or self.track or self.roam:
            return "Press STOP first, so that he stands still"
        if any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure, self.come, self.show, self.greet, self.play, self.trick)) or self.leaving or self.rest is not None:
            return "He is busy. Press STOP first"
        if self.robot.remote_active() or now < self.busy_until:
            return "Stop other movement first"
        if not self._stands() or self._sport_mode() in LYING_MODES:
            return "He is lying down. Stand him up first"
        if self.args.dry_run:
            return "DRY-RUN: nothing is sent to the robot"
        if self._by_charger(tricks.CHARGER_M):
            return self._by_charger(tricks.CHARGER_M)
        with self.cmd_lock:
            with self.lock:
                self.gen += 1
                self.trick_gen = self.gen
            self._send_stop(force=True)
            self._level()
            self.trick, self.trick_note = tricks.Trick(now, k, asked=True), ""
            self.trick_n += 1
        return None

    def _by_charger(self, least):
        p, pad = self.pose, self.pad.pose
        d = math.hypot(p[0] - pad[0], p[1] - pad[1]) if pad is not None and p is not None and p[3:4] == (self.pad.src,) else 9.0
        return "He is %.1f m from his charger and needs %.1f m. Drive him further away first" % (d, least) if d < least else None

    def _no_trick(self, name, cam_snap, cam_ok, obs, now, during=False, asked=False, stroll=False):
        """Why he does not do one of tricks.KINDS now, or has to end it. None: nothing against it. stroll: he walks about in this gait.
        during: on two legs LiDAR and cameras look elsewhere, so then only what still means something."""
        k, h, soc, p, pad = tricks.KINDS[name], self.heat, getattr(self.robot, "battery", None), self.pose, self.pad.pose
        st = self.robot.state
        t = self.robot.temps() if hasattr(self.robot, "temps") else None
        if st is None or hasattr(self.robot, "state_t") and self.robot.age(self.robot.state_t) > tricks.FRESH_S:
            return "no data from his balance sensor"
        if self.args.dry_run or not (getattr(self.args, "sim", False) or self.motion_mode == "mcf"):
            return "his motion service is not ready for it (%s)" % self.motion_mode
        if self.cars.on:
            return "there are cars here"
        if not obs.has_lidar:
            return "no fresh LiDAR"
        if not isinstance(t, (list, tuple)) or len(t) < 12 or h.over is None:
            return "the temperature of his legs is not known"
        if h.state != "ok" or h.over > -(tricks.HEATING if during else tricks.COOL) or any(t[i] > h.limit - (tricks.HEATING if during else tricks.COOL_LOADED) for i in k.loaded):
            return "his legs are not cool enough (%s %s deg C)" % (h.name, h.max)
        if self.faults_on:
            return "he reports a fault"
        if not isinstance(soc, (int, float)) or soc < k.soc - 5 * (during and not stroll) or self.robot.charging() is not False:
            return "battery"
        if self.cam is None or not self.cam.can_track():
            if not asked:                                        # the person who asked looks around instead
                return "his camera does not see people"
        elif not cam_ok or cam_snap is None:
            return "no fresh camera picture"
        if cam_snap is not None and any(q[1] is None or q[1] < k.people for q in cam_snap.get("persons") or []):
            return "somebody is near"
        if during and k.blind:
            return None
        if self.view is None or p is None or self.map_pending or self.finder is not None or p[3:4] != (self.grid.src,):
            return "he does not know where he is"
        if during and not stroll:
            at = self.trick_at
            away = math.hypot(p[0] - at[0], p[1] - at[1]) if at is not None and at[3:4] == p[3:4] else 9.0
            return "he moved %.2f m" % away if away > k.away else "not enough room" if self._room() < tricks.CROSS_ROOM else None
        if self._by_charger(tricks.CHARGER_M):
            return self._by_charger(tricks.CHARGER_M)
        if stroll:                                               # a little more to begin than to go on: no switching back and forth
            v, sent = self.robot.velocity(), self.gw.sent
            if during and (v is None or math.hypot(*v[:2]) > max(math.hypot(*sent[:2]), 0.3) + 0.4):
                return "he runs faster than told"
            if self.disp is not None and self.disp.status().get("phase") not in ("idle", None):
                return "a card is under way"
            return "less than %.1f m free around him" % k.free if self._room() < k.free + 0.2 * (not during) or tricks.crowded(obs.xy, k.free) else None
        near = k.blind and tricks.too_near(self.raw_pts, obs.ground_z, k.free, ROBOT_HALF_LEN, ROBOT_HALF_W)
        if near or self._room() < k.free or tricks.crowded(obs.xy, k.free):
            return "less than %.1f m free around him" % k.free
        if tricks.seen_part(self.view, p[0], p[1], k.free) < tricks.KNOWN:
            return "he has not seen all of the floor around him"
        if (k.walk or name == tricks.POUNCE) and not tricks.way_ahead(self.view, p, self.raw_pts, obs.ground_z, ROBOT_HALF_LEN):
            return "less than %.1f m free in front of him" % tricks.AHEAD_M
        return None

    def _trick_watch(self, cam_snap, cam_ok, obs, remote, joy_on, other, now):
        """Every step while a trick is on, also with the remote in use and after STOP: he has to come down."""
        t = self.trick
        if t is None or not t.active():
            return
        why = ("remote" if remote else "STOP" if self.gen != self.trick_gen else "joystick" if joy_on else "something else to do" if other or now < self.hold_until
               or self.home is not None and self.home.active() or not t.asked and not (self.auto and self.trick_set.allows(t.name))
               else None if t.kind.once and t.phase == "on"                       # in the air: nothing ends it, and he comes closer to people by leaping
               else self._no_trick(t.name, cam_snap, cam_ok, obs, now, during=t.phase == "on", asked=t.asked))
        st, v = self.robot.state, self.robot.velocity()
        fresh = st is not None and not (hasattr(self.robot, "state_t") and self.robot.age(self.robot.state_t) > tricks.FRESH_S)
        try:
            lean = tricks.tilt(st.imu_state.rpy) if fresh else None
        except (AttributeError, TypeError, ValueError, IndexError):
            lean = None
        up = lean is not None and st.body_height >= tricks.NORMAL_H
        still = up and lean[0] < tricks.FLAT and isinstance(v, tuple) and math.hypot(*v[:2]) < 0.06 and abs(v[2]) < 0.1 and not self.moving
        for what in t.step(now, why, still, lean, up and lean[0] < tricks.NORMAL, remote):
            self._trick_send(t, what, now)
        if t.kind.blind and t.began():
            self.trick_until = max(self.trick_until, now + 1.0)                 # on two legs: the map stays as it was
        if not t.active():
            self._trick_over(t, now)

    def _trick_send(self, t, what, now):
        with self.cmd_lock:
            if what == "on":
                if self.gen != self.trick_gen:                   # STOP in the middle of this step
                    t.phase, t.why = "over", "STOP"
                    return
                self._level()
                self.trick_at = self.pose
                if t.kind.blind:
                    self.trick_until = now + 1.0
                code = self.robot.action(t.kind.on)
                self.log("Trick: %s, motors %s" % (t.name, self.robot.temps()))
                if code != 0:
                    if t.kind.off:
                        self.robot.action(t.kind.off)
                    t.end("he did not accept it (code %s)" % code, now)
                return
            code = self.robot.action(t.kind.off if what == "off" else "balancestand")          # no motion: it ends one. So also after STOP
            if what == "off" and t.kind.walk:
                self._send_stop(force=True)
        if what == "off":
            self.log("Trick ends: %s (leaned %.0f deg, motors %s)" % (t.why, math.degrees(t.most), self.robot.temps()))
        if code != 0:
            self.log("The robot did not accept '%s' (code %s)" % (t.kind.off if what == "off" else "balancestand", code))

    def _trick_over(self, t, now):
        self.tricks.people(now)
        if t.result is None:
            self.trick_note = "Not done: " + t.why
        elif t.result == "ok":
            self.trick_note = "Went well" if t.good() else "Ended early: " + t.why
            if t.good() and t.asked and t.name not in self.trick_set.tried:
                if self.cam is None:
                    self.trick_note = "Went well, but without the camera on his back. Try again with it"
                else:
                    self._keep_tricks(tried=self.trick_set.tried + [t.name])
        else:
            self.trick_note = "He did not come back to normal standing"
            with self.cmd_lock:
                with self.lock:
                    self.auto = self.roam = False
                    self.work.pause()                            # as after STOP: the working hours do not start him either
                    self.gen += 1
                self._send_stop(force=True)
            self._keep_tricks(on=False, **dict.fromkeys(tricks.GROUPS, False), tried=[k for k in self.trick_set.tried if k != t.name])
            self.alerts.add("trick", "Neo does not stand normally after a trick (%s). He stays where he is, tricks are off. Look at him, then Stand up" % t.name, urgent=True)
        self.log("Trick over: %s. %s" % (t.name, self.trick_note))

    def _keep_tricks(self, **new):
        try:
            self.trick_set.save(**new)
        except OSError as e:                                     # disk full: it counts until the next start
            self.log("The trick switches could not be saved: {!r}".format(e))

    def _tricks_json(self):
        s = self.trick_set
        return dict({n: getattr(s, n) for n in s.NAMES}, tried=[k for k, v in tricks.TRY.items() if v in s.tried], now=self.trick.info() if self._tricking() else "",
                    note=self.trick_note, n=self.trick_n, gait=self.gait.now or "")

    # ------------------------------------------------------------ two open hands, livelier gaits, sitting down to see a face
    def _hands_out(self, cam_snap, obs, now):
        """Somebody holds two open hands out to him: he leaps towards them when there is room for that, else a play bow. -> True when he answers."""
        s = self.trick_set
        if cam_snap is None or not (s.on or s.pounce) or not self.open_hands.look(now, cam_snap.get("hands")) or now - self.bow_t < tricks.Bow.AGAIN_S:
            return False
        who = self._guest(cam_snap)
        if who is None or who[1] is None or abs(who[0]) > play.ASIDE or self.heat.state != "ok" or self.args.dry_run:
            return False
        self.bow_t = now
        why = self._no_trick(tricks.POUNCE, cam_snap, True, obs, now) if s.allows(tricks.POUNCE) else "switched off"
        if why is None:
            self.trick, self.trick_gen = tricks.Trick(now, tricks.POUNCE), self.step_gen
            return True
        self.log("Two open hands: a bow, no leap (%s)" % why)
        self._start_show("play bow", tricks.Bow.STEPS, now, self.step_gen)
        self.show.asked = True                                   # the person in front of him does not end it
        return True

    def _hands_coming(self, now):
        """Two open hands are held out, but not for a second yet: the greeting waits that long."""
        since = self.open_hands.since
        return since is not None and now - since < 1.5 and now - self.bow_t >= tricks.Bow.AGAIN_S

    def _walk_style(self, cmd, state, cam_snap, obs, now):
        """The gait for this step. Only on a stroll, never while something else goes on. -> the command, "stop" while he changes back."""
        g, s = self.gait, self.trick_set
        if g.now is None and not s.gaits:
            return cmd
        stroll = state == "LIFE" and self.life.now == life.STROLL and isinstance(cmd, tuple)
        self.no_gait = "something else to do"

        def suits(run):
            if stroll:
                self.no_gait = self._no_trick(g.now if run else tricks.JUMP, cam_snap, cam_snap is not None, obs, now, during=run, stroll=True)
            return stroll and self.no_gait is None
        level = getattr(self.mood, "level", 0.0)
        want = g.pick(now, level, s.may("gaits") if s.gaits else [], suits)
        if want == g.now:
            return "stop" if want is None and isinstance(cmd, tuple) and now - g.off_t < 1.0 else cmd
        if g.now is not None:
            self.log("Normal walk again: %s, excitement %.2f" % (self.no_gait or "calmer", level))
            with self.cmd_lock:
                self.robot.action(tricks.KINDS[g.now].off)       # also with the remote in use: it is no motion, it ends one
                g.now, g.off_t = None, now
            return cmd if cmd is None else "stop"
        with self.cmd_lock:
            if self.gen != self.step_gen:                        # STOP in the middle of this step
                return cmd
            code = self.robot.action(tricks.KINDS[want].on)
            if code == 0:
                g.now = want
            else:
                self.robot.action(tricks.KINDS[want].off)
                g.off_t = now + 60.0
        self.log("Gait: %s, excitement %.2f (code %s)" % (want, level, code))
        return cmd

    def _sit_down(self, gr, who, cam_snap, now):
        """In the middle of a greeting: one person close by whose face the camera does not get. -> True when he sits down."""
        if not self.trick_set.sit or gr.phase not in ("check", "look") or gr.phase == "check" and who != "unclear" or gr.sat or gr.asked or gr.quiet or self.faces is None or cam_snap is None or isinstance(who, tuple) or who == "new":
            return False
        there, near = cam_snap.get("persons") or [], self._guest(cam_snap)
        if (len(there) != 1 or near is None or near[1] is None or not greet.Sit.NEAR_M <= near[1] <= greet.Sit.FAR_M or self.heat.state != "ok" or self.args.dry_run
                or self._room() < PAW_ROOM or not (who == "unclear" or greet.Sit.out_of_sight(gr.camera_up, near[1]))):
            return False
        gr.sat = True
        with self.cmd_lock:
            if self.gen != self.greet_gen:
                return False
            self._send_stop(force=True)
            self._level()
            self.down_t, code = now, self.robot.action("sitdown")
        if code != 0:
            self.log("The robot did not accept 'sitdown' (code %s)" % code)
            return False
        self.sit = greet.Sit(now)
        self.log("Sitting down to see the face")
        return True

    def _sit_step(self, gr, who, cam_snap, now):
        close = cam_snap is not None and any(q[1] is not None and q[1] < greet.Sit.CLOSE_M for q in cam_snap.get("persons") or [])
        act = self.sit.step(now, close, isinstance(who, tuple) or who == "new", who == "unclear")
        if act == "ask":
            self.faces.ask()
        elif act is not None:
            with self.cmd_lock:
                if self.gen != self.greet_gen:
                    return                                       # STOP: the next step ends the greeting
                self.down_t = now
                self.robot.action(act)
        if self.sit.phase == "over":
            self.sit = None
            gr.since = now - gr.LOOK_S * (gr.phase == "look")    # he has said hello long ago: on with the greeting. Not yet: what he saw decides

    def _get_up(self, gen, now):
        """He was left sitting, now he has to walk. -> True: busy."""
        with self.cmd_lock:
            if self.gen != gen:
                return False
            self.sat, self.down_t = False, now
            with self.lock:
                self.busy_until, self.busy_name = now + 4.0, "Getting up"
            self.balance_t = now + greet.Sit.RISE_S, self.gen
            self.robot.action("situp")
        return True

    def _start_gesture(self, name):
        if name not in moods.GESTURES:
            return "Unknown gesture"
        return self._start_asked("Gesture: " + name, moods.GESTURES[name], DANCE_ROOM)

    def _start_party(self, mode="classic"):
        if mode not in moods.MODES:
            return "Unknown party"
        err = self._start_asked("party", moods.party_steps(mode, getattr(self.args, "demo_gestures", False)), moods.MODES[mode]["room"], mode)
        if err is None:
            self.mood.excite("party")
        return err

    def _start_asked(self, name, steps, room, mode=None):
        """A party or a gesture somebody asked for in the app or by voice."""
        now = time.monotonic()
        if self.show is not None and self.show.active() and self.show.name == name and name.startswith("Gesture"):
            return "He is doing that already"                 # pressed twice: sitting down again while he sits down, he refused, and the getting up too
        if self._tricking() or self.sat:
            return TRICKING if self._tricking() else SITTING
        if any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure, self.come)):
            return "Busy"
        if self.robot.remote_active() or now < self.busy_until:
            return "Stop other movement first"
        st = self.robot.state
        if st is not None and not st.body_height >= 0.2 or self._sport_mode() in LYING_MODES:
            return "He is lying down. Stand him up first"
        if self.cars.on and name == "party":
            return CARS_NO
        if self._room() < room:
            return "Not enough room here. He needs %.1f m free all around him" % room
        if self.args.dry_run:
            return "DRY-RUN: nothing is sent to the robot"
        with self.cmd_lock:
            with self.lock:
                self.gen += 1
            self._send_stop(force=True)
            self._start_show(name, steps, now)
            self.show.asked, self.show.mode = True, mode
        return None

    def _cross_off(self):
        if self.cross_at is not None:
            self.cross_at = None
            if self.robot.action("crossstep_off") not in (0, None) and not self.args.dry_run:
                self._send_stop(force=True)                  # asks for it again (robot_io.stop)

    def _cross_watch(self, sh, now):
        """He steps on the spot by himself: nobody checks a speed. So watch the place and the room."""
        p, at = self.pose, self.cross_at
        away = math.hypot(p[0] - at[0], p[1] - at[1]) if p is not None and p[3:4] == at[3:4] else None
        if away is None or away > CROSS_AWAY or self._room() < CROSS_ROOM:
            self.log("Cross step ended early: " + ("no position" if away is None else "moved %.2f m, %.2f m of room" % (away, self._room())))
            sh.skip(now)

    def _show_step(self, sh, gen, now):
        if self.cross_at is not None:
            self._cross_watch(sh, now)
        rpy = getattr(getattr(self.robot.state, "imu_state", None), "rpy", None)
        if rpy is not None and self.body_on and sh.posing() and sh.name.startswith(("Gesture", "party")):      # not in his own dance: there he stands up, and the log said "leaned 173 deg"
            sh.felt([float(v) for v in rpy])
        colour = sh.light(now)
        if colour is not None and self.lights is not None:
            self.lights.show(*colour)
        if self.body_want is not None and self._poising(now):
            sh.until = now + sh.secs                             # the pose has its full time once he can take it
            if max(map(abs, self.body_want)) > 0.25:
                self.trick_until = max(self.trick_until, sh.until + 0.5)
        for kind, what in sh.step(now):
            with self.cmd_lock:
                self._cross_off()                        # whatever comes next
            if kind == "sound" and what == "party":
                self._music(now, sum(q[2] for q in sh.steps if len(q) > 2))
            elif kind == "sound":
                self._bark(what)
            elif kind == "body":
                if max(map(abs, what)) > 0.25:
                    self.trick_until = max(self.trick_until, sh.until + 0.5)      # leaning that far the LiDAR sees the floor as a wall
                self._lean(what, now)
            elif kind == "cross":
                with self.cmd_lock:
                    if self.gen != gen or self.args.dry_run:
                        return
                    self._level()
                    if self.pose is None or self._room() < DANCE_ROOM:
                        self.log("No cross step: not enough room")
                        sh.skip(now)
                        continue
                    self.cross_at, code = self.pose, self.robot.action("crossstep")
                    if code != 0:
                        self._cross_off()
                        self.log("The robot did not accept the cross step (code %s)" % code)
                        sh.skip(now)
            else:
                with self.cmd_lock:
                    if self.gen != gen or self.args.dry_run:
                        return
                    self._level()
                    if what in ROOMY and self._room() < moods.READY_ROOM:
                        self.log("No '%s': not enough room" % what)
                        sh.skip(now)
                        continue
                    if what in TRICKS:
                        self.trick_until = sh.until + 0.5
                    code = self.robot.action(what)
                if code != 0:
                    self.trick_until = 0.0
                    self.log("The robot did not accept '%s' (code %s)" % (what, code))
                    sh.skip(now)
        self._lean(None, now)
        if not sh.active():
            self._cross_off()
            self._level()
            if sh.name == "party":
                self._music_off()
                self._bark("happy")
            if any(sh.asked_lean) and any(sh.lean):
                self.log("%s: leaned %s deg, asked for %s (side, nose, turn)" % (sh.name, *("/".join("%.0f" % math.degrees(v) for v in q) for q in (sh.lean, sh.asked_lean))))

    def _show_end(self, remote, stopped, now):
        """Interrupted. True while it still has to get up from sitting. After STOP it stays as it is."""
        sh, self.show = self.show, None
        sh.end()
        if sh.name == "party":
            self._music_off()
        self.trick_until = 0.0
        self._cross_off()                                    # also when the remote took over: it is no motion, it ends one
        self._level(remote or stopped and (sh.name != "party" or now < self.busy_until))            # an action (sit) is no STOP; after STOP he stands straight, not leaning far over
        if not sh.sitting or remote or stopped or self.args.dry_run:
            return False
        with self.lock:
            self.busy_until, self.busy_name = now + 3.0, "Getting up"
        self.robot.action("situp")
        return True

    # ------------------------------------------------------------ meeting people
    @staticmethod
    def _guests(cam_snap, key="guests"):
        """The people to greet. Robots and dummies are not among them (robots.py), but they stay in "persons": he is careful with them all the same."""
        return cam_snap.get(key, cam_snap.get("persons")) or []

    @staticmethod
    def _guest(cam_snap):
        """(angle, distance) of the nearest person, never a robot."""
        return cam_snap.get("guest", cam_snap.get("near")) if cam_snap is not None else None

    @staticmethod
    def _partner(cam_snap):
        """(angle, distance) of the person he plays with, never a robot. Is somebody else closer than he moves his body for, a robot too: that one, then he keeps still."""
        if cam_snap is None:
            return None
        near, guest = cam_snap.get("near"), cam_snap.get("guest", cam_snap.get("near"))
        return near if guest is not None and near is not None and near[1] is not None and near[1] < play.PAW_M else guest

    def _spot(self, cam_snap, now):
        persons, wears = self._guests(cam_snap), cam_snap.get("wears")
        if wears is None:                                        # nobody can be told apart (simulator)
            return self.spot.look(now, persons)
        self.met.look(now, wears)
        known = [self.met.knows(q[0], q[1]) for q in persons]
        why = self.spot.look(now, persons, known)
        if why is None:
            self._passed_by(persons, known, now)
        return why

    def _passed_by(self, persons, known, now):
        """Somebody is right there and gets no greeting: one line a minute says why. Otherwise nobody can tell from the log."""
        there = [(q[1], k) for q, k in zip(persons, known) if q[1] is not None and q[1] < greet.SEE_M]
        self.pass_t = (now if self.pass_t is None else self.pass_t) if there else None
        if not there or now - self.pass_t < 3.0 or now - self.pass_said < 60.0:
            return
        self.pass_said = now
        d, k = min(there, key=lambda q: q[0])
        self.log("Somebody %.1f m away, not greeted: %s" % (d, "greeted a few minutes ago" if k else "%.0f s since the last greeting" % (now - self.spot.last)
                                                           if now - self.spot.last < self.spot.AGAIN_S else "too far to the side"))

    def _card_watch(self, now):
        """The card is really out and waits: he says so. Not before, not when it failed; silent without such a sound."""
        out = self.disp is not None and (self.disp.status() or {}).get("phase") == "waiting_take"
        if out and not self.card_out and self._bark("card"):
            self.card_said = now
        self.card_out = out

    def _meets(self, cam_snap, now):
        why = self._spot(cam_snap, now) if cam_snap is not None else None
        if why is None:
            return False
        try:
            up = -math.radians(float(self.cam.cam.pitch_deg()))
        except (AttributeError, TypeError, ValueError):
            up = 0.0
        self.greeted = {n: t for n, t in self.greeted.items() if now - t < greet.Greet.RECENT_S}
        self.greet = greet.Greet(now, why, camera_up=up, recent=tuple(self.greeted) if why == "near" else (),
                                 first=self.faces is not None)          # he looks for the face first: no face, no greeting (the owner, 2026-12-28)
        self.look_again = True
        self.who_t, self.alone = None, True
        self.look_out.set()
        self.colours = None
        if self.faces is not None:
            self.faces.ask()
        self.greet_gen, self.greet_card = self.step_gen, None
        self.mood.met(now)
        self.log("Meeting somebody" + (" with a raised hand" if why == "hand" else ""))
        return True

    def _greet_step(self, gr, cam_snap, obs, view, pose, now):
        near = self._guest(cam_snap)
        if cam_snap is not None and cam_snap.get("colours") is not None:
            self.colours = cam_snap["colours"]
        if near is None and cam_snap is not None and cam_snap.get("only_robot") and gr.phase in ("turn", "check", "off", "look"):
            self.log("That is a robot: no greeting")
            self._greet_end(now)
            self.spot.last = now - self.spot.AGAIN_S + 3.0        # a person who comes now does not have to wait
            return "stop", gr.info, []
        if cam_snap is not None and cam_snap.get("wears") is not None and not gr.asked and not gr.quiet and gr.phase not in ("turn", "check"):       # who comes later has not heard it; quiet: nothing was said, _known_until counts
            gr.person = self.met.greeted(now, cam_snap["wears"], near) or gr.person
        who = self.faces.answer() if self.faces is not None else None
        self._who_is_there(gr, who, cam_snap, now)
        if gr.phase == "check" and who == "unclear" and self.look_again:       # while he turned he saw no face well: once more, now that he stands
            self.look_again = False
            self.faces.ask()
            who = "wait"
        if self.sit is not None:
            self._sit_step(gr, who, cam_snap, now)
            return None, "Looking at your face", []              # sends nothing else while he sits
        if self._sit_down(gr, who, cam_snap, now):
            return None, "Looking at your face", []
        talking = self.audio is not None and gr.phase == "intro" and self.audio.status().get("playing") is True
        gr.paw = self._paw_free(self._partner(cam_snap), obs)
        was = gr.phase
        if was == "turn" and self.faces is not None:             # those pictures are blurred: nobody is "new" because of them
            self.faces.moves()
        raw, lean, event = gr.step(now, near, who=who, card=self.greet_card if now - self.card_said >= gr.LOOK_S else None, talking=talking,
                                   face=self.faces is None or isinstance(who, tuple) or who == "new" or who == "unclear" and getattr(self.faces, "saw", 0) >= FACE_LOOKS)
        if event == "hello":
            self.hi = now, gr.name
        if event == "decide":
            self._decide(gr, who, now)
        elif event == "intro":
            self._bark("intro")
        elif event == "hi" or event == "hello" and not self._hello(gr.name):
            gr.pat = self._bark("hi") and self.said.get("hi", "").startswith("hi_pat")
        if event == "paw":
            self._paw(gr, now)
        elif was == "off" and gr.phase == "look":
            self.log("Greeting without the paw: " + (self.no_paw or "no clear look at the room"))
        if event == "happy":
            if gr.want_card:
                self.mood.card_taken(now)
                self.cards.gave(now, self.colours)
            self._bark("happy")
        elif event == "sorry":
            self._bark("sorry")
        elif event == "no face":
            self.log("No greeting: his face was not seen")
        elif event == "again":
            if cam_snap is not None and cam_snap.get("wears") is not None:
                gr.person = self.met.greeted(now, cam_snap["wears"], near) or gr.person
            self.log("Met %s again: no new greeting yet" % gr.name)
            self._known_until(gr)
        elif event == "card" and not self._ask_card(gr):
            self.greet_card = False
        self._lean(lean, now)
        if not gr.active():
            self._greet_end(now)
            if not gr.quiet:
                self._play_start(self._partner(cam_snap), now)
        if raw == "stop" or view is None:
            return "stop", gr.info, []
        cmd, notes = check_cmd(view, pose, raw, obs.xy)
        return cmd, gr.info, notes

    def _paw_free(self, near, obs):
        """May he lift his paw to greet? Nobody and nothing right in front of it, a little room behind (he rocks back 10 cm), legs not warm."""
        d = near[1] if near is not None else None
        self.no_paw = ("legs warm" if self.heat.state != "ok" else "dry run" if self.args.dry_run else "lifted a moment ago" if time.monotonic() < self.paw_rest
                       else "somebody %.1f m in front" % d if d is not None and d < greet.Greet.PAW_M else "no LiDAR" if not obs.has_lidar
                       else "%.2f m free ahead" % obs.clear(0.0) if obs.clear(0.0) < PAW_CLEAR else "%.2f m free around" % self._room() if self._room() < PAW_ROOM else None)
        return self.no_paw is None

    def _paw(self, gr, now):
        with self.cmd_lock:
            if self.gen != self.greet_gen:                       # STOP came in between
                return
            self._level()
            self.trick_until, self.paw_rest = now + gr.PAW_S, now + play.PAW_REST_S
            code = self.robot.action("hello")
        if code != 0:
            self.trick_until = 0.0
            self.log("The robot did not accept the wave (code %s)" % code)
            gr.no_paw(now)

    @staticmethod
    def _like(a, b):
        from perception import hist_sim
        return hist_sim(a, b)

    def people(self, short=False):
        """For the app: who he knows. Never the face numbers. short: without the people and their photos, to see if anything changed."""
        f = self.faces
        if f is None:
            return {"on": False, "people": [], "job": None, "rev": ""}
        f.new.tidy()
        out = {"on": True, "rev": f.book.rev, "new_rev": f.new.rev, "job": dict(f.job) if f.job is not None else None, "learning": f.learning()}
        return out if short else dict(out, people=f.book.list())

    def new_faces(self):
        """People he met and does not know, with small pictures: asked for by the page Faces only, while it is open."""
        return self.faces.new.list() if self.faces is not None else {"rev": "", "new": []}

    def _people(self, body):
        """Store (standing in front of him, or from pictures), change, remove. -> error or None. No motion."""
        f, do = self.faces, body.get("do")
        if f is None:
            return "Face recognition is not set up on the robot"
        name, new, note, call = (" ".join(str(body.get(k) or "").split()) for k in ("name", "new", "note", "call"))
        if do == "cancel":
            f.cancel()
            return None
        if do == "forget":
            f.new.forget(str(body.get("id")))
            return None
        if do == "same":                                            # two new faces are one person: still nobody's name, nothing is stored
            return f.new.merge(str(body.get("id")), str(body.get("with")))
        if do == "remove":
            if not f.book.delete(name):
                return "He does not know %s" % name
            self.greeted.pop(name, None)
            self.scene.rename(name)
            f.changed()
            return None
        if do == "join":                                            # a new face is somebody he knows: that person agreed already
            return f.join_new(str(body.get("id")), name)
        if do == "unlearn":
            return f.book.unlearn(name)
        if do == "sure":
            return f.sure(name)
        if do not in ("add", "edit", "upload", "name"):
            return "Unknown request"
        for q in (name, new) if do == "edit" else (name,):
            if not 1 <= len(q) <= 30 or not all(c.isalnum() or c in " -'." for c in q):
                return "A name has 1 to 30 letters"
        if len(note) > 60:
            return "The note is too long"
        if len(call) > 30 or not all(c.isalnum() or c in " -'." for c in call):
            return "How he greets somebody has up to 30 letters"
        if do == "edit":
            err = f.book.edit(name, new, note, call if "call" in body else None)
            if err is None:
                self.scene.rename(name, new)
                f.changed()
            return err
        more = do in ("upload", "add") and body.get("more") is True           # of somebody he knows: that person agreed already
        if not more and body.get("consent") is not True:
            return "First this person has to agree in writing"
        if do == "name":                                            # he met this person already: no camera needed, he may walk on
            return f.name_new(str(body.get("id")), name, note, call, body.get("photo") is True)
        if self.auto or self.track:
            return "Press STOP first, so that he stands still"
        if do == "upload":
            return f.upload(name, note, call, body.get("pictures"), body.get("photo") is True, more)
        return f.enroll(name, note, body.get("photo") is True, call, more)

    # ------------------------------------------------------------ Wi-Fi page (wifi.py, dispenser.py). No motion
    def _wifi_busy(self):
        """While a network changes nobody can stop him from the app: he starts nothing then."""
        if self.wifi is not None and self.wifi.busy():
            return "He is changing his Wi-Fi. Wait until he is back"
        return None

    def _wifi_no(self):
        """Why the networks stay as they are now, or None. Only while he stands or lies, with nothing going on."""
        now = time.monotonic()
        if self.robot.remote_active():
            return "The remote is in use"
        if self.auto or self.track or self.roam:
            return "Press STOP first, so that he stands still and stays there"
        if any(q is not None and q.active() for q in (self.home, self.dockrun)) or self.leaving:
            return "He is busy with the charger. Wait or press STOP first"
        if (any(q is not None and q.active() for q in (self.measure, self.come, self.show, self.greet, self.play, self.trick)) or self.moving
                or now < self.busy_until or now - self.joy_t < 2.0 and any(self.joy)):
            return "He is moving. Wait or press STOP first"
        if self.disp is not None and self.disp.status()["phase"] != "idle":
            return "A card is under way. Try again in a moment"
        return self._wifi_busy()

    def wifi_json(self):
        if self.wifi is None:
            return {"on": False}
        return dict(self.wifi.view(), on=True, no=self._wifi_no() or "", disp=self.disp.wifi() if self.disp is not None else None)

    def wifi_done(self, ok, ip):
        """Also as a push message: his address is another one now, and the app at the old one cannot say so."""
        self.alerts.add("wifi", "His Wi-Fi was changed. " + ("Open http://%s:%d in the same network" % (ip, self.args.port) if ip else "His address is not known yet")
                        if ok else "The new Wi-Fi did not work out. Open More, Wi-Fi to see why" + (". His address: http://%s:%d" % (ip, self.args.port) if ip else ""), False)
        self.alerts.over("wifi")               # nobody has to do anything about it, and the next one is news again

    def _wifi(self, body):
        """-> error or None. The body may hold a password: it goes on to one of the two workers and nowhere else."""
        do, w, d = body.get("do"), self.wifi, self.disp
        if w is None:
            return "Not available here"
        no = self._wifi_no()
        if no:
            return no
        if do in ("disp_scan", "disp"):
            if d is None:
                return "No card dispenser is connected"
            if do == "disp_scan":
                return None if d.wifi_scan() else "The card dispenser is busy"
            name, password = body.get("name"), body.get("password")
            if not isinstance(name, str) or not 1 <= len(name.encode("utf-8", "replace")) <= 32 or "\0" in name:
                return "The name of a network has 1 to 32 letters"
            err = wifi.bad_password(password) if password else None
            return err or (None if d.wifi_join(name, password or "") else "The card dispenser is busy")
        if d is not None and (d.wifi(look=False)["job"] or {}).get("state") == "trying":
            return "The card dispenser is changing its network. Wait until it is done"
        if do == "scan":
            return w.scan()
        if do == "use":
            return w.use(body.get("uuid"))
        if do == "join":
            return w.join(body.get("net"), body.get("password") or "", body.get("hidden") is True, body.get("take") is True)
        return "Unknown request"

    def _decide(self, gr, who, now):
        """New: a card and the introduction. Known: a greeting by name and never a card, also with a raised hand."""
        if isinstance(who, tuple):
            gr.name = who[1]
        if gr.name is not None:
            self.greeted[gr.name] = now
            self._known_until(gr)
        had = self.cards.had(now, self.colours)
        wants = gr.name is None and (gr.why == "hand" or getattr(self.args, "card_for_new", False))
        gr.want_card = wants and not had and self.disp is not None
        gone = (self.disp.status() or {}).get("gone") if gr.want_card else None
        if isinstance(gone, float) and time.time() - gone > CARD_GONE_S:      # it would stand there for half a minute, for nothing
            gr.want_card = False
            self.log("No card: the dispenser has not answered for {:.0f} s".format(time.time() - gone))
        gr.want_intro = gr.want_card
        like = getattr(self.faces, "like", None)
        self.log("Met " + (gr.name or {"new": "somebody new", "unclear": "somebody, face not seen well enough"}.get(who, "somebody"))
                 + (" (likeness %.2f, %.2f is needed)" % (like, __import__("faces").SAME) if isinstance(like, float) else "") + (" · had a card already" if wants and had else ""))

    def _known_until(self, gr):
        """Somebody he knows has an own rule: greeted by name again after RECENT_S, not later."""
        if gr.person is not None:
            gr.person["until"] = self.greeted[gr.name] + gr.RECENT_S

    def _lean(self, lean, now):
        """Body pose. It waits until the robot really stands (a pose together with Move is lost)."""
        if lean is not None:
            self.body_want = lean
        if self.body_want is None or self.moving or self.args.dry_run or now - self.body_t < 0.25:
            return
        if self.body_want != (0.0, 0.0, 0.0) and getattr(self.robot.state, "error_code", None) == WALK_READY:
            if now >= self.poise_off:
                if now - self.poise_at > 1.0:
                    self.poised_t, self.poise_at = now, -99.0    # a new try: while one is on, he is asked all the time
                if now - self.poised_t < POISE_S:                # the pose waits for it
                    if now - self.poise_at >= POISE_AGAIN:
                        self.poise_at = now
                        self.robot.action("balancestand")
                    elif now - self.poise_at >= POISE_AGAIN / 2:
                        self.body_t = now
                        self.robot.body(*self.body_want)         # it may be the pose that he needs first
                        self.leaned = self.body_on = True
                    return
                self.poise_off = now + 2 * POISE_S
                self.log("He does not get into the balancing stand: poses are lost")
        lean, self.body_want = self.body_want, None
        self.body_t, self.body_on = now, lean != (0.0, 0.0, 0.0)
        self.robot.body(*lean)
        self.leaned = True

    def _poising(self, now):
        """Does a pose wait for the balancing stand?"""
        return getattr(self.robot.state, "error_code", None) == WALK_READY and now >= self.poise_off and self.body_want != (0.0, 0.0, 0.0)

    def _halting(self, remote, now):
        """STOP came during a dance: the Go2 lets it run on. Asked again and again, and the log says how long it took."""
        t0, gen = self.halt[:2]
        code = getattr(self.robot.state, "error_code", None)
        if code != READY_MOVE or remote or self.gen != gen or now - t0 > HALT_S:
            self.log("After STOP the move went on for %.1f s%s" % (now - t0, " (the remote took over)" if remote else ""))
            self.halt = None
        elif now - self.halt[2] >= 0.5:
            n = self.halt[3] + 1
            self.halt = t0, gen, now, n
            rpy = getattr(getattr(self.robot.state, "imu_state", None), "rpy", None) or (9.0, 9.0)
            with self.cmd_lock:
                if n % 2 or max(abs(float(rpy[0])), abs(float(rpy[1]))) > 0.4:       # not while he is up on two legs
                    self.robot.stop()
                else:
                    self.robot.action("balancestand")

    def _level(self, remote=False):
        """Before it walks again."""
        if self.body_on and not remote and not self.args.dry_run:
            self.robot.body(0.0, 0.0, 0.0)
            self.leaned = True
        self.body_on, self.body_want = False, None

    def _ask_card(self, gr):
        """The dispenser answers in its own thread; the result belongs to this person only."""
        def done(out):
            if self.greet is gr:
                self.greet_card = out["result"] == "success" and out["taken"] is True
            if out["result"] != "success":
                self.log("No card given: " + out["result"])
        self.disp.on_done = done
        return self.disp.give_card("greet")

    def _greet_end(self, now, remote=False):
        if self.greet.seen:                                      # else there was no greeting: on he goes
            if self.pose is not None:
                self.life.met(self.pose)
            self.life.begin(life.LINGER, now, self.mood.name)    # stays with the person for a while
        self.greet.phase = "done"
        if self.sit is not None:                                 # cut short: _get_up when he may move again. After STOP he stays as he is
            self.sit, self.sat = None, self.sit.phase in ("down", "look", "up")
        self.spot.met(now)
        self._level(remote)

    def _hello(self, name):
        """"Salam, ...!" -> False: no such sound (hello.py), the usual greeting then."""
        call = self.faces.book.people.get(name, {}).get("call")
        if not call or self.audio is None:
            return False
        sound = hello.key(call)
        if sound not in self.audio.status().get("names", []) or not self.audio.play(sound):
            return False
        self.log("Sound: greeting by name")
        return True

    def _sounds(self):
        """For the app: without the greetings by name."""
        if self.audio is None:
            return None
        s = self.audio.status()
        mine = lambda n: str(n).startswith("hello_")  # noqa: E731
        return dict(s, names=[n for n in s.get("names", []) if not mine(n)], last="a greeting" if mine(s.get("last", "")) else s.get("last", ""))

    # ------------------------------------------------------------ games with a visitor (play.py)
    def _no_play(self, room):
        """Why he does not play now, or None."""
        soc, p, pad = getattr(self.robot, "battery", None), self.pose, self.pad.pose
        if not self.play_set.on:
            return "switched off"
        if self.heat.state != "ok" or hasattr(self.robot, "temps") and self.robot.temps() is None:
            return "legs are warm, or their temperature is not known"
        if self.args.dry_run or not isinstance(soc, (int, float)) or soc < play.MIN_SOC or self.robot.charging() is not False:
            return "battery"
        free = self._beside()
        if free < room:
            return "not enough room (%.2f m free beside his body, %.2f needed)" % (max(free, 0.0), room)
        if self._by_charger(play.CHARGER_M):
            return self._by_charger(play.CHARGER_M)
        return None

    def _waves(self, cam_snap, now):
        """Somebody waves while he walks about: he waves back. Who he has not greeted yet is greeted after that."""
        if not self.play_set.on or cam_snap is None:
            return False
        if not self.hail.look(now, cam_snap.get("hands")):
            if self.hail.maybe(now):
                self._spot(cam_snap, now)       # its clock runs on: a hand that is only raised does not wait twice
            return False
        met = now - self.spot.last <= self.spot.AGAIN_S
        if now >= self.wave_rest and self._play_start(self._partner(cam_snap), now, wave=True):      # with the paw, or a wiggle while paw_rest lasts
            self.wave_rest, self.play.met = now + play.WAVE_REST_S, met
            if not met:
                self.met.forget(self._guest(cam_snap))            # waves again after a while: greeted again
            return True
        if met:
            self.spot.met(now)                                   # greeted a moment ago: waving on does not ask for the greeting again
        return False

    def _ask_play(self, now):
        """Somebody says "Neo, let's play": he looks for that person. -> error or None."""
        if not self.play_set.on:
            return "Games are switched off in the app"
        if any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure, self.come, self.play)) or self.robot.remote_active() or now < self.busy_until:
            return "Stop other movement first"
        why = self._no_play(play.START_ROOM) or ("resting" if now < self.play_rest - play.REST_S + play.ASKED_REST_S else None)
        if self.cam is None or not self._stands() or why is not None:
            return "No game now: " + (why or "he has to stand and see people")
        self.play_want = now + 6.0
        self.hold_until = max(self.hold_until, now + 6.0)
        return None

    def _tilt(self, now, state, no):
        """Called by his name he puts his head to one side while he listens. no: somebody else has him, or he lies."""
        listens = now < self.called_until and state in ("WAITING", "STOPPED") and not no
        if self.tilt_t is not None and (not listens or now - self.tilt_t > play.TILT_S):
            self.tilt_t = None
            self._level(no)
        elif self.tilt_t is None and listens and self.tilt_for != self.called_until and self._no_play(play.ROOM) is None:
            self.tilt_t, self.tilt_for, self.tilt_n = now, self.called_until, self.tilt_n + 1
            self._lean(play.TILTS[self.tilt_n % 2], now)
        elif self.tilt_t is not None:
            self._lean(None, now)

    def _play_start(self, person, now, wave=False, asked=False):
        """-> True when a game begins. person: (angle, distance) of who is in front."""
        if not self.play_set.on:
            return False
        a, d = person if person is not None else (0., None)
        only = wave and (now - self.spot.last > self.spot.AGAIN_S or now < self.play_rest or d is None or d > play.FAR_M)
        why = (self._no_play(play.START_ROOM) or ("resting" if now < self.play_rest and not wave and not asked else None)
               or ("legs are warm" if self.heat.over is not None and self.heat.over > -play.COOLER else None)
               or ("nobody in the right place" if d is None or not (play.PAW_M if wave else play.NEAR_M) <= d <= (play.PAW_FAR_M if wave else play.FAR_M) or abs(a) > play.ASIDE else None))
        if why is not None:
            if not asked:                                        # there it is tried again ten times a second
                self.log("No game: " + why)
            return False
        if asked:
            self.play_want, self.hold_until = -1e9, now
        try:
            up = -math.radians(float(self.cam.cam.pitch_deg()))
        except (AttributeError, TypeError, ValueError):
            up = 0.0
        self.mood.excite("play")
        self.play, self.play_gen = play.Play(now, up, wave=None if not wave else "only" if only else "play", paw=now >= self.paw_rest and self._room() >= DANCE_ROOM), self.step_gen
        self.play_temp = self._thigh()
        self.log("Waving back" if wave else "Playing with a visitor")
        return True

    def _thigh(self):
        t = self.robot.temps() if hasattr(self.robot, "temps") else None
        return t[1] if isinstance(t, (list, tuple)) and len(t) >= 12 else None      # front right thigh: gets hot first

    def _play_step(self, pl, cam_snap, gen, now):
        snap = cam_snap or {}
        pl.paw = pl.paw and self._room() >= DANCE_ROOM
        person = self._partner(cam_snap)
        for kind, what in pl.step(now, person, snap.get("hands") if person is not None else None):      # the arms of a robot are no game
            if self.gen != gen:
                return
            if kind == "say":
                self._play_say(what)
            elif kind == "do":
                with self.cmd_lock:
                    if self.gen != gen or self.args.dry_run:
                        return
                    self._level()
                    self.paw_rest, self.trick_until = now + play.PAW_REST_S, pl.until + 0.5
                    code = self.robot.action(what)
                if code != 0:
                    self.trick_until = 0.0
                    self.log("The robot did not accept '%s' (code %s)" % (what, code))
                    pl.skip(now)
            elif kind == "body":
                if max(abs(what[0]), abs(what[1])) > 0.25:
                    self.trick_until = max(self.trick_until, now + pl.HOLD_S + 0.5)      # leaning that far the LiDAR sees the floor as a wall
                self._lean(what, now)
        self._lean(None, now)
        if not pl.active():
            self._play_end(now, pl.why)

    def _play_say(self, kind):
        """Silent as long as there is no such sound."""
        names = self.audio.status().get("names", []) if self.audio is not None else []
        kind = next((k for k in (kind, play.INSTEAD.get(kind)) if k and any(n.startswith(k) for n in names)), None)
        if kind is not None:
            self._bark(kind)

    def _play_end(self, now, why, remote=False):
        pl, t = self.play, self._thigh()
        pl.phase = "over"
        self.hail.clear()
        if not pl.short:
            self.play_rest = now + play.REST_S
        if not pl.short or pl.met:                               # only waved back to somebody new: who is greeted now
            self.spot.met(now)
        if pl.trick and why not in ("remote", "joystick", "STOP", "hot"):
            with self.lock:                                      # called in the middle of a trick: first the paw comes down
                self.busy_until, self.busy_name = max(self.busy_until, pl.until), "Hello"
        else:
            self.trick_until = min(self.trick_until, now + 0.8)
        self.life.begin(life.LINGER, now, self.mood.name)
        self._level(remote)
        self.log("Game over after %.0f s: %s (%s)%s" % (now - pl.began, why, pl.saw(), ", front right thigh %s -> %s deg C" % (self.play_temp, t) if t is not None else ""))

    # ------------------------------------------------------------ Neo: voice commands
    tune = None                 # the dance music is on, since then: it ends with the dance, not after so many seconds

    def _music(self, now, secs):
        """The party tune, again and again. secs: how long the dance should take. It ends with the dance (_music_off), at the latest half a minute later."""
        names = [n for n in self.audio.status().get("names", []) if n.startswith("party")] if self.audio is not None else []
        if names:
            name = random.choice(names)
            if self.tune is not None:                       # one party after the other: the old tune played on, and the new dance had none (2026-12-28)
                self.audio.stop()
            self.tune = now
            self.log("Music: %s for %.0f s" % (name, secs) if self.audio.music(name, 1.3 * secs + 30.0) else "Music NOT played: " + name)

    def _music_off(self):
        if self.audio is not None:
            self.audio.stop()
        self.tune = None

    def _music_watch(self, now, busy, remote):
        """The music of a single dance (action) ends with it: his state tells when, else the time that it takes."""
        if self.tune is None or self.show is not None and self.show.active():
            return
        code = getattr(self.robot.state, "error_code", None)
        if remote or not busy or now - self.tune > 4.0 and isinstance(code, int) and code != READY_MOVE:
            self._music_off()

    def _bark(self, kind):
        """A sound from the bank whose name starts with `kind`, else any bark. No sound is no error. -> True when it plays."""
        minute = self.work.clock()
        names = [n for n in self.audio.status().get("names", []) if moods.in_time(n, minute)] if self.audio is not None else []
        pick = ([n for n in names if getattr(self.args, "moods", False) and n.startswith(kind + "_" + self.mood.name)]
                or [n for n in names if n.lower().startswith(kind)] or [n for n in names if n.startswith("bark")])
        if kind in ("party", "intro", "sit", "idle", "curious", "card") and not any(n.startswith(kind) for n in names):
            return False                                 # no music, no introduction, a quiet habit: a bark in its place would be odd
        if pick:
            name = self.said[kind] = random.choice([n for n in pick if n != self.said.get(kind)] or pick)
            ok = self.audio.play(name)
            self.log("Sound: " + name if ok else "Sound NOT played: " + name)
            return bool(ok)
        return False

    def talk(self, audio):
        """A recording from the "hold to talk" button (WAV): he plays it as loud as he can. No command, whatever is said; it is not kept."""
        if self.audio is None:
            return {"ok": False, "error": "No sound (--no-audio)"}
        if self.audio.status().get("ok") is False:
            return {"ok": False, "error": "His speaker does not work now"}
        try:
            secs = self.audio.announce(audio)
        except (OSError, ValueError, EOFError, wave.Error) as e:
            self.log("Announcement: {}".format(e))
            return {"ok": False, "error": "That recording cannot be played"}
        if secs is None:
            return {"ok": False, "error": "He is still busy with other sounds. Try again"}
        self.log("Announcement, %.1f s" % secs)
        return {"ok": True, "secs": round(secs, 1)}

    def voice(self, text, bearing=None, called=False):
        """Words from the speech-to-text program; a list: the same words heard as different languages.
        -> what it understood; error if it cannot do it now."""
        now = time.monotonic()
        cmd, to_me = neo.parse(text, called or now < self.called_until)
        out = {"ok": True, "command": cmd, "to_me": to_me}
        if not to_me:
            return out
        if not called and getattr(self.cam, "kinds", None) is not None:      # not the button in the app: whoever calls him is a person
            self.cam.kinds.name_heard(time.time())
        if cmd:
            self.mood.excite("called")
        self.heard = (text if isinstance(text, str) else text[0])[:80] if cmd else ""       # only commands are kept, never what else people say
        self.log("Heard: " + self.heard + " -> " + cmd if cmd else "Heard my name, listening")
        if cmd is None:
            self.called_until = now + neo.LISTEN_S
            self.hold_until = max(self.hold_until, now + neo.LISTEN_S)       # stands still and listens
            self._bark("yes")
            return out
        self.called_until = 0.0
        if cmd == "speak":
            self._bark("bark")
            return out
        if self._too_hot() and cmd not in ("stop", "card", "sit", "speak"):
            self.log("Cannot do that: " + self._too_hot())
            self._bark("no")
            out.update(ok=False, error=self._too_hot())
            return out
        if self.rest is not None and cmd not in ("stop", "card"):
            self._bark("yes")                                    # it gets up first, then does it
            self.pending = (cmd, bearing)
            return out
        err = self._command(cmd, bearing)
        if err:
            out.update(ok=False, error=err)
        return out

    def _command(self, cmd, bearing):
        if cmd == "come":
            err = self._start_come(bearing, time.monotonic())
        else:
            path, body = VOICE[cmd]
            if cmd != "stop":
                self._bark("yes")
            err = self.api(path, dict(body)).get("error")
        if err:
            self.log("Cannot do that: " + err)
            self._bark("no")
        return err

    def _start_come(self, bearing, now):
        if self._wifi_busy() or self._tricking() or self.sat:
            return self._wifi_busy() or (TRICKING if self._tricking() else SITTING)
        if self.cam is None or not self.cam.can_track():
            return "His camera is off, so he cannot find you"
        if self._too_hot():
            return self._too_hot()
        if self._cars_no(now):
            return self._cars_no(now)
        if any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure)):
            return "Busy with the charger"
        if self.robot.remote_active() or now < self.busy_until:
            return "Stop other movement first"
        st = self.robot.state
        if st is None or not st.body_height >= 0.2 or self._sport_mode() in LYING_MODES:
            return "He is lying down. Stand him up first"
        self.cam.set_seek(True)
        with self.cmd_lock:
            with self.lock:
                self.gen += 1
                self.come_gen = self.gen
            self._send_stop()
            self.come = neo.Come(now, self.robot.yaw(), bearing)
        self._bark("yes")
        return None

    def _come_step(self, cm, cam_snap, obs, view, pose, speed, now):
        if not obs.has_lidar or cam_snap is None:
            if now - cm.seen_t > 5.0 and now - cm.began > 5.0:
                self._come_end("No LiDAR or camera data", ok=False)
            return "stop", "Waiting for LiDAR and camera", []
        mapped = view is not None and pose is not None and pose[3] == self.grid.src and not self.map_pending
        if cm.phase == "around" and not mapped:
            raw = cm.end("failed", "Lost my place on the map")
        elif cm.phase == "around":
            raw = cm.around(now, self.grid, self.gw, view, pose, speed, self.robot.velocity())
        else:
            raw = cm.step(now, self.robot.yaw(), cam_snap.get("near"), speed, pose if mapped else None)
        if not cm.active():
            if cm.phase == "done":
                self.met.forget(self._guest(cam_snap))            # who calls him is greeted again
            self._come_end(cm.result, ok=cm.phase == "done")
        if raw == "stop":
            return raw, cm.info, []
        cmd, notes = check_cmd(view, pose, raw, obs.xy) if view is not None else safety_filter(raw, obs)
        if mapped:
            cm.sent(now, raw, cmd)
        return cmd, cm.info, notes

    def _come_end(self, why, ok):
        """ok: True arrived, False could not, None somebody took over."""
        if self.come.active():
            self.come.end("failed", why)
        self.cam.set_seek(False)
        self.gw.reset()                                          # its goal was the person
        self.log("Come here: " + why)
        if ok is not None:
            self.hold_until = time.monotonic() + 10.0            # stays with the person before it wanders on
            self._bark("happy" if ok else "no")

    home_eye = False                  # the front camera looks for the charger's code because he is on his way home

    def _home_tag(self, now):
        """The charger's code in the front camera on the way home: (forward, left, m to the side of its line, deg aslant), or None."""
        if self.args.sim:
            return None
        import dock
        s = self._dock_sensors()
        if not self.home_eye:
            self.home_eye, self.home_eye_t = True, now
            s.set_enabled(True)
        tags, _ = s.latest(after=self.home_eye_t)
        p = dock40.plan(tags)
        if not (p["ok"] and p.get("locked") and "corners" in tags[-1]):
            return None
        q = dock.tag_view(tags[-1])
        if q is None:
            return None
        return dock40.CAM_X + p["dist"], p["dist"] * math.tan(math.radians(p["e_b"])), q[1], q[2]

    def _home_eye_off(self, home, dr):
        """Not on the way home any more: the camera stops looking for the code, unless docking or somebody else needs it."""
        if self.home_eye and not (home is not None and home.active()):
            self.home_eye = False
            if not (dr is not None and dr.active() or self.measure is not None and self.measure.active() or self.dock_on):
                self.dock_sens.set_enabled(False)

    def _home_step(self, home, dr, obs, view, pose, lying, speed, now):
        if home.phase == "dock":
            if dr is not None and dr.started >= home.since:            # our docking run has ended
                home.docked(dr.phase, dr.result, now)
                return "stop", home.info, []
            err = self._start_dock()
            if err and now - home.since > 5.0:
                home.docked("failed", err, now)            # someone near the pad: from another spot, or later
            return "stop", err or "Docking", []
        fresh = (view is not None and pose is not None and pose[3] == self.pad.src and not lying and obs.has_lidar
                 and (self.args.sim or self.robot.age(self.robot.lidar_pose_t) < 0.5))
        if home.phase == "wait" and not lying:     # a LiDAR gap does not matter while it stands still
            self.home_blind = None
            home.waited(fresh, now)
            return "stop", home.info, []
        if not fresh:
            if self.home_blind is None:
                self.home_blind = now
            if now - self.home_blind > 3.0:
                home.fail("Lost the LiDAR or the map position")
            return "stop", "Waiting for LiDAR", []
        self.home_blind = None
        tag = self._home_tag(now) if not isinstance(home, homing.Goto) else None
        with self.cmd_lock:                    # STOP resets the planner: not in the middle of a step
            raw = home.step(view, pose, speed, now, self.robot.velocity(), tag) if home.active() else "stop"
        if raw == "stop":
            return raw, home.info, []
        cmd, notes = check_cmd(view, pose, raw, obs.xy, horizon=getattr(home.tight, "look", 0.8))       # slow in tight places
        return cmd, home.info, notes

    def _start_measure(self):
        """The Measure button. Returns an error text or None."""
        if any(q is not None and q.active() for q in (self.home, self.dockrun, self.measure)):
            return "Already busy"
        if self.robot.charging() is not False:
            return "Take it off the charger first"
        if self.view is None or self.pose is None or self.robot.remote_active() or time.monotonic() < self.busy_until:
            return "Not ready: position, remote or another action"
        st = self.robot.state
        if st is None or not st.body_height >= 0.2 or self._sport_mode() in LYING_MODES:
            return "He is lying down. Stand him up first"
        with self.cmd_lock:
            with self.lock:
                self.auto = self.track = False
                self.gen += 1
            self._send_stop()
            self._dock_sensors().set_enabled(True)
            if self.disp is not None:
                self.disp.set_light(0, 0, 0)
            self.measure_gen = self.gen
            self.measure = measure.Measure(time.monotonic(), self.log, blackbox.unused(os.path.join(HERE, "logs", time.strftime("measure_%Y%m%d_%H%M%S.json"))))
        self.log("Measuring started: about 4 minutes, keep the remote in hand")
        return None

    def _measure_end(self):
        self._send_stop(force=True)
        self._dock_release()

    def _measure_step(self, ms, obs, view, pose, raw, now):
        import dock
        if view is None or pose is None or not obs.has_lidar:
            ms.fail("no LiDAR")
        tags, _ = self.dock_sens.latest()
        tag = (dock.tag_view(tags[-1]) or (None,) * 3)[:3] if tags and "corners" in tags[-1] else None
        want = ms.step(now, tag if tag and tag[0] is not None else None, raw, self.gw.sent if ms.phase == "move" and ms.ran > 0 else None)
        if not ms.active():
            self._measure_end()
            return "stop", ms.result, []
        if want == "stop" or not any(want):
            return "stop", "Measuring " + ms.name(), []
        cmd, notes = check_cmd(view, pose, want, obs.xy, horizon=0.5)      # as with the joystick: a person stands by
        return cmd, "Measuring " + ms.name(), notes

    def _dock_release(self):
        self.home_eye = False                       # still on the way home: _home_tag switches it on again
        if not self.dock_on:
            self.dock_sens.set_enabled(False)
            if self.disp is not None:
                self.disp.light_auto()

    def _dock_abort(self, why):
        with self.cmd_lock:
            dr = self.dockrun
            if dr is None or not dr.active():
                return
            with self.lock:
                self.gen += 1  # invalidate any velocity calculated before this abort
            dr.fail("Aborted: " + why)
            if why != "remote":
                self._send_stop(force=True)
            self._dock_release()

    def _dock_step(self, dr, obs, view, pose, cam_snap=None):
        """Called under cmd_lock. In particular, STOP cannot race a queued StandDown."""
        now = time.monotonic()
        charging = self.robot.charging()
        notes = []
        if dr.phase in ("lie", "getup"):
            if isinstance(dr, undock.Undock) and (not obs.has_lidar or self.robot.age(self.robot._cloud_t) > 0.5
                                                  or self.robot.age(self.robot.lidar_pose_t) > 0.5):
                pose = None                               # the LiDAR was off on the charger: it waits, never backs out on an old picture
            cmd, act, info = dr.step(now, None, None, charging, pose=pose, view=view)
        elif not obs.has_lidar or self.robot.age(self.robot._cloud_t) > 0.5:
            if self.dock_blind is None:
                self.dock_blind = now
            cmd, act, info = ("stop", None, "Waiting for LiDAR") if now - self.dock_blind < 5.0 else dr.fail("LiDAR unavailable")
        elif (self.robot.state is None or self.robot.age(self.robot.state_t) > 0.5
              or not self.robot.state.body_height >= 0.2 or self._sport_mode() in LYING_MODES):
            cmd, act, info = dr.fail("Standing pose unavailable")
        else:
            self.dock_blind = None
            tags, err = self.dock_sens.latest(after=dr.started)
            p = dock40.plan(tags)
            if p["ok"] and "corners" in tags[-1]:
                import dock
                p["pose"] = (dock.tag_view(tags[-1]) or ())[:3]      # distance, sideways, angle
            yaw = float(self.robot.state.imu_state.rpy[2])
            velocity = self.robot.velocity()
            still = velocity is not None and math.hypot(*velocity[:2]) < 0.06 and abs(velocity[2]) < 0.12
            # Reposition only with a recent pose in the same coordinate frame as the map.
            fresh = (pose is not None and self.grid.src == "lidar" and not self.map_pending
                     and self.robot.age(self.robot.lidar_pose_t) < 0.35)
            cmd, act, info = dr.step(now, p, yaw, charging, camera_ok=not err, still=still,
                                     view=view, pose=pose if fresh else None, obs=obs)
            # Reposition has its own stricter forward filter (no dock-wall exception).
            if isinstance(cmd, tuple) and dr.phase != "reposition":
                requested = cmd
                station_check = None
                q = dr.filter_p if dr.phase == "straight" and dr.filter_p else p
                if (fresh and dr.phase in ("approach", "straight") and cam_snap is not None and self.cam_obs
                        and cam_snap.get("people") == 0 and obs.has_cam):
                    def station_check():
                        return dock_space.station_corridor(view, pose, q, obs, dock40.TARGET_M)
                cmd, notes = dock_filter(cmd, obs, q.get("dist"), station_check,
                                         side_mapped=fresh and view is not None)
                if any(n.startswith("Dock edge") for n in notes):
                    info = "Approaching · dock edge outside lane"
                    if not dr.edge_logged:
                        self.log("[dock40] " + notes[-1])
                        dr.edge_logged = True
                if view is not None:
                    cmd, extra = check_cmd(view, pose, cmd, obs.xy, unknown_back=not getattr(dr, "sure", False))
                    if cmd[0] < requested[0] and dr.phase == "straight" and requested[1]:      # maybe only the sideways part hits
                        alt, more = check_cmd(view, pose, (requested[0], 0.0, cmd[2] or requested[2]), obs.xy)
                        if alt[0] > cmd[0] and not any(n.startswith("Obstacle") for n in notes):
                            cmd, extra = alt, more
                    notes += extra
                if self.cars.on and pose is not None:
                    cmd, more = self.cars.guard(pose, cmd)
                    notes += [more] if more else []
                if dr.phase == "straight" and dr.line is not None and requested[1]:
                    dr.line.no_side = abs(cmd[1]) < 0.5 * abs(requested[1])
                if dr.phase == "align" and abs(cmd[2]) < abs(requested[2]) - 1e-6:
                    cmd, act, info = dr.turn_limited(now, p)
                    dr.blocked_since = None
                elif (max(map(abs, cmd)) < 0.001 or (requested[2] and not cmd[2] and requested[0])
                      or (dr.phase != "straight" and abs(cmd[1]) < 0.7 * abs(requested[1]))          # too slow a sidestep does not move it
                      or (dr.phase == "move" and abs(cmd[0]) < 0.7 * abs(requested[0]))
                      or (dr.phase in ("square", "search") and abs(cmd[2]) < 0.7 * abs(requested[2]))):
                    cmd, info = "stop", "Path blocked"
                    if dr.blocked_since is None:
                        dr.blocked_since = now
                        dr.block_reason = " · ".join(notes) or "No clear route"
                        if now - self.block_log_t > 2.0:
                            self.block_log_t = now
                            self.log("[dock40] blocked: %s, tag=%s m, requested=%s" %
                                     (dr.block_reason, p.get("dist"), requested))
                else:
                    dr.blocked_since = None
            else:
                dr.blocked_since = None
        if act in ("standup", "balancestand") and not self.args.dry_run and not self.robot.remote_active():
            if act == "standup":
                self._send_stop(force=True)
            code = self.robot.action("recovery" if act == "standup" else act)
            if code != 0:
                cmd, _, info = dr.fail("Could not stand up (%s)" % code)
        if act == "standdown":
            self._send_stop(force=True)
            x, y = obs.xy[:, 0], obs.xy[:, 1]             # in front of the body itself: the stand's sides may be beside it
            if self.robot.remote_active():
                cmd, _, info = dr.fail("Aborted: remote")
            elif np.count_nonzero((x > 0) & (x < ROBOT_HALF_LEN + 0.15) & (np.abs(y) < 0.17)) >= 3:
                dr.phase = "settle"                       # it is still standing
                cmd, _, info = dr._again("Something in front of the pad")
            elif self.args.dry_run:
                cmd, _, info = dr.fail("Dry run complete · would lie down")
            else:
                code = self.robot.action("standdown")
                if code != 0:
                    cmd, _, info = dr.fail("StandDown failed (%s)" % code)
        if not dr.active():
            self._dock_release()
        return cmd, info, notes

    def _monitor_charge(self, dr, now):
        # Preserve LiDAR power management but never display success on stale BMS data.
        charging = self.robot.charging()
        soc = self.robot.battery
        if charging is not True:
            self.dock_info = "Charge stopped" if charging is False else "Charge unknown"
        else:
            self.dock_info = "Charging confirmed"
        off = (charging is True and now - dr.since > 10.0 and soc is not None and not getattr(self.args, "lidar_on_charging", False)
               and soc < min(85, getattr(self.args, "undock_soc", UNDOCK_SOC) - 5))
        if off != dr.lidar_off:
            self._dock_action("lidar_off" if off else "lidar_on")
            dr.lidar_off = off

    def _dock_action(self, act):
        if self.args.dry_run:
            return
        if self.lidar_sw is None:
            from lidar_switch import LidarSwitch
            self.lidar_sw = LidarSwitch()
        self.lidar_sw.set(act == "lidar_on")
        self.log("LiDAR " + act[6:].upper())

    def _set_dock_shadow(self, on):
        if on:
            if getattr(self.args, "sim", False):
                return "No docking in simulation"
            self._dock_sensors()
        docking = self.dockrun is not None and self.dockrun.active()
        if self.dock_sens is not None and not docking:
            self.dock_sens.set_enabled(on)
        if self.disp is not None and not docking:       # dispenser LED reflects on the tag
            self.disp.set_light(0, 0, 0) if on else self.disp.light_auto()
        self.dock_on = on
        self.log("Dock shadow mode " + ("ON (no motion is sent)" if on else "off"))
        return ""

    def _joy_fresh(self, body, j, now):
        """Over the internet a command can be held up and come after the finger let go, or after STOP. at: our clock when the finger was there, as far as
        the phone knows it (from the last status, so never too new). n: its number, page: which phone. Letting go counts however old. Lock held."""
        try:
            at, n, page = float(body["at"]), int(body["n"]), str(body["page"])[:40]
        except (KeyError, TypeError, ValueError, OverflowError):
            return False
        if n <= self.joy_last.get(page, -1):
            return False                                             # a newer one of this phone was here already
        if len(self.joy_last) > 50:
            self.joy_last.clear()
        self.joy_last[page] = n
        return not any(j) or -0.2 <= now - at <= JOY_LATE and at > self.joy_stop

    # ------------------------------------------------------------ veb API
    def api(self, path, body):
        now = time.monotonic()
        self.heartbeat = now
        if path == "/api/goto":
            body = dict(body, on=body.get("on") is not False)
        if (path in ("/api/auto", "/api/track") and body.get("on")) or path == "/api/action":
            if (self.dockrun is not None and self.dockrun.active()) or (self.home is not None and self.home.active()):
                if not isinstance(self.home, homing.Goto):
                    return {"ok": False, "error": "He is busy with the charger. Cancel that first"}
                self._home_cancel("panel")                          # somebody wants something else now
        what = str(body.get("name", "")) if path == "/api/action" else ""
        if self._wifi_busy() and (path in ("/api/undock", "/api/party", "/api/gesture", "/api/card") or path == "/api/tricks" and body.get("try") or path == "/api/joy" and any(body.get(k) for k in ("vx", "vy", "wz")) or path == "/api/action" and what != "sit"
                                  or path in ("/api/auto", "/api/track", "/api/home", "/api/goto", "/api/dock", "/api/measure") and body.get("on") or path == "/api/play" and body.get("now")):
            return {"ok": False, "error": self._wifi_busy()}
        if self._tricking() and (path in ("/api/undock", "/api/party", "/api/gesture", "/api/action") or path in ("/api/track", "/api/home", "/api/goto", "/api/dock", "/api/measure") and body.get("on")
                                 or path == "/api/play" and body.get("now")):       # the joystick ends the trick, STOP and the remote too
            return {"ok": False, "error": TRICKING}
        if self.sat and (path in ("/api/undock", "/api/party", "/api/gesture") or path in ("/api/home", "/api/goto", "/api/dock", "/api/measure") and body.get("on") or path == "/api/play" and body.get("now")
                         or path == "/api/tricks" and body.get("try")):
            return {"ok": False, "error": SITTING}
        if self.heat.state != "ok" and (path == "/api/gesture" or path == "/api/party" and body.get("on") is not False or what in TRICKS):
            return {"ok": False, "error": self._too_hot() or "His legs are warm: no tricks until they cool down"}
        if self._too_hot() and (what not in ("", "sit") or path == "/api/undock"
                                or path in ("/api/auto", "/api/track", "/api/home", "/api/goto", "/api/dock", "/api/measure") and body.get("on")):
            return {"ok": False, "error": self._too_hot()}
        if body.get("on") and path in ("/api/auto", "/api/track", "/api/measure") or path == "/api/party" and body.get("on") is not False:
            why = self._cars_no(now, lying=self.was_lying)
            if why is None and self.cars.on and path in ("/api/track", "/api/party") and self.pose is not None and self.cars.inside(self.pose) is not None:
                why = "A car is too close"
            if why:
                return {"ok": False, "error": why}
        if path == "/api/joy":
            try:
                j = tuple(clip(float(body.get(k, 0.0)), -1.0, 1.0) for k in ("vx", "vy", "wz"))
            except (TypeError, ValueError):
                j = (0.0, 0.0, 0.0)
            with self.lock:
                if "at" in body and not self._joy_fresh(body, j, now):
                    return {"ok": False, "late": True}
                self.joy, self.joy_t = j, now
            if "at" in body:                                         # 10 times a second: without the status, that is 80 KB
                return {"ok": True}
        elif path == "/api/auto":
            on = bool(body.get("on"))
            if on:
                self._set_track(False, "wandering switched on")
            with self.lock:
                changed = self.auto != on
                self.auto = self.roam = on
                self.stay = self.stay and not on
                (self.work.asked if on else self.work.pause)()
                if not on:
                    self.gen += 1
                    self.play_want = -1e9
            if not on:
                with self.cmd_lock:
                    self._send_stop()
            if changed:
                self.log("Wandering " + ("ON" if on else "OFF") + " (web panel)")
        elif path == "/api/work":
            was = self.work.set["mode"]
            try:
                self.work.change(body)
            except (ValueError, TypeError, OSError) as e:
                return {"ok": False, "error": str(e)}
            if was != "manual" and self.work.set["mode"] == "manual" and self.roam:            # from now on only when somebody asks him to
                return self.api("/api/auto", {"on": False})
            self.log("Work: %(mode)s, %(from)s to %(to)s" % self.work.set)
        elif path == "/api/track":
            on = bool(body.get("on"))
            if on and (self.cam is None or not self.cam.can_track()):
                return {"ok": False, "error": "His camera is off, so he cannot follow" if self.cam is None else "He cannot recognise people now, so he cannot follow"}
            if on:
                with self.lock:
                    was_auto, self.auto = self.auto, False
                    self.roam = False
                if was_auto:
                    self.log("Wandering OFF (following is switched on)")
            self._set_track(on, "veb panel")
        elif path == "/api/camobs":
            with self.lock:
                self.cam_obs = bool(body.get("on"))
            self.log("Camera obstacles " + ("ON" if self.cam_obs else "OFF"))
        elif path == "/api/stop":
            self._set_track(False, None)
            with self.lock:
                self.auto = self.roam = self.leaving = False
                self.play_want, self.called_until = -1e9, 0.0
                self.work.pause()
                self.joy, self.joy_t = (0.0, 0.0, 0.0), 0.0
                self.joy_stop = now
                self.gen += 1
            with self.cmd_lock:
                self._send_stop(force=True)
            if getattr(self.robot.state, "error_code", None) == READY_MOVE and self.halt is None:
                self.halt = now, self.gen, now, 0
            elif self.halt is not None:
                self.halt = (self.halt[0], self.gen) + self.halt[2:]
            self._home_cancel("STOP")
            self._dock_abort("STOP")
            if self.audio is not None:
                self.audio.stop()                                    # music, a long sentence
            self.log("STOP - wandering off")
        elif path == "/api/speed":
            with self.lock:
                if "auto" in body:
                    self.auto_speed = clip(float(body["auto"]), 0.1, self.args.max_speed)
                if "manual" in body:
                    self.manual_speed = clip(float(body["manual"]), 0.1, self.args.max_speed)
        elif path == "/api/guard":
            with self.lock:
                self.guard = bool(body.get("on"))
            self.log("Obstacle guard for manual driving " + ("ON" if self.guard else "OFF"))
        elif path == "/api/play" and body.get("now"):
            err = self._ask_play(now)
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/play":
            self.play_set.set(body.get("on") is True)
            self.log("Games with visitors " + ("ON" if self.play_set.on else "OFF"))
        elif path == "/api/tricks":
            if body.get("try"):
                err = self._try_trick(str(body["try"]))
                if err:
                    return {"ok": False, "error": err}
            else:
                new = {n: body[n] is True for n in tricks.Switches.NAMES if n in body}
                if any(v and n in tricks.GROUPS and not self.trick_set.may(n) for n, v in new.items()):
                    return {"ok": False, "error": "Try it once first, next to him with the remote"}
                self.trick_set.save(**new)
                self.log("Tricks: " + (", ".join("%s %s" % (n, "ON" if v else "OFF") for n, v in new.items()) or "nothing changed"))
        elif path == "/api/cars" and body.get("forget"):
            self.cars.clear()
            self.log("All cars forgotten (web panel): he has to see them again")
        elif path == "/api/cars":
            self.cars.switch(body.get("on") is True)
            if self.car_eye is not None:
                self.car_eye.cars = self.cars.on
            if self.dock_sens is not None:
                self.dock_sens.keep = self.cars.on
            self.car_why = self._cars_no(now, lying=self.was_lying)
            self.log("Cars here: " + ("YES" if self.cars.on else "no"))
        elif path == "/api/wall":
            if body.get("undo"):
                if not self.walls.undo():
                    return {"ok": False, "error": "There is no line"}
                self.log("Last line removed")
            else:
                if self.view is None or self.pose is None or self.pose[3] != self.grid.src or self.map_pending or self.finder is not None:
                    return {"ok": False, "error": "Neo does not know where it is yet"}
                self.walls.add(self.pose)
                self.log("A line it never crosses, right in front of it")
        elif path == "/api/map/reset":
            self.clear_map = True              # done by step(): in the middle of one the map must not vanish
        elif path == "/api/sound":
            name = str(body.get("name", ""))
            if self.audio is None:
                return {"ok": False, "error": "No sound (--no-audio)"}
            if not self.audio.play(name):
                return {"ok": False, "error": "Sound not played: " + name}
        elif path == "/api/dock":
            if body.get("on") is True:
                if body.get("target_cm") != round(dock40.TARGET_M * 100):
                    return {"ok": False, "error": "Reload the panel to use 40 cm docking"}
                err = self._start_dock()
                if err:
                    return {"ok": False, "error": err}
                self.dock_alone = True
                self.stay = True
                self.work.parked()
            else:
                self._home_cancel("panel")
                self._dock_abort("panel")
        elif path == "/api/measure":
            if body.get("on") is True:
                err = self._start_measure()
                if err:
                    return {"ok": False, "error": err}
            elif self.measure is not None and self.measure.active():
                self.measure.fail("panel")
                self._measure_end()
        elif path == "/api/goto":
            if body["on"] is False:
                if isinstance(self.home, homing.Goto):
                    self._home_cancel("panel")
            else:
                x, y = body.get("x"), body.get("y")
                if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not abs(v) < 1000 for v in (x, y)):
                    return {"ok": False, "error": "That is no place on the map"}
                err = self._go_to(float(x), float(y))
                if err:
                    return {"ok": False, "error": err}
        elif path == "/api/home":
            if body.get("on") is True:
                err = self._go_home()
                if err is None or self.robot.charging() is True:
                    self.stay = True
                    self.work.parked()
                if err:
                    return {"ok": False, "error": err}
            else:
                self._home_cancel("panel")
                self._dock_abort("panel")
        elif path == "/api/undock":
            err = self._get_off(body.get("sure") is True)
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/dock_shadow":
            err = self._set_dock_shadow(bool(body.get("on")))
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/card":
            if self.disp is None:
                return {"ok": False, "error": "Card dispenser not connected (--no-dispenser)"}
            if not self.disp.give_card("panel"):
                return {"ok": False, "error": "The card dispenser is busy"}
            self.log("Card requested (web panel)")
        elif path == "/api/people":
            err = self._people(body)
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/wifi":
            err = self._wifi(body)
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/push":
            if self.alerts.push is None or not self.alerts.push.key:
                return {"ok": False, "error": "Push messages are not set up on the robot"}
            if body.get("test"):
                if not self.alerts.push.test():
                    return {"ok": False, "error": "No phone gets alerts yet"}
                return {"ok": True}
            if not self.alerts.push.add(body):
                return {"ok": False, "error": "Not a push address"}
        elif path == "/api/party":
            if body.get("on") is False:
                return {"ok": False, "error": "STOP ends it"}
            err = self._start_party(str(body.get("mode", "classic")))
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/gesture":
            err = self._start_gesture(str(body.get("name", "")))
            if err:
                return {"ok": False, "error": err}
        elif path == "/api/voice":
            b = body.get("bearing")                      # rad, + = left of the nose; from the microphone array
            many = body.get("texts")
            text = [str(q)[:300] for q in many[:6]] if isinstance(many, list) and many else str(body.get("text", ""))[:300]
            res = self.voice(text, None if b is None else clip(float(b), -math.pi, math.pi))
            with self.lock:
                res["status"] = dict(self.status)
            return res
        elif path == "/api/action":
            err = self.action(str(body.get("name", "")))
            if err:
                return {"ok": False, "error": err}
        with self.lock:
            st = dict(self.status)
        return {"ok": True, "status": st}

    def _set_track(self, on, why):
        with self.lock:
            changed = self.track != on
            self.track = on
            if changed and not on:
                self.gen += 1
        if self.cam is not None:
            self.cam.set_tracking(on)
        if changed and not on:
            with self.cmd_lock:
                self._send_stop()
        if changed and why:
            self.log("Following " + ("ON" if on else "OFF") + " (" + why + ")")

    def action(self, name):
        if name not in ACTIONS:
            return "Unknown action: " + name
        if self.robot.remote_active():
            return "The remote is in use"
        if self.sat and name not in ("stand", "sit"):
            return SITTING
        self.sat = False
        label, dur, disable_auto = ACTIONS[name]
        if name in TRICKS:
            st = self.robot.state
            if st is not None and not st.body_height >= 0.2:
                return "He is lying down. Stand him up first"
        if self.cars.on and name in ROOMY:
            return CARS_NO
        if name in ROOMY and self._room() < moods.READY_ROOM:
            return "Not enough room here. He needs %.1f m free all around him" % moods.READY_ROOM
        if self.cars.on and name in TRICKS and self._room() < DANCE_ROOM:
            return "Not enough room beside the cars"
        if self.args.dry_run:
            self.log("[dry-run] not sent: " + label)
            return "DRY-RUN: nothing is sent to the robot"
        with self.lock:
            self.gen += 1
            self.busy_until = time.monotonic() + dur
            self.busy_name = label
            self.joy, self.joy_t = (0.0, 0.0, 0.0), 0.0
            if disable_auto:
                self.auto = self.roam = False
        if disable_auto:
            self._set_track(False, None)
        with self.cmd_lock:
            self._level()                                        # called while he leans: a trick starts from standing straight
            self._send_stop(force=True)
            if name in TRICKS:
                self.trick_until = time.monotonic() + dur
            if name == "stand":
                code = self.robot.action("recovery")
            elif name == "sit":
                self.down_t = time.monotonic()
                code = self.robot.action("standdown")
            elif name == "hello":
                code = self.robot.action("hello")
            else:
                code = self.robot.action(name)
        if name == "stand" and code == 0:
            # after RecoveryStand it needs BalanceStand before it can walk
            def _balance(g=self.gen):
                time.sleep(2.5)
                with self.cmd_lock:
                    with self.lock:
                        if self.gen != g:
                            return
                    self.robot.action("balancestand")
            threading.Thread(target=_balance, daemon=True).start()
        self.log("Action: {} -> code {}".format(label, code) + (" (wandering off)" if disable_auto else ""))
        if code != 0:
            with self.lock:
                self.busy_until = self.trick_until = 0.0
            return "The robot did not accept it (code {})".format(code)
        if name in ("dance", "dance2"):
            self._music(time.monotonic(), dur)
        return None


# ============================================================================ HTTP
PHONE = {              # the phone app: only these files are served
    "/": ("phone/index.html", "text/html; charset=utf-8"), "/index.html": ("phone/index.html", "text/html; charset=utf-8"),
    "/classic": ("wander_ui.html", "text/html; charset=utf-8"),
    "/setup": ("phone/setup.html", "text/html; charset=utf-8"), "/login": ("phone/login.html", "text/html; charset=utf-8"),
    "/app.css": ("phone/app.css", "text/css; charset=utf-8"), "/app.js": ("phone/app.js", "text/javascript; charset=utf-8"),
    "/sw.js": ("phone/sw.js", "text/javascript; charset=utf-8"),
    "/manifest.webmanifest": ("phone/manifest.webmanifest", "application/manifest+json"),
    **{"/%s.js" % n: ("phone/%s.js" % n, "text/javascript; charset=utf-8") for n in ("twin", "three", "faces", "wifi", "figure", "az", "lang")}, "/go2.bin": ("phone/go2.bin", "application/octet-stream"), "/human.bin": ("phone/human.bin", "application/octet-stream"),
    **{"/%s.webp" % n: ("phone/%s.webp" % n, "image/webp") for n in ("logo", "scene", "neo-stand")},
    "/font-latin.woff2": ("phone/font-latin.woff2", "font/woff2"), "/font-latin-ext.woff2": ("phone/font-latin-ext.woff2", "font/woff2"),
    **{"/icon-%s.png" % n: ("phone/icon-%s.png" % n, "image/png") for n in ("180", "192", "512", "maskable")},
}


MOST = {"/api/talk": 4_000_000, "/api/people": 12_200_000}       # bytes in one request: a recording; 6 pictures of 1.5 MB as base64


class Shots:
    """Single pictures. Through a tunnel a stream piles up on the way, and he would be driven by what was there seconds ago. The phone asks for the next
    one when it has the last one, so it always gets the newest. The camera goes on while somebody asks."""
    def __init__(self, frames, keep=3.0):
        self.frames, self.keep, self.cond = frames, keep, threading.Condition()
        self.jpeg, self.n, self.asked, self.on = None, 0, -1e9, False

    def _run(self):
        try:
            for j in self.frames():
                with self.cond:
                    self.jpeg, self.n = j, self.n + 1
                    self.cond.notify_all()
                    if time.monotonic() - self.asked > self.keep:
                        return
        finally:
            with self.cond:
                self.on, self.jpeg = False, None                  # never an old one when somebody comes back

    def newer(self, than, wait=1.5):
        """-> (the newest picture after number than, its number), or (None, 0)"""
        than = int(than) if str(than).isdigit() and len(str(than)) < 15 else -1
        with self.cond:
            self.asked = time.monotonic()
            if not self.on:
                self.on = True
                threading.Thread(target=self._run, daemon=True, name="shots").start()
            self.cond.wait_for(lambda: self.jpeg is not None and self.n != than, wait)
            return (self.jpeg, self.n) if self.jpeg is not None and self.n != than else (None, 0)


class TLSServer(ThreadingHTTPServer):
    """HTTPS. The handshake happens in the thread of that phone, so a slow one does not block the others."""
    context = None

    def get_request(self):
        s, addr = super().get_request()
        s.settimeout(15.0)
        return self.context.wrap_socket(s, server_side=True, do_handshake_on_connect=False), addr

    def handle_error(self, request, client_address):
        pass                                      # broken handshakes are normal (http on the https port, phone gone)


def serve(ctl, port, tls=None):
    """tls: (certificate file, key file, port) for a second, encrypted address."""
    class H(BaseHTTPRequestHandler):
        # One connection for many questions. The app asks 5-12 times a second: with a new one each time, one lost packet at its beginning cost a
        # whole second (phones wait that long before they try again), and the app said "I lost Neo" on good Wi-Fi.
        protocol_version, timeout, disable_nagle_algorithm = "HTTP/1.1", 15.0, True

        def _pictures(self):                      # a stream has no length: it ends with its connection
            self.close_connection = True
            try:                                  # on a slow line pictures must be left out, not queue up: he would be driven by what was there seconds ago
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
            except OSError:
                pass
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()

        def log_message(self, *a):
            pass

        def _far(self):
            """Came through the tunnel (remote_setup.sh): from a program on Neo, but for somebody else. -> that address, or None"""
            if self.client_address[0] != "127.0.0.1":
                return None
            if ((self.headers.get("Host") or "").rsplit(":", 1)[0] in ("127.0.0.1", "localhost")
                    and not any(k.lower().startswith(("x-forwarded", "forwarded", "cf-", "x-real-ip", "via")) for k in self.headers.keys())):
                return None
            return login.FAR + (self.headers.get("Cf-Connecting-Ip") or "?")[:45]      # Cloudflare writes this one itself

        def _inside(self):
            """Logged in, or a program on Neo himself (ears.py). ctl.login is None only in tests and simulations.
            A tunnel or proxy on Neo also comes from 127.0.0.1, with people from anywhere behind it: it brings their address or asks for another name."""
            return ctl.login is None or self.client_address[0] == "127.0.0.1" and self._far() is None or ctl.login.inside(self.headers.get("Cookie"))

        def _send(self, code, ctype, data, cookie=None):
            self.send_response(code)
            if cookie is not None:
                self.send_header("Set-Cookie", login.cookie(cookie, self._far() is not None))
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            file = PHONE.get(self.path.split("?")[0])
            if self.path.split("?")[0] == "/classic" and not self._inside():      # the old panel has no login page of its own
                self.send_response(302)
                self.send_header("Location", "/login")
                self.send_header("Content-Length", "0")
                self.end_headers()
            elif file is not None:                                  # the app's own files: nothing private in them
                with open(os.path.join(HERE, file[0]), "rb") as f:
                    self._send(200, file[1], f.read())
            elif self.path == "/neo-ca.crt" and tls is not None:            # public: what a phone has to trust, see make_cert.sh
                try:
                    with open(os.path.join(os.path.dirname(tls[0]), "neo-ca.crt"), "rb") as f:
                        self._send(200, "application/x-x509-ca-cert", f.read())
                except OSError:
                    self._send(404, "text/plain", b"Run ./make_cert.sh on the robot first")
            elif self.path == "/api/login":
                self._send(200, "application/json", json.dumps({"set": ctl.login is None or ctl.login.is_set(), "in": self._inside()}).encode())
            elif not self._inside():                                # everything below: cameras, map, names, status
                self._send(401, "application/json", b'{"ok": false, "error": "Please log in", "login": true}')
            elif self.path in ("/api/status", "/api/status?panel=1"):      # ?panel=1: panels opened before 2026-12-22
                self._send(200, "application/json", json.dumps(ctl.api("/api/status", {})).encode())
            elif self.path == "/api/status?app=1":        # the phone, 4-5 times a second: without what only the old panel draws (76 of 80 KB)
                d = ctl.api("/api/status", {})
                d = dict(d, clk=time.monotonic(), far=self._far() is not None, status={k: v for k, v in (d.get("status") or {}).items() if k not in ("grid", "pts", "cpts")})
                self._send(200, "application/json", json.dumps(d).encode())
            elif self.path in ("/api/people", "/api/people?short=1"):              # names are not in the status, that everybody asks for all the time
                self._send(200, "application/json", json.dumps(ctl.people(self.path.endswith("=1"))).encode())
            elif self.path == "/api/wifi":
                self._send(200, "application/json", json.dumps(ctl.wifi_json()).encode())
            elif self.path == "/api/people/new":
                self._send(200, "application/json", json.dumps(ctl.new_faces()).encode())
            elif self.path.startswith("/api/figure?"):              # the likeness of somebody he knows: like the photos, and only while that person is stored
                data = ctl.figure(parse_qs(self.path.partition("?")[2]).get("of", [""])[0])
                if data is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                for k, v in (("Content-Type", "application/octet-stream"), ("Content-Encoding", "gzip"), ("Content-Length", str(len(data))), ("Cache-Control", "no-store")):
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(data)
            elif self.path.startswith("/api/map.png"):
                self._send(200, "image/png", ctl.map_png())
            elif self.path.startswith("/api/scene.json"):
                q = parse_qs(self.path.partition("?")[2])
                have = q.get("have", ["0"])[0]
                self._send(200, "application/json", json.dumps(ctl.scene_json(int(have) if have.isdigit() else 0, "me" in q)).encode())
            elif self.path.startswith("/api/view.json"):
                self._send(200, "application/json", json.dumps(ctl.view_json("wide" in self.path)).encode())
            elif self.path.startswith("/shot?") and not getattr(ctl.args, "sim", False):      # one picture: over the internet, see Shots
                j, n = ctl.shots["wide" in self.path].newer(parse_qs(self.path.partition("?")[2]).get("n", ["-1"])[0])
                if j is None:
                    self._send(503, "text/plain", b"no picture yet")
                    return
                self.send_response(200)
                for k, v in (("Content-Type", "image/jpeg"), ("Content-Length", str(len(j))), ("Cache-Control", "no-store"), ("X-N", str(n))):
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(j)
            elif self.path.startswith(("/front", "/both")) and not getattr(ctl.args, "sim", False):
                self._pictures()
                try:
                    for j in ctl.both_frames("wide" in self.path) if self.path.startswith("/both") else ctl.front_frames():
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            elif self.path.startswith("/stream") and ctl.cam is not None:
                self._pictures()
                try:
                    for j in ctl.cam.stream_frames():
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0) or 0)
            ctype = self.headers.get("Content-Type", "")
            origin = self.headers.get("Origin")
            if origin and origin != "null" and origin.split("//")[-1] != self.headers.get("Host") or origin == "null":
                self.close_connection = True      # some other web page open on that phone tries to drive the robot
                self.send_error(403)
                return
            if self.path not in ("/api/login", "/api/stop") and not self._inside():       # STOP works for everybody
                self.close_connection = True      # what was sent is not read
                self._send(401, "application/json", b'{"ok": false, "error": "Please log in", "login": true}')
                return
            if not 0 <= n <= (4000 if self.path == "/api/login" else MOST.get(self.path, 100_000)):
                self.close_connection = True
                self.send_error(413)
                return
            if self.path == "/api/talk":
                self._send(200, "application/json", json.dumps(ctl.talk(self.rfile.read(n))).encode())
                return
            if self.path == "/api/status_short":          # for ears.py: not a panel, so no heartbeat
                st = ctl.audio.status() if ctl.audio is not None else {}
                self._send(200, "application/json", json.dumps({"playing": bool(st.get("playing") or st.get("megaphone"))}).encode())
                return
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(body, dict):
                    body = {}
            except ValueError:
                body = {}
            if self.path == "/api/login":
                res, token = ctl.login.ask(body, self._far() or self.client_address[0], self.headers.get("Cookie"), self._far() is not None) if ctl.login is not None else ({"ok": True}, None)
                self._send(200, "application/json", json.dumps(res).encode(), token)
                return
            if self.path == "/api/stop":            # he stops first. Only then, whoever is not logged in is told nothing about him
                res = ctl.api("/api/stop", {})
                try:
                    inside = self._inside()
                except Exception:  # noqa: BLE001  a damaged login must not get in the way of STOP
                    inside = False
                self._send(200, "application/json", json.dumps(res if inside else {"ok": bool(res.get("ok"))}).encode())
                return
            if self.path == "/api/joy" and self._far() is not None and "at" not in body:       # cannot be checked for being late
                self._send(200, "application/json", b'{"ok": false, "late": true}')
                return
            try:
                res = ctl.api(self.path, body)
            except (TypeError, ValueError) as e:
                res = {"ok": False, "error": str(e)}
            self._send(200, "application/json", json.dumps(res).encode())

    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print("[WEB] http://<jetson-ip>:{}".format(port), flush=True)
    if tls is not None:
        import ssl
        try:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(tls[0], tls[1])
            sec = TLSServer(("0.0.0.0", tls[2]), H)
        except (OSError, ssl.SSLError) as e:      # a bad certificate must not keep the robot from starting
            ctl.log("HTTPS is off: {}".format(e))
            return
        sec.context, sec.daemon_threads = ctx, True
        threading.Thread(target=sec.serve_forever, daemon=True).start()
        ctl.https = tls[2]
        print("[WEB] https on port {}".format(tls[2]), flush=True)


def main():
    ap = argparse.ArgumentParser(description="Go2: random wandering + control by web panel/remote")
    ap.add_argument("--iface", default="eth0", help="network interface towards the Go2")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--tls-cert", help="certificate file: the app also on https (hold to talk, push messages, full install)")
    ap.add_argument("--tls-key", help="its private key")
    ap.add_argument("--tls-port", type=int, default=8443)
    ap.add_argument("--auto", action="store_true", help="start wandering at once")
    ap.add_argument("--speed", type=float, default=0.3, help="wandering speed, m/s")
    ap.add_argument("--manual-speed", type=float, default=0.5, help="joystick speed, m/s")
    ap.add_argument("--max-speed", type=float, default=0.8, help="highest speed in the panel, m/s")
    ap.add_argument("--resume-after", type=float, default=3.0,
                    help="seconds after releasing the joystick/remote until wandering goes on")
    ap.add_argument("--no-pauses", action="store_true", help="no random stops while wandering")
    ap.add_argument("--need-panel", action="store_true", help="stop wandering when the web panel is closed")
    ap.add_argument("--dry-run", action="store_true", help="send no motion commands to the robot")
    ap.add_argument("--sim", action="store_true", help="test without a robot: a simulated room")
    ap.add_argument("--sim-scene", default="room", choices=["room", "tight", "deadend"], help="simulated scene")
    ap.add_argument("--fresh-map", action="store_true", help="do not load the saved map")
    ap.add_argument("--keep-builtin-avoid", action="store_true",
                    help="leave the Go2's built-in obstacle avoidance on (default: off while the program runs, restored on exit)")
    ap.add_argument("--rate", type=float, default=10.0, help="control rate, Hz")
    ap.add_argument("--no-camera", action="store_true", help="do not open the RealSense camera (no following)")
    ap.add_argument("--no-cam-obstacles", action="store_true", help="do not use camera points as obstacles")
    ap.add_argument("--objects", default=os.path.join(HERE, "models", "objects.engine"), help="object model for the names in the app, made by get_objects.sh; optional")
    ap.add_argument("--model", default=os.path.join(HERE, "models", "yolov8n-pose.engine"),
                    help="YOLOv8-pose model (.engine on the Jetson, .onnx on a PC)")
    ap.add_argument("--follow-dist", type=float, default=1.5, help="distance kept to the person while following, m")
    ap.add_argument("--cam-height", type=float, default=None, help="camera height above the floor, m (measured if not given)")
    ap.add_argument("--cam-up", type=float, default=0.0, help="depth camera mounted looking up, deg; its IMU corrects this if it has one")
    ap.add_argument("--no-front-camera", action="store_true", help="people and furniture with the depth camera only")
    ap.add_argument("--cam-x", type=float, default=0.30, help="how far the camera is ahead of the body centre, m")
    ap.add_argument("--volume", type=int, default=None,
                    help="Go2 speaker volume 0-10, only at the start (the robot beeps when it changes); untouched if not given")
    ap.add_argument("--motor-hot", type=float, default=heat.HOT, help="leg motors, deg C: it lies down to cool (hips 8 more)")
    ap.add_argument("--undock-soc", type=int, default=UNDOCK_SOC, help="leave the charger at this battery level, %%")
    ap.add_argument("--lidar-on-charging", action="store_true", help="leave the LiDAR on while charging (default: off below 85%%)")
    ap.add_argument("--greet", action="store_true",
                    help="while wandering: greet people, give a card to strangers who raise a hand (off by default)")
    ap.add_argument("--stt", default="http://127.0.0.1:8769", help="speech-to-text (GigaAM, started by run_ears.sh), for hold to talk in the app")
    ap.add_argument("--card-for-new", action="store_true", help="with --greet: new people get a card without raising a hand")
    ap.add_argument("--faces", action="store_true", help="with --greet: recognise people stored with faces.py")
    ap.add_argument("--life", action="store_true",
                    help="lives like a dog in a room: strolls, stands about, sits, naps by a wall (instead of exploring all the time)")
    ap.add_argument("--moods", action="store_true", help="sleepy / excited / curious: changes speed and sounds")
    ap.add_argument("--idle-habits", action="store_true", help="now and then stretch, look around or sit when nobody is near")
    ap.add_argument("--demo-gestures", action="store_true", help="the dance is part of the party too (needs free floor around the robot)")
    ap.add_argument("--no-audio", action="store_true", help="do not use the Go2 speaker")
    ap.add_argument("--dispenser-host", default="carddispenser.local", help="address of the card dispenser (ESP32)")
    ap.add_argument("--no-dispenser", action="store_true", help="do not use the card dispenser")
    args = ap.parse_args()

    if args.sim:
        from sim_robot import SimRobot
        robot = SimRobot(args.sim_scene)
    else:
        from robot_io import RobotIO
        robot = RobotIO(args.iface)

    ctl = Controller(args, robot)
    if not args.sim:
        ctl.box = blackbox.BlackBox(os.path.join(HERE, "logs"))          # read-only, own thread
    if not args.sim and not args.dry_run:
        import lights
        ctl.lights = lights.Lights(log=ctl.log)          # light only, own thread
    if not args.no_audio:
        # audio only, own thread; --dry-run still plays sound (it only blocks motion), --sim does not touch DDS
        from audio_player import AudioPlayer
        ctl.audio = AudioPlayer(args.iface, os.path.join(HERE, "sounds"), args.volume,
                                log=ctl.log, dry_run=args.sim).start()
    if not args.sim:
        ctl.login = login.Login(log=ctl.log)
        ctl.log("Login: " + ("needed for the app" if ctl.login.is_set() else "NO PASSWORD YET. Open the app and choose one"))
        ctl.links = alerts.Links(args.stt, ctl.log)
    ctl.alerts = alerts.Alerts(None if args.sim else alerts.Push(log=ctl.log), ctl.log)
    if args.faces and not args.sim and ctl.cam is not None:
        from faces import Eyes, FaceID
        ctl.faces = FaceID(ctl.log, camera=Eyes(ctl.cam))
        ctl.log("Faces: {} people known".format(len(ctl.faces.book.people)))
        if ctl.audio is not None:
            hellos = hello.Hellos(os.path.join(HERE, "faces", "hello"), ctl.audio, ctl.log)
            ctl.faces.changed = lambda: hellos.want([p["call"] for p in ctl.faces.book.list()])
            ctl.faces.changed()
    if not args.no_dispenser and not args.sim:
        # Wi-Fi only, own thread; --dry-run blocks robot motion, NOT the dispenser
        from dispenser import Dispenser
        ctl.disp = Dispenser(args.dispenser_host, log=ctl.log).start()
    if not args.sim:
        ctl.wifi = wifi.Wifi(ctl.log, ctl.disp, ctl.wifi_done, args.port).start()              # looks only while its page is open
    # pkill/systemd send SIGTERM: turned into KeyboardInterrupt so that StopMove goes out in the finally block
    # (otherwise the robot is left with the last Move command)
    def _on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _on_term)
    serve(ctl, args.port, (args.tls_cert, args.tls_key, args.tls_port) if args.tls_cert and args.tls_key else None)
    # The Go2's built-in obstacle avoidance blocks forward/backward motion at ~0.3 m - the robot cannot back out of a dead end.
    # Off while the program runs (the planner + safety_filter avoid obstacles), put back as it was on exit.
    avoid_prev = None
    if not args.sim and not args.dry_run and not args.keep_builtin_avoid and hasattr(robot, "set_builtin_avoid"):
        avoid_prev = robot.set_builtin_avoid(False)
        ctl.log("Go2 built-in obstacle avoidance switched off" + (" (it was on before)" if avoid_prev else ""))
    if not args.sim and not args.dry_run:
        from lidar_switch import LidarSwitch
        ctl.lidar_sw = LidarSwitch()
        time.sleep(1.5)                   # a message sent before the robot listens is lost (seen 21:48)
        ctl._dock_action("lidar_on")      # a restart on the pad must not leave it off: nobody would switch it on
    ctl.log("Ready. Wandering: " + ("ON" if args.auto else "OFF")
            + (" [DRY-RUN: the robot will not move]" if args.dry_run else "")
            + (" [SIMULATION]" if args.sim else ""))
    try:
        sys.setswitchinterval(0.001)      # else each small calculation of the control loop waits up to 5 ms for every busy thread
        threading.Thread(target=ctl.watch_loop, name="watch", daemon=True).start()
        ctl.run()
    except KeyboardInterrupt:
        pass
    finally:
        if not args.dry_run:
            robot.stop()
        if avoid_prev:
            robot.set_builtin_avoid(True)
        if ctl.cam is not None:
            ctl.cam.stop()


if __name__ == "__main__":
    main()
