"""Get off the charger when it is charged: stand up, back straight out, done. Computes only; wander.py sends the motion
through the same step (and the same obstacle checks) as docking."""
import dock40


class Undock(dock40.DockRun):
    BACK_M = 1.0                 # m to back out; at least MIN_M must be free, on floor the map has seen
    MIN_M = 0.5
    PATIENCE_S = 120.0           # someone stands behind it, or the LiDAR is not back yet

    def __init__(self, now, log=print, why="Charged", asked=False, sure=False):
        """asked: somebody pressed the button, no second try by itself. sure: they looked, the floor behind is free. After a restart on
        the pad Neo has never seen it. What is on the map there still stops him; the LiDAR is blind straight behind."""
        super().__init__(now, log)
        self.asked, self.sure = asked, sure
        self.why, self.balanced, self.stood = why, False, False
        self.log("[undock] " + why)
        self._enter("getup", now)
        self.begun = now

    def active(self):
        return self.phase not in ("failed", "docked", "left")

    def step(self, now, p, yaw, charging, camera_ok=True, still=True, view=None, pose=None, obs=None):
        if not self.active():
            return "stop", None, self.result
        self.now = now
        if self.phase == "move":
            cmd = self._moving(now, pose)
            if self.phase == "search":                     # DockRun looks for the tag after a move: here the job is done
                self.phase, self.result = "left", "Left the charger"
                self.log("[undock] left the charger")
                return "stop", None, self.result
            return cmd
        if not self.stood:
            self.stood = True
            return "stop", "standup", "Standing up"
        if now - self.since < 3.0 and not self.balanced:
            return "stop", None, "Standing up"
        if not self.balanced:
            self.balanced = True
            return "stop", "balancestand", "Standing up"
        if now - self.since < self.GETUP_S:
            return "stop", None, "Standing up"
        if now - self.begun > self.PATIENCE_S:
            return self.fail("Cannot back off the charger: no free, known floor behind")
        if pose is None or view is None or pose[3:4] != ("lidar",):
            return "stop", None, "Waiting for the LiDAR position"
        self.pose, self.view = pose, view
        free, _ = self._free(-1, 0, self.BACK_M)
        if free < self.MIN_M:
            return "stop", None, "Waiting for free floor behind"
        return self._start_move(now, -1, 0, free, self.why)

    def _free(self, ux, uy, metres):
        return super()._free(ux, uy, metres, unknown=self.sure)

    def _wait_again(self, now):
        self._enter("getup", now)
        self.since = now - self.GETUP_S                    # it stands already
        return "stop", None, "Waiting for free floor behind"

    def _make_space(self, now, why):                       # never sideways: the pad's stand is there
        return self._wait_again(now)

    def _again(self, why):
        return self._wait_again(self.now)
