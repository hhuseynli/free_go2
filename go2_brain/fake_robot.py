"""Fake robot for tests without a robot: only remembers the commands."""
import time


class FakeRobot:
    battery = 100
    battery_ma = -2000
    charging_now = False      # tests set this

    def charging(self):
        return self.charging_now

    cloud_frame = "fake"

    def __init__(self):
        self.last_cmd = None
        self.remote = False

    def remote_active(self):
        return self.remote

    def yaw(self):
        return 0.0

    def pose(self):
        return None

    def velocity(self):
        return None

    def lidar_points_base(self):
        return None

    def move(self, vx, vy, wz):
        self.last_cmd = ("move", vx, vy, wz, time.time())
        return 0

    def stop(self):
        self.last_cmd = ("stop", time.time())
        return 0

    def action(self, name):
        self.last_cmd = (name, time.time())
        return 0

    def motion_mode(self):
        return "fake"
