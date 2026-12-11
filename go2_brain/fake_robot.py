"""Robotsuz test üçün saxta robot: əmrləri yalnız yadda saxlayır."""
import time

import gestures


class FakeRobot:
    battery = 100
    cloud_frame = "fake"

    def __init__(self):
        self.last_cmd = None
        self.remote = False

    def remote_active(self):
        return self.remote

    def yaw(self):
        return 0.0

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
        if gestures.method_name(name) is None:
            return gestures.UNKNOWN
        self.last_cmd = (name, time.time())
        return 0

    def motion_mode(self):
        return "fake"
