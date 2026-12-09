"""Robotsuz test üçün saxta robot: əmrləri yalnız yadda saxlayır."""
import time


class FakeRobot:
    battery = 100
    cloud_frame = "fake"

    def __init__(self):
        self.last_cmd = None
        self.remote = False
        # Fake battery: tests change these fields to simulate the dock.
        self.bms = {"soc": 100, "current_ma": 0, "status": 0, "power_v": 28.0, "power_a": 0.0}
        self.bms_t = time.time()

    def set_bms(self, t=None, **fields):
        """Simulate a new BMS sample, for example set_bms(soc=55, current_ma=1500)."""
        self.bms.update(fields)
        self.battery = self.bms["soc"]
        self.bms_t = time.time() if t is None else t

    def bms_sample(self):
        return dict(self.bms), self.bms_t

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
        self.last_cmd = (name, time.time())
        return 0

    def motion_mode(self):
        return "fake"
