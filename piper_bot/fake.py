"""Simulated arm and camera for `pepper.py sim`: joints chase their goals.

The elbow's weight and friction are matched to the real logs: load is 4.8 % per deg of lag, it
starts to rise at STUCK, rises at (lag - RISING) / 0.54 deg/s, and sinks below 2 deg.
"""
import json
import threading
import time

import cv2
import numpy as np

from . import rest
from .bringup import Arm
from .config import ARM_ID, ASSETS, CALIBRATION
from .model import BODY

RISING, STUCK = 8.2, 10.2  # deg of lag; reproduces the real slow run's 50 % peak
TABLE = rest.pose("rest")["elbow_flex"] + 0.2  # the table stops the elbow here


class FakeBus:
    def __init__(self, q, tool, jam=False):
        self.q, self.goal, self.on = {**q, "gripper": tool}, {}, set()
        self.reg = {"Goal_Velocity": 0, "Torque_Limit": 1000}
        self.t, self.jam, self.rising = time.monotonic(), jam, False

    def step(self):
        dt, self.t = time.monotonic() - self.t, time.monotonic()
        for n, g in self.goal.items():
            if n in self.on and not (self.jam and n == "gripper"):
                if n == "elbow_flex":
                    lag, v = self.q[n] - g, 0.0
                    if lag > (RISING if self.rising else STUCK):
                        v = -(lag - RISING) / 0.54
                    elif lag < 2.0:
                        v = min((2.0 - lag) / 0.1, 40.0)
                    self.rising = v < 0
                    self.q[n] = min(self.q[n] + v * dt, TABLE)
                    continue
                if n == "gripper":
                    g = min(max(g, 2040), 3511)
                self.q[n] += (g - self.q[n]) * min(1, 12 * dt)

    def sync_read(self, reg, normalize=True):
        self.step()
        if reg == "Present_Position":
            return {n: int(v) if n == "gripper" and not normalize else v for n, v in self.q.items()}
        if reg == "Goal_Position":
            return {n: self.goal.get(n, 0) for n in self.q}
        if reg == "Torque_Enable":
            return {n: int(n in self.on) for n in self.q}
        if reg == "Present_Load":
            lag = self.q["elbow_flex"] - self.goal.get("elbow_flex", self.q["elbow_flex"])
            return {n: int(48 * lag) if n == "elbow_flex" and n in self.on else 50 for n in self.q}
        return {n: {"Present_Load": 50, "Present_Temperature": 35}.get(reg, self.reg.get(reg, 0)) for n in self.q}

    def sync_write(self, reg, values, normalize=True):
        self.step()
        assert reg == "Goal_Position", reg
        self.goal.update(values)
        self.on |= set(values)  # like the real servos

    def write(self, reg, motor, value, normalize=True, num_retry=0):
        assert reg in self.reg, reg

    def enable_torque(self, names):
        self.on |= set(names)

    def disable_torque(self, names):
        self.on -= set(names)

    def disconnect(self, disable_torque=False):
        print("sim end: powered", sorted(self.on), "pose", {n: round(v, 1) for n, v in self.q.items()})


class FakeArm(Arm):
    def __init__(self, tool=3738, jam=False, **joints):
        self.names = BODY
        self.bus = FakeBus({**rest.pose("rest"), **joints}, tool, jam)
        cal = json.loads((CALIBRATION / f"{ARM_ID}.json").read_text())
        self.limits = {n: (-h + .5, h - .5) for n in BODY
                       for h in [(cal[n]["range_max"] - cal[n]["range_min"]) / 2 * 360 / 4095]}
        self.rows, self.t0, self.stop, self.retries = [], time.monotonic(), False, 0


class FakeCamera:
    """Plays a saved view; a red square is painted in once the cube has "appeared"."""

    def __init__(self, after=2.0, viewer=None):
        self.after, self.t, self.viewer, self.armed = after, time.monotonic(), viewer, False
        self.done = threading.Event()
        if viewer:
            threading.Thread(target=self._play, daemon=True).start()

    def _play(self):
        view = cv2.imread(str(ASSETS / "demo.jpg"))
        if view is None:
            view = np.full((720, 1280, 3), 90, np.uint8)
        while not self.done.wait(1 / 15):
            f, box = view.copy(), None
            if self.armed and self.seen():
                box = (560, 280, 150, 150)
                cv2.rectangle(f, (560, 280), (710, 430), (40, 40, 190), -1)
            self.viewer.show(f, box)

    def clear(self):
        self.t, self.armed = time.monotonic(), True

    def seen(self):
        return time.monotonic() - self.t > self.after

    def save(self, name):
        pass

    def close(self):
        self.done.set()
