"""Raise to staging, wait for a red cube in the camera, grind, go back to rest.

  python -m piper_bot.pepper detect          camera only: say when the cube is seen, save the view
  python -m piper_bot.pepper sim             whole sequence on a simulated arm, cube "appears" after 2 s
  python -m piper_bot.pepper run [--grinds N] [--pose demo|staging] [--wait SECONDS] [--slow]

A window shows the camera and whether pepper is needed (--no-window to hide it). In
`detect` the banner follows the cube as a preview; nothing is grinding.

One grind = the grinder turned 120 deg and back. Default 3 grinds, "demo" pose (staging
height, turned to face the viewer). No cube within --wait seconds, or Ctrl-C while
waiting: it goes back to rest without grinding. A fault while moving: it stops and holds.
"""
import argparse
import collections
import json
import math
import signal
import threading
import time

import cv2
import numpy as np

from . import rest
from .bringup import HZ, MAX_TEMP, OUT, Abort, Arm
from .config import CAMERA
from .model import BODY
from .stage import Real
from .view import Viewer

TICKS = 4096 / 360
# The tool is the gripper motor. Its stored range is 2040..3511 (129 deg); stay just inside.
TOOL_HI, GRIND_DEG = 3500, 120.0
TOOL_LO = round(TOOL_HI - GRIND_DEG * TICKS)
TOOL_SPEED = 60.0           # deg/s peak
TOOL_MAX_ERR = 25.0         # deg behind: jammed
ARM_MAX_ERR = 5.0           # deg the arm may be pushed while grinding


def find_cube(frame):
    """Biggest solid red blob as (x, y, w, h), or None."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 110, 70), (10, 255, 255)) | cv2.inRange(hsv, (168, 110, 70), (180, 255, 255))
    k = np.ones((7, 7), np.uint8)
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
    best = max(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea, default=None)
    if best is None:
        return None
    area, hull = cv2.contourArea(best), cv2.contourArea(cv2.convexHull(best))
    return cv2.boundingRect(best) if area > 0.002 * mask.size and area > 0.75 * hull else None


class Camera:
    """Reads in a thread; seen() is true once the cube is in 8 of the last 10 frames."""

    def __init__(self, viewer=None):
        self.viewer = viewer
        self.cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.hits, self.frame, self.box, self.stamp = collections.deque(maxlen=10), None, None, time.monotonic()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.done.is_set():
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            box = find_cube(f)
            self.hits.append(box is not None)
            self.frame, self.box, self.stamp = f, box or self.box, time.monotonic()
            if self.viewer:
                self.viewer.show(f, box)

    def clear(self):
        self.hits.clear()

    def seen(self):
        if time.monotonic() - self.stamp > 2:
            raise TimeoutError("camera stopped delivering frames")
        return sum(self.hits) >= 8

    def save(self, name):
        if self.frame is None:
            return
        f = self.frame.copy()
        if self.seen():
            x, y, w, h = self.box
            cv2.rectangle(f, (x, y), (x + w, y + h), (0, 255, 0), 3)
        cv2.imwrite(str(OUT / name), f)
        print("saved", OUT / name)

    def close(self):
        self.done.set()
        self.thread.join(timeout=2)
        self.cap.release()


def raise_arm(arm, M, target, slow=False):
    q0 = {n: v for n, v in arm.read().items() if n in BODY}
    lo, hi = arm.limits["shoulder_pan"]
    if not lo <= q0["shoulder_pan"] <= hi:
        raise Abort(f"base is at {q0['shoulder_pan']:.1f} deg, outside {lo:.1f}..{hi:.1f}: turn it back by hand first")
    if not rest.near(q0, rest.pose("rest", q0["shoulder_pan"]), 8):
        raise Abort(f"not at the resting pose: { {n: round(v, 1) for n, v in q0.items()} }")
    above, tilted = rest.waypoints(M, q0["shoulder_pan"])
    up = rest.pose(target, q0["shoulder_pan"])
    v = (4.0, 6.0) if slow else (rest.UP, rest.UP)
    path = [("lift", above, v[0]), ("raise", tilted, v[0]), ("straighten", up, v[1])]
    if abs(rest.pose(target)["shoulder_pan"] - q0["shoulder_pan"]) > 1:
        path.append(("turn base", rest.pose(target), v[1]))
    rest.check_path(M, q0, path)
    # it may start a few degrees off the saved pose: the first move must only go up from there
    lows = [M.lowest({n: q0[n] + (above[n] - q0[n]) * k / 16 for n in BODY}) for k in range(17)]
    if min(lows) < lows[0] - 1:
        raise Abort(f"the lift would dip {lows[0] - min(lows):.0f} mm towards the table first")
    return q0, path


def set_tool(arm, raw):
    arm.bus.sync_write("Goal_Position", {"gripper": int(round(raw))}, normalize=False)


def tool_now(arm):
    return arm.sync("Present_Position", normalize=False)["gripper"]


def grind(arm, times, log):
    """Turn the tool there and back `times` times. The arm is watched but not commanded."""
    hold = arm.read()
    speed = arm.sync("Goal_Velocity", normalize=False)["gripper"]
    try:
        # The tool may rest just outside its range; the motor would snap back, so limit its speed.
        arm.bus.write("Goal_Velocity", "gripper", 200, normalize=False, num_retry=3)
        p = tool_now(arm)
        set_tool(arm, min(max(p, TOOL_LO), TOOL_HI))
        arm.bus.enable_torque(["gripper"])
        a = min(max(p, TOOL_LO), TOOL_HI)
        tool_move(arm, "to start", a, TOOL_HI, 15.0, hold, log)
        arm.bus.write("Goal_Velocity", "gripper", speed, normalize=False, num_retry=3)
        for k in range(times):
            x = tool_now(arm)
            lo = tool_move(arm, f"grind {k + 1} out", TOOL_HI, TOOL_LO, TOOL_SPEED, hold, log)
            hi = tool_move(arm, f"grind {k + 1} back", TOOL_LO, TOOL_HI, TOOL_SPEED, hold, log)
            print(f"grind {k + 1}: turned {(lo - x) / TICKS:+.0f} then {(hi - lo) / TICKS:+.0f} deg", flush=True)
    finally:
        arm.bus.disable_torque(["gripper"])
        arm.bus.write("Goal_Velocity", "gripper", speed, normalize=False, num_retry=3)


def tool_move(arm, label, a, b, speed, hold, log):
    dur, start, peak = max(0.5, math.pi / 2 * abs(b - a) / TICKS / speed), time.monotonic(), 0
    while True:
        t = time.monotonic() - start
        ref = a + (b - a) * 0.5 * (1 - math.cos(math.pi * min(1, t / dur)))
        set_tool(arm, ref)
        pos, load = tool_now(arm), abs(int(arm.sync("Present_Load", normalize=False)["gripper"]))
        now, peak = arm.read(), max(peak, load)
        log.append([label, round(t, 3), round(ref), pos, load])
        # "to start" may begin up to ~25 deg out of range, so allow it time to come in
        if abs(pos - ref) / TICKS > (40 if label == "to start" and t < 3 else TOOL_MAX_ERR):
            raise Jam(f"{label}: tool is {(pos - ref) / TICKS:+.0f} deg behind, load {load / 10:.0f} %")
        push = {n: round(now[n] - hold[n], 1) for n in BODY}
        if max(map(abs, push.values())) > ARM_MAX_ERR:
            raise Abort(f"{label}: grinding pushed the arm {push}")
        if arm.stop:
            raise Abort("interrupted")
        if t > dur + 0.5 and (abs(pos - b) / TICKS < 3 or t > dur + 2):
            print(f"  {label}: ended {(pos - b) / TICKS:+.1f} deg off, peak load {peak / 10:.0f} %", flush=True)
            return pos
        time.sleep(max(0, 1 / HZ - (time.monotonic() - start - t)))


class Jam(RuntimeError):
    pass


def wait_for_cube(arm, cam, seconds):
    cam.clear()  # only count frames taken from here
    print(f"waiting up to {seconds:.0f} s for a red cube", flush=True)
    end, next_temp = time.monotonic() + seconds, 0
    while time.monotonic() < end:
        if cam.seen():
            print("red cube seen", flush=True)
            return True
        if arm.stop:
            arm.stop = False
            print("stopped waiting")
            return False
        if time.monotonic() > next_temp:
            t = arm.sync("Present_Temperature", normalize=False)
            if max(t.values()) > MAX_TEMP:
                print("too hot to keep holding:", t)
                return False
            next_temp = time.monotonic() + 2
        time.sleep(0.05)
    print("no cube seen")
    return False


def run(arm, cam, grinds, target, wait, viewer=None, slow=False):
    M, rows, log, moving = Real(), [], [], False
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: setattr(arm, "stop", True))
    try:
        t0 = time.monotonic()
        cam.seen()
        q0, path = raise_arm(arm, M, target, slow)
        moving = True
        arm.torque_on()
        # take up the elbow's sag before the first move, so it does not press on the table
        off = {n: -3.0 if n == "elbow_flex" else 0.0 for n in BODY}
        arm.move("preload", q0, {n: q0[n] + off[n] for n in BODY})
        rest.run(arm, path, q0, off, rows, t0)
        print("at", target, flush=True)
        try:
            found = wait_for_cube(arm, cam, wait)
            cam.save("pepper_view.jpg")
            if found:
                if viewer:
                    viewer.grinding = True
                try:
                    grind(arm, grinds, log)
                finally:
                    if viewer:
                        viewer.grinding = False
        except (Jam, TimeoutError) as e:
            print("NOT GRINDING:", e)
        rest.lower(arm, M, rows, t0, slow)
        moving = False
    except BaseException as e:
        if moving:
            rest.freeze(arm, e)
        raise
    finally:
        rest.save_rows("pepper", rows)
        (OUT / "pepper_grind.json").write_text(json.dumps(log))
        cam.close()
        arm.bus.disconnect(disable_torque=False)


def detect(viewer, seconds=30):
    cam, was, end = Camera(viewer), None, time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            time.sleep(0.2)
            if cam.seen() != was:
                was = cam.seen()
                if viewer:
                    viewer.grinding = was
                print("cube:", was, cam.box if was else "", flush=True)
        cam.save("pepper_view.jpg")
    finally:
        cam.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=("detect", "sim", "run"))
    p.add_argument("--grinds", type=int, default=3)
    p.add_argument("--pose", choices=("demo", "staging"), default="demo")
    p.add_argument("--wait", type=float, default=60)
    p.add_argument("--slow", action="store_true", help="the original, slower moves")
    p.add_argument("--no-window", action="store_true")
    a = p.parse_args()
    viewer = None if a.no_window else Viewer()
    try:
        if a.mode == "detect":
            detect(viewer)
        elif a.mode == "sim":
            from .fake import FakeArm, FakeCamera
            run(FakeArm(), FakeCamera(viewer=viewer), a.grinds, a.pose, a.wait, viewer, a.slow)
        else:
            run(Arm(BODY), Camera(viewer), a.grinds, a.pose, a.wait, viewer, a.slow)
    finally:
        if viewer:
            print("window frames shown:", viewer.shown.value)
            viewer.close()
