"""Small-motion bring-up of velma_arm with the grinder wrist.

  python -m piper_bot.bringup plan   preflight only: reads positions, no writes, no motion
  python -m piper_bot.bringup hold   torque on at the present pose, check nothing moves, torque off
  python -m piper_bot.bringup lift   hold, raise the grinder off the table with the elbow, lower it back
  python -m piper_bot.bringup full   lift, then nudge every joint and turn the grinder, then lower it back

Starts and ends with the grinder resting on the table. If a check fails while it is
raised, the arm stops and HOLDS with torque on; it is never dropped.
"""
import csv
import json
import math
import signal
import sys
import time

from .config import OUT, connect
from .model import BODY, Model

ALL = BODY + ("gripper",)
HZ, SPEED = 30.0, 10.0      # deg/s peak
MAX_ERR = 8.0               # deg, blocked joint
MAX_LOAD = 600              # of 1000
MAX_TEMP = 55
GRIP_DEG = (3511 - 2040) * 360 / 4096 / 100   # deg per gripper percent
LIFT = -15.0                # elbow


class Abort(RuntimeError):
    pass


def plan(mode, start):
    """List of (label, target) from the start pose."""
    if mode == "hold":
        return []
    up = {**start, "elbow_flex": start["elbow_flex"] + LIFT}
    steps = [("lift: elbow", up)]
    if mode in ("full", "plan"):
        for n, d in (("shoulder_pan", 6), ("shoulder_pan", -6), ("wrist_flex", -8), ("wrist_flex", 4),
                     ("wrist_roll", -8), ("wrist_roll", 4), ("shoulder_lift", 5)):
            steps += [(f"{n} {d:+d}", {**up, n: up[n] + d}), (f"{n} back", up)]
        steps += [("grinder -10 deg", {**up, "gripper": up["gripper"] - 10 / GRIP_DEG}), ("grinder back", up)]
    return steps + [("lower", start)]


def preflight(steps, start, limits):
    M = Model()
    base = M.check(start)
    print("start", base)
    q0, ok = start, True
    for label, q1 in steps:
        pts = [M.check({n: q0[n] + (q1[n] - q0[n]) * k / 8 for n in BODY}) for k in range(9)]
        z, gap = min(p["min_z"] for p in pts), min(p["gap"] for p in pts)
        raised = "lift" not in label.split(":")[0] and label != "lower"
        bad = [n for n in BODY if not limits[n][0] <= q1[n] <= limits[n][1]]
        bad += ["grinder range"] * (not 0 <= q1["gripper"] <= 100)
        good = not bad and gap >= 12 and z >= base["min_z"] + (20 if raised else -1)
        ok &= good
        print(f"{'ok ' if good else 'BAD'} {label:20} lowest {z - base['min_z']:+4d} mm vs start, "
              f"self gap {gap} mm, end torque {pts[-1]['torque']} {bad or ''}")
        q0 = q1
    if not ok:
        raise Abort("preflight failed, nothing moved")


class Arm:
    def __init__(self, names=ALL):
        self.names = names  # joints that are powered and commanded
        self.bus = connect()
        if not self.bus.is_calibrated:
            raise Abort("calibration does not match the motors")
        cal = self.bus.calibration
        self.limits = {n: (-h + .5, h - .5) for n in BODY
                       for h in [(cal[n].range_max - cal[n].range_min) / 2 * 360 / 4095]}
        self.rows, self.t0, self.stop, self.retries = [], time.monotonic(), False, 0

    def sync(self, reg, normalize=True, tries=4):
        """sync_read with a few retries: a read right after a write sometimes gets a corrupt reply."""
        for k in range(tries):
            try:
                return self.bus.sync_read(reg, normalize=normalize)
            except ConnectionError:
                self.retries += 1
                if k == tries - 1:
                    raise
                time.sleep(0.003)

    def read(self):
        return {n: float(v) for n, v in self.sync("Present_Position").items()}

    def deg_err(self, a, b):
        return {n: (a[n] - b[n]) * (GRIP_DEG if n == "gripper" else 1) for n in self.names}

    def torque_on(self):
        # The motors power up with Goal_Position 0: set goal = present first or they lunge.
        # Writing Goal_Position already switches torque on with these servos.
        raw = {n: v for n, v in self.sync("Present_Position", normalize=False).items() if n in self.names}
        self.bus.sync_write("Goal_Position", raw, normalize=False)
        back = self.sync("Goal_Position", normalize=False)
        if any(abs(back[n] - raw[n]) > 2 for n in self.names):
            raise Abort(f"goal did not take: {back} vs {raw}")
        self.bus.enable_torque(list(self.names))

    def monitor(self, cmd, label):
        now = self.read()
        load = {n: int(v) for n, v in self.sync("Present_Load", normalize=False).items()}
        err = self.deg_err(now, cmd)
        self.rows.append([round(time.monotonic() - self.t0, 3), label, *(round(cmd[n], 2) for n in self.names),
                          *(round(now[n], 2) for n in self.names), *(load[n] for n in self.names)])
        worst = max(self.names, key=lambda n: abs(err[n]))
        if abs(err[worst]) > MAX_ERR:
            raise Abort(f"{label}: {worst} is {err[worst]:+.1f} deg off its command")
        hot = [n for n in self.names if (abs(load[n]) & 0x3FF) > MAX_LOAD]
        if hot:
            raise Abort(f"{label}: high load on {hot}: {load}")
        if self.stop:
            raise Abort("interrupted")
        return now

    def move(self, label, a, b):
        delta = max(abs(v) for v in self.deg_err(b, a).values())
        n_steps = max(15, math.ceil(math.pi / 2 * delta / SPEED * HZ))
        for k in range(1, n_steps + 1):
            t = time.monotonic()
            s = 0.5 * (1 - math.cos(math.pi * k / n_steps))
            cmd = {n: a[n] + s * (b[n] - a[n]) for n in self.names}
            self.bus.sync_write("Goal_Position", cmd)
            self.monitor(cmd, label)
            time.sleep(max(0, 1 / HZ - (time.monotonic() - t)))
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            now = self.monitor(b, label)
            time.sleep(0.03)
        return now


def main(mode):
    arm = Arm()
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: setattr(arm, "stop", True))
    powered, results = False, []
    try:
        start = arm.read()
        print("start pose", {k: round(v, 1) for k, v in start.items()})
        steps = plan(mode, start)
        preflight(steps, start, arm.limits)
        if mode == "plan":
            return
        powered = True
        arm.torque_on()
        for _ in range(45):
            now = arm.monitor(start, "hold")
            time.sleep(1 / HZ)
        drift = arm.deg_err(now, start)
        print("hold: drift deg", {k: round(v, 2) for k, v in drift.items()})
        if max(map(abs, drift.values())) > 2:
            raise Abort("moved on torque-on")
        q, seen = start, now
        for label, target in steps:
            new = arm.move(label, q, target)
            want, got = arm.deg_err(target, q), arm.deg_err(new, seen)
            j = max(ALL, key=lambda n: abs(want[n]))
            temps = arm.sync("Present_Temperature", normalize=False)
            if max(temps.values()) > MAX_TEMP:
                raise Abort(f"hot: {temps}")
            err = arm.deg_err(new, target)
            results.append(dict(step=label, joint=j, commanded=round(want[j], 2), measured=round(got[j], 2),
                                final_error=round(err[j], 2), worst_error=round(max(err.values(), key=abs), 2)))
            print(results[-1], flush=True)
            q, seen = target, new
        arm.bus.disable_torque()
        powered = False
        time.sleep(0.5)
        print("torque off; moved after release, deg",
              {k: round(v, 2) for k, v in arm.deg_err(arm.read(), start).items()})
    except BaseException as e:
        if powered:
            raw = arm.sync("Present_Position", normalize=False)
            arm.bus.sync_write("Goal_Position", raw, normalize=False)
            print("STOPPED, HOLDING WITH TORQUE ON:", e)
        raise
    finally:
        if arm.rows:
            tag = f"{mode}_{time.strftime('%Y%m%d_%H%M%S')}"
            with open(OUT / f"{tag}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "step", *(f"{p}_{n}" for p in ("cmd", "pos", "load") for n in ALL)])
                w.writerows(arm.rows)
            (OUT / f"{tag}.json").write_text(json.dumps(results, indent=1))
            print("serial read retries:", arm.retries)
            print("log", OUT / f"{tag}.csv")
        arm.bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "plan"
    if mode not in ("plan", "hold", "lift", "full"):
        sys.exit(__doc__)
    main(mode)
