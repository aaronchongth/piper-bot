"""Save the staging pose, or turn the held arm about its base. Torque stays on.

  python -m piper_bot.pan save            store the held pose as "staging" in poses.json
  python -m piper_bot.pan go PAN_DEG [NAME]   turn to this pan angle (negative = anticlockwise from above), save as NAME
"""
import csv
import json
import signal
import sys
import time

from .bringup import OUT, Abort, Arm
from .config import POSES
from .goto import check, follow
from .model import BODY
from .stage import Real


def save(name, q, off):
    d = json.loads(POSES.read_text()) if POSES.exists() else {}
    d[name] = dict(joints={n: round(q[n], 2) for n in BODY}, weight_correction={n: round(off[n], 2) for n in BODY})
    POSES.write_text(json.dumps(d, indent=1) + "\n")
    print("saved", name, d[name]["joints"])


arm, rows, moving = Arm(BODY), [], False
for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, lambda *_: setattr(arm, "stop", True))
try:
    on = arm.sync("Torque_Enable", normalize=False)
    if any(on[n] != 1 for n in BODY):
        raise Abort("arm is not holding")
    q0 = {n: v for n, v in arm.read().items() if n in BODY}
    goal = arm.sync("Goal_Position")
    off = {n: float(goal[n]) - q0[n] for n in BODY}
    if sys.argv[1] == "save":
        save("staging", q0, off)
    elif sys.argv[1] == "go":
        q1 = {**q0, "shoulder_pan": float(sys.argv[2])}
        check(Real(), "pan", q0, q1, 0, arm.limits)
        moving = True
        follow(arm, "pan", q0, q1, off, rows, time.monotonic())
        now = arm.read()
        print(f"turned {now['shoulder_pan'] - q0['shoulder_pan']:+.1f} deg, now", {n: round(now[n], 1) for n in BODY})
        if len(sys.argv) > 3:
            save(sys.argv[3], now, off)
        print("HOLDING, torque on. load", arm.sync("Present_Load", normalize=False),
              "temp", arm.sync("Present_Temperature", normalize=False))
except BaseException as e:
    if moving:
        raw = {n: v for n, v in arm.sync("Present_Position", normalize=False).items() if n in BODY}
        arm.bus.sync_write("Goal_Position", raw, normalize=False)
        print("STOPPED, HOLDING WITH TORQUE ON:", e)
    raise
finally:
    if rows:
        with open(OUT / f"pan_{time.strftime('%Y%m%d_%H%M%S')}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "step", *(f"{p}_{n}" for p in ("ref", "pos", "corr", "load") for n in BODY)])
            w.writerows(rows)
    arm.bus.disconnect(disable_torque=False)
