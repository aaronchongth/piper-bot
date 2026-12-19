"""Lower the held arm onto the table at its present pan angle, then release torque.

Torque is faded in steps; if any joint slips >2.5 deg it goes back to full strength and holds.
The target is "rest" in poses.json (its pan angle is ignored).

  python -m piper_bot.rest plan   check the path from "demo" in the model only, no hardware
  python -m piper_bot.rest
"""
import csv
import json
import signal
import sys
import time

from .bringup import HZ, OUT, Abort, Arm
from .config import POSES
from .goto import follow
from .model import BODY
from .stage import Real

# deg/s. The elbow is near its limit going up: in simulation matched to the real arm it peaks at
# 55 % load at 4.5 deg/s and trips the 60 % stop at 6.
UP = {**dict.fromkeys(BODY, 10.0), "elbow_flex": 4.5}
DOWN = dict.fromkeys(BODY, 10.0)
LAND = dict.fromkeys(BODY, 5.0)
SLIP, FADE = 2.5, (500, 300, 200, 120, 60, 20)


def pose(name, pan=None):
    q = dict(json.loads(POSES.read_text())[name]["joints"])
    return q if pan is None else {**q, "shoulder_pan": pan}


def near(q, ref, tol):
    return all(abs(q[n] - ref[n]) <= tol for n in BODY)


def waypoints(M, pan):
    """(above, tilted): 50 and 100 mm over rest, at the resting tilt."""
    rest = pose("rest", pan)
    (above, e1), (tilted, e2) = M.solve(rest, 50, 40), M.solve(rest, 100, 40)
    if max(e1, e2) > 2:
        raise Abort("no path between rest and staging")
    return tuple({n: float(q[n]) for n in BODY} for q in (above, tilted))


def check_path(M, q0, path):
    floor_z, a = M.look(pose("rest", q0["shoulder_pan"]))["low"][0], q0
    for label, b, _ in path:
        L = [M.look({n: a[n] + (b[n] - a[n]) * k / 8 for n in BODY}) for k in range(9)]
        gaps, lows = [x["gap"][0] for x in L], [x["low"][0] for x in L]
        print(f"{label}: gap mm {[round(g) for g in gaps]} lowest mm {[round(z) for z in lows]} tilt {L[-1]['tilt']:.0f}", flush=True)
        if min(gaps) < 5:
            raise Abort(f"{label}: too close to the arm")
        if min(lows) < floor_z - 3:
            raise Abort(f"{label}: goes below the resting height")
        a = b


def path_down(M, q0, slow=False):
    pan = q0["shoulder_pan"]
    rest, (above, tilted) = pose("rest", pan), waypoints(M, pan)
    if near(q0, pose("staging", pan), 3):
        near_table = {n: above[n] + 0.75 * (rest[n] - above[n]) for n in BODY}
        path = ([("tilt back", tilted, 6.0), ("lower", above, 6.0), ("set down", rest, 4.0)] if slow else
                [("tilt back", tilted, DOWN), ("lower", above, DOWN), ("approach", near_table, DOWN), ("set down", rest, LAND)])
    elif near(q0, above, 5):  # stopped part-way down
        path = [("set down", rest, 4.0)]
    else:
        raise Abort("start from the staging pose: the path down is only checked from there")
    check_path(M, q0, path)
    return path


def held_offsets(arm):
    q0, goal = {n: v for n, v in arm.read().items() if n in BODY}, arm.sync("Goal_Position")
    return q0, {n: float(goal[n]) - q0[n] for n in BODY}


def run(arm, path, q0, off, rows, t0):
    for label, b, speed in path:
        through = isinstance(speed, dict) and b is not path[-1][1]  # only passing: no need to settle fully
        follow(arm, label, q0, b, off, rows, t0, speed=speed, tol=2.0 if through else 1.2, settle=0.2 if through else 0.5)
        q0 = b


def full_strength(arm):
    for n in BODY:
        arm.bus.write("Torque_Limit", n, 1000, normalize=False, num_retry=3)


def fade(arm):
    ref = arm.read()
    for lim in FADE:
        for n in BODY:
            arm.bus.write("Torque_Limit", n, lim, normalize=False, num_retry=3)
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            now = arm.read()
            slip = {n: round(now[n] - ref[n], 2) for n in BODY}
            if max(map(abs, slip.values())) > SLIP:
                raise Abort(f"not supported by the table: slipped {slip} at {lim / 10:.0f} % strength")
            time.sleep(0.01)


def lower(arm, M, rows, t0, slow=False):
    """From staging height to rest, torque off."""
    q0, off = held_offsets(arm)
    path, rest = path_down(M, q0, slow), pose("rest", q0["shoulder_pan"])
    run(arm, path, q0, off, rows, t0)
    # hand the weight to the table: take the weight correction out of the goal
    arm.move("unload", {n: rest[n] + off[n] for n in BODY}, rest)
    now = arm.read()
    print("on the table: error", {n: round(now[n] - rest[n], 2) for n in BODY}, flush=True)
    if max(abs(now[n] - rest[n]) for n in BODY) > 4:
        raise Abort("did not settle at the resting pose")
    fade(arm)
    arm.bus.disable_torque(list(BODY))
    full_strength(arm)
    time.sleep(0.5)
    end = arm.read()
    print("torque off; moved after release", {n: round(end[n] - now[n], 2) for n in BODY})


def freeze(arm, why):
    """Stop where it is and hold."""
    raw = {n: v for n, v in arm.sync("Present_Position", normalize=False).items() if n in BODY}
    arm.bus.sync_write("Goal_Position", raw, normalize=False)
    full_strength(arm)
    print("STOPPED, ARM HOLDING WITH TORQUE ON:", why)


def save_rows(name, rows):
    if rows:
        with open(OUT / f"{name}_{time.strftime('%Y%m%d_%H%M%S')}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "step", *(f"{p}_{n}" for p in ("ref", "pos", "corr", "load") for n in BODY)])
            w.writerows(rows)


def main():
    M = Real()
    if sys.argv[1:] == ["plan"]:
        path_down(M, pose("demo"))
        return
    arm, rows, moving = Arm(BODY), [], False
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: setattr(arm, "stop", True))
    try:
        on = arm.sync("Torque_Enable", normalize=False)
        if any(on[n] != 1 for n in BODY):
            raise Abort("arm is not holding")
        moving = True
        lower(arm, M, rows, time.monotonic())
    except BaseException as e:
        if moving:
            freeze(arm, e)
        raise
    finally:
        save_rows("rest", rows)
        arm.bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
