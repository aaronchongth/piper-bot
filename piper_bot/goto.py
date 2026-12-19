"""From a held pose: raise the wrist at constant tilt, then turn the grinder vertical. Torque stays on.

  python -m piper_bot.goto plan|go [up_mm] [forward_mm]      relative to the present pose

Stops and holds if: >6 deg off the path, correction at its cap, or load over 60 %.
"""
import csv
import json
import math
import signal
import sys
import time

from .bringup import HZ, MAX_LOAD, MAX_TEMP, OUT, Abort, Arm
from .level import solve, wrist
from .model import BODY
from .stage import Real

KI, CAP, PATH_ERR, SPEED = 1.2, 12.0, 6.0, 6.0
RAMP = 1.0                        # s to reach and to leave a steady speed
LEAD_UP, LEAD_DOWN = -8.0, -2.5   # deg of elbow correction; about where it starts to rise or sink


def steady_profile(t, dur):
    """0..1 with constant speed between two smooth RAMP-long ends."""
    def ramp(x):  # distance covered x s into a speed ramp, in units of cruise speed
        return x / 2 - RAMP / (2 * math.pi) * math.sin(math.pi * x / RAMP)
    total = dur - RAMP
    if t >= dur:
        return 1.0
    if t < RAMP and t <= dur - RAMP:
        return ramp(t) / total
    if t <= dur - RAMP:
        return (t - RAMP / 2) / total
    return (total - ramp(dur - t)) / total


def check(M, label, q0, q1, err, limits):
    rows = [M.look({n: q0[n] + (q1[n] - q0[n]) * k / 8 for n in BODY}) for k in range(9)]
    low, gap = min(r["low"][0] for r in rows), min(r["gap"][0] for r in rows)
    why = [f"{n} limit" for n in BODY if not limits[n][0] <= q1[n] <= limits[n][1]]
    why += ["unreachable"] * int(err > 2) + ["dips"] * int(low < rows[0]["low"][0] - 2) + ["too close to the arm"] * int(gap < 20)
    print(f"{label}: tilt {rows[0]['tilt']:.1f} -> {rows[-1]['tilt']:.1f}, lowest point {rows[0]['low'][0]:.0f} -> "
          f"{rows[-1]['low'][0]:.0f} mm, min gap {gap:.0f} mm, target { {n: round(q1[n], 1) for n in BODY} } {why or 'ok'}", flush=True)
    if why:
        raise Abort("preflight failed")


def follow(arm, label, q0, q1, off, rows, t0, speed=SPEED, tol=0.5, settle=1.0):
    """Move with a slow weight correction; ends once settled.

    speed: a number for a cosine ease with that peak (deg/s), or {joint: deg/s} for a steady
    speed with smooth 1 s ends. The steady form also moves the elbow's weight correction most
    of the way to what it needs going up or down, instead of waiting for it to build up.
    """
    steady = isinstance(speed, dict)
    if steady:
        cruise = max(abs(q1[n] - q0[n]) / speed[n] for n in BODY)
        dur, off0 = max(cruise, RAMP) + RAMP, off["elbow_flex"]
        bend = q1["elbow_flex"] - q0["elbow_flex"]
        lead = None if abs(bend) < 5 else min(off0, LEAD_UP) if bend < 0 else max(off0, LEAD_DOWN)
    else:
        dur = max(1.0, math.pi / 2 * max(abs(q1[n] - q0[n]) for n in BODY) / speed)
    led = 0.0
    peak, start, settled = {n: 0 for n in BODY}, time.monotonic(), 0
    while True:
        t = time.monotonic()
        if steady:
            s = steady_profile(t - start, dur)
            if lead is not None:
                f = min(1.0, (t - start) / RAMP)
                off["elbow_flex"] += (f - led) * (lead - off0)
                led = f
        else:
            s = 0.5 * (1 - math.cos(math.pi * min(1, (t - start) / dur)))
        ref = {n: q0[n] + s * (q1[n] - q0[n]) for n in BODY}
        arm.bus.sync_write("Goal_Position", {n: ref[n] + off[n] for n in BODY})
        now = arm.read()
        load = {n: int(v) for n, v in arm.sync("Present_Load", normalize=False).items()}
        rows.append([round(t - t0, 3), label, *(round(d[n], 2) for d in (ref, now, off) for n in BODY), *(load[n] for n in BODY)])
        e = {n: ref[n] - now[n] for n in BODY}
        for n in BODY:
            if abs(e[n]) > 0.3:
                off[n] += KI * e[n] / HZ
            peak[n] = max(peak[n], abs(load[n]))
            if abs(e[n]) > PATH_ERR or abs(off[n]) > CAP or abs(load[n]) > MAX_LOAD:
                raise Abort(f"{label}: {n} path error {e[n]:.1f}, correction {off[n]:.1f} deg, load {load[n]}")
        if arm.stop:
            raise Abort("interrupted")
        settled = settled + 1 if t - start > dur and max(map(abs, e.values())) < tol else 0
        if settled > HZ * settle:
            break
        if t - start > dur + 8:
            raise Abort(f"{label}: did not settle, {e}")
        time.sleep(max(0, 1 / HZ - (time.monotonic() - t)))
    print(f"{label}: done, error { {n: round(v, 2) for n, v in e.items()} }, peak load {peak}", flush=True)


def main(mode, up=50.0, fwd=0.0):
    M, arm = Real(), Arm(BODY)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: setattr(arm, "stop", True))
    rows, moving = [], False
    try:
        on = arm.sync("Torque_Enable", normalize=False)
        if any(on[n] != 1 for n in BODY):
            raise Abort("arm is not holding")
        p0 = {n: v for n, v in arm.read().items() if n in BODY}
        goal = arm.sync("Goal_Position")
        off = {n: float(goal[n]) - p0[n] for n in BODY}
        (r, h), _ = wrist(M, p0)
        a, ea = solve(M, p0, r + fwd, h + up, level=False)
        b, eb = solve(M, a, r + fwd, h + up, level=True)
        check(M, "raise", p0, a, ea, arm.limits)
        check(M, "straighten", a, b, eb, arm.limits)
        if mode != "go":
            return
        moving, t0 = True, time.monotonic()
        follow(arm, "raise", p0, a, off, rows, t0)
        follow(arm, "straighten", a, b, off, rows, t0)
        now, L0 = arm.read(), M.look(p0)
        L = M.look(now)
        print(f"wrist up {wrist(M, now)[0][1] - h:.0f} mm, tilt {L0['tilt']:.1f} -> {L['tilt']:.1f} deg, "
              f"grinder outlet {L['tip'][2] - L0['tip'][2]:+.0f} mm")
        f = OUT / "staging_pose.json"
        f.write_text(json.dumps({**json.loads(f.read_text()), "staging": b, "measured": {n: now[n] for n in BODY},
                                 "weight_correction": off}, indent=1))
        temps = arm.sync("Present_Temperature", normalize=False)
        print("HOLDING, torque on. load", arm.sync("Present_Load", normalize=False), "temp", temps,
              "WARNING hot" if max(temps.values()) > MAX_TEMP else "")
    except BaseException as e:
        if moving:
            raw = {n: v for n, v in arm.sync("Present_Position", normalize=False).items() if n in BODY}
            arm.bus.sync_write("Goal_Position", raw, normalize=False)
            print("STOPPED, HOLDING WITH TORQUE ON:", e)
        raise
    finally:
        if rows:
            with open(OUT / f"goto_{time.strftime('%Y%m%d_%H%M%S')}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "step", *(f"{p}_{n}" for p in ("ref", "pos", "corr", "load") for n in BODY)])
                w.writerows(rows)
        arm.bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("plan", "go"):
        sys.exit(__doc__)
    main(sys.argv[1], *map(float, sys.argv[2:4]))
