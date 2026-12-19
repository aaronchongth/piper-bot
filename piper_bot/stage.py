"""Raise the grinder from its resting pose, keeping its tilt, and HOLD there (torque stays on).

  python -m piper_bot.stage plan [up_mm] [forward_mm]   no writes, no motion
  python -m piper_bot.stage go   [up_mm] [forward_mm]

The grinder motor is left unpowered: it rests outside its configured range, so powering it
would twist the grinder. Shoulder pan and wrist roll hold still.
"""
import csv
import json
import math
import signal
import struct
import sys
import time

import mujoco
import numpy as np

from .bringup import HZ, OUT, Abort, Arm
from .config import PARTS
from .model import BODY, Model

TIP_F = np.array([20.0, -207.98, 24.35])   # centre of the grinder's output end, frame F, mm
PRELOAD = -3.0                             # deg of elbow goal, about its sag under the grinder


def stl(part, step=4.0):
    """Points over the surface of a printed part, mm, in its print pose."""
    b = (PARTS / f"{part}.stl").read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    t = np.frombuffer(b[84:], dtype=[("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")], count=n)["v"].reshape(-1, 3, 3)
    pts = [t.reshape(-1, 3)]
    for tri in t:
        k = int(np.ceil(max(np.linalg.norm(tri - np.roll(tri, 1, 0), axis=1)) / step))
        if k > 1:
            i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1))
            i, j = i[i + j <= k] / k, j[i + j <= k] / k
            pts.append(tri[0] + np.outer(i, tri[1] - tri[0]) + np.outer(j, tri[2] - tri[0]))
    return thin(np.vstack(pts), 3.0)


def thin(p, cell):
    return p[np.unique(np.round(p / cell).astype(int), axis=0, return_index=True)[1]]


def cylinder(r, y0, y1):
    a = np.linspace(0, 2 * math.pi, 60, endpoint=False)
    return np.array([(20 + r * math.cos(t), y, 24.35 + r * math.sin(t)) for y in np.arange(y1, y0, 4) for t in a])


class Real(Model):
    """Clearances from the real part meshes instead of the boxes."""

    def __init__(self):
        super().__init__()
        w, c, t = stl("wrist-m4"), stl("clamp-m4"), stl("cam-tip")
        f = {"frame": np.c_[w[:, 2] - 41, w[:, 1], -w[:, 0]],
             "clamp": np.c_[c[:, 0] + 20, -147.98 - c[:, 2], c[:, 1] + 24.35],
             "camera": t + [0, 0, 22],
             "fork": cylinder(46.3, -50, -79), "grinder": cylinder(34, -118, -208)}
        self.parts = {k: v * [1, -1, -1] / 1e3 for k, v in f.items()}
        self.lv = {}
        for g in self.links:
            k = self.m.geom_dataid[g]
            if k >= 0:
                v = self.m.mesh_vert[self.m.mesh_vertadr[k]:][:self.m.mesh_vertnum[k]]
                self.lv[g] = thin(v.astype(float), 0.004)

    def look(self, q):
        for n in BODY:
            self.d.joint(n).qpos[0] = math.radians(q[n])
        mujoco.mj_forward(self.m, self.d)
        b = self.d.body("gripper")
        R, o = b.xmat.reshape(3, 3), b.xpos
        world = {k: v @ R.T + o for k, v in self.parts.items()}
        low = min((v[:, 2].min() * 1e3, k) for k, v in world.items())
        gap = self.gap(world)
        tip = (R @ (TIP_F * [1, -1, -1] / 1e3) + o) * 1e3
        return dict(tip=tip, low=low, gap=gap, tilt=math.degrees(math.acos(-R[2, 1])))

    def gap(self, world):
        """Smallest point-to-point distance between payload parts and arm links, (mm, pair).

        Exact, but points that cannot beat the best distance so far are left out.
        """
        def closest(p, w):
            d2 = (p ** 2).sum(1)[:, None] + (w ** 2).sum(1) - 2 * p @ w.T
            return math.sqrt(max(d2.min(), 0))

        def ball(v):
            c = (v.min(0) + v.max(0)) / 2
            return c, np.linalg.norm(v - c, axis=1).max()
        links = {g: v @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g] for g, v in self.lv.items()}
        lb, pb = {g: ball(v) for g, v in links.items()}, {k: ball(v) for k, v in world.items()}
        pairs = sorted((np.linalg.norm(lb[g][0] - pb[k][0]) - lb[g][1] - pb[k][1], g, k) for g in links for k in world)
        name = lambda g, k: f"{k}/{self.m.body(self.m.geom_bodyid[g]).name}"
        best = min((closest(world[k][::15], links[g][::15]), name(g, k)) for _, g, k in pairs)
        for bound, g, k in pairs:
            if bound > best[0]:
                break
            p = world[k][np.linalg.norm(world[k] - lb[g][0], axis=1) - lb[g][1] <= best[0]]
            w = links[g][np.linalg.norm(links[g] - pb[k][0], axis=1) - pb[k][1] <= best[0]]
            if len(p) and len(w):
                best = min(best, (closest(p, w), name(g, k)))
        return best[0] * 1e3, best[1]

    def lowest(self, q):
        """Height of the payload's lowest point, mm."""
        self.tip(q)
        b = self.d.body("gripper")
        return min((v @ b.xmat.reshape(3, 3)[2]).min() + b.xpos[2] for v in self.parts.values()) * 1e3

    def tip(self, q):
        for n in BODY:
            self.d.joint(n).qpos[0] = math.radians(q[n])
        mujoco.mj_kinematics(self.m, self.d)
        b = self.d.body("gripper")
        t = (b.xmat.reshape(3, 3) @ (TIP_F * [1, -1, -1] / 1e3) + b.xpos) * 1e3
        a = math.radians(-q["shoulder_pan"])  # pan is positive clockwise seen from above
        return np.array([t[0] * math.cos(a) + t[1] * math.sin(a), t[2]])

    def solve(self, q, up, fwd):
        """Lift and elbow for the move; the wrist cancels them so the tilt is unchanged."""
        goal, s = self.tip(q) + [fwd, up], dict(q)
        bend = lambda dl, de: {**q, "shoulder_lift": q["shoulder_lift"] + dl, "elbow_flex": q["elbow_flex"] + de,
                               "wrist_flex": q["wrist_flex"] - dl - de}
        x = np.zeros(2)
        for _ in range(60):
            e = goal - self.tip(bend(*x))
            J = np.c_[[(self.tip(bend(*(x + h))) - self.tip(bend(*x))) / .01 for h in (np.array([.01, 0]), np.array([0, .01]))]].T
            x += np.clip(np.linalg.solve(J.T @ J + 1e-3 * np.eye(2), J.T @ e), -3, 3)
        return bend(*x), float(np.linalg.norm(goal - self.tip(bend(*x))))


def preflight(M, q0, q1, err, limits):
    rows = [M.look({n: q0[n] + (q1[n] - q0[n]) * k / 8 for n in BODY}) for k in range(9)]
    for k, r in enumerate(rows):
        print(f"  {k}/8 tip {r['tip'].round()} low {r['low'][0]:.0f} ({r['low'][1]}) gap {r['gap'][0]:.0f} mm "
              f"({r['gap'][1]}) tilt {r['tilt']:.1f}")
    why = []
    if err > 2:
        why.append(f"unreachable by {err:.0f} mm")
    why += [f"{n} limit" for n in BODY if q1[n] != q0[n] and not limits[n][0] <= q1[n] <= limits[n][1]]
    if any(b["low"][0] < a["low"][0] - 0.5 for a, b in zip(rows, rows[1:])):
        why.append("dips on the way up")
    if min(r["gap"][0] for r in rows) < min(10, rows[0]["gap"][0] - 1):
        why.append("gets too close to the arm")
    print("  target", {n: round(q1[n], 1) for n in BODY}, "->", why or "ok")
    return not why


def main(mode, up=50.0, fwd=0.0):
    M, arm = Real(), Arm(BODY)
    held, rows = False, {}
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: setattr(arm, "stop", True))
    try:
        start = arm.read()
        print("start", {k: round(v, 1) for k, v in start.items()})
        for f in ((fwd,) if mode == "go" else (fwd, fwd + 20, fwd + 40, fwd + 60)):
            print(f"up {up:.0f} forward {f:.0f}")
            q1, err = M.solve(start, up, f)
            ok = preflight(M, start, q1, err, arm.limits)
        if mode != "go":
            return
        if not ok:
            raise Abort("preflight failed, nothing moved")
        held = True
        arm.torque_on()
        for _ in range(30):
            now = arm.monitor(start, "hold")
            time.sleep(1 / HZ)
        if max(abs(now[n] - start[n]) for n in BODY) > 2:
            raise Abort("moved on torque-on")
        off = {n: 0.0 for n in BODY}
        off["elbow_flex"] = PRELOAD
        cmd = {n: start[n] + off[n] for n in BODY}
        arm.move("preload", start, cmd)
        goal = {n: q1[n] + off[n] for n in BODY}
        now = arm.move("raise", cmd, goal)
        for k in range(3):  # take out the sag: shift the goal by what is left
            left = {n: q1[n] - now[n] for n in BODY}
            print("error to target, deg", {n: round(v, 2) for n, v in left.items()}, flush=True)
            if max(map(abs, left.values())) < 0.4:
                break
            new = {n: goal[n] + float(np.clip(left[n], -2, 2)) for n in BODY}
            if max(abs(new[n] - q1[n]) for n in BODY) > 6:
                raise Abort("sag correction too large")
            now, goal = arm.move(f"trim {k + 1}", goal, new), new
        now = arm.read()
        a, b = M.look(start), M.look(now)
        print(f"raised {b['tip'][2] - a['tip'][2]:.0f} mm, tilt from vertical {a['tilt']:.1f} -> {b['tilt']:.1f} deg")
        print("now", {n: round(v, 1) for n, v in now.items()})
        (OUT / "staging_pose.json").write_text(json.dumps(
            dict(rest=start, staging_measured=now, staging_goal=goal), indent=1))
        print("HOLDING, torque on. loads", arm.sync("Present_Load", normalize=False),
              "temps", arm.sync("Present_Temperature", normalize=False))
    except BaseException as e:
        if held:
            raw = {n: v for n, v in arm.sync("Present_Position", normalize=False).items() if n in BODY}
            arm.bus.sync_write("Goal_Position", raw, normalize=False)
            print("STOPPED, HOLDING WITH TORQUE ON:", e)
        raise
    finally:
        if arm.rows:
            with open(OUT / f"stage_{time.strftime('%Y%m%d_%H%M%S')}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "step", *(f"{p}_{n}" for p in ("cmd", "pos", "load") for n in BODY)])
                w.writerows(arm.rows)
            print("serial read retries:", arm.retries)
        arm.bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("plan", "go"):
        sys.exit(__doc__)
    main(sys.argv[1], *map(float, sys.argv[2:4]))
