"""Pose with the grinder vertical, the wrist (gripper body) at a given height and reach."""
import math

import mujoco
import numpy as np

from .model import BODY

VARS = ("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


def wrist(M, q):
    for n in BODY:
        M.d.joint(n).qpos[0] = math.radians(q[n])
    mujoco.mj_kinematics(M.m, M.d)
    b = M.d.body("gripper")
    a = math.radians(-q["shoulder_pan"])
    p, down = b.xpos * 1e3, b.xmat.reshape(3, 3)[:, 1].copy()
    return np.array([p[0] * math.cos(a) + p[1] * math.sin(a), p[2]]), down


def solve(M, seed, reach, height, level=True):
    """reach/height of the wrist in mm. level: grinder axis straight down; else keep the tilt."""
    q = dict(seed)
    want = np.array([0, 0, -1.0]) if level else wrist(M, seed)[1]

    def res(x):
        p, down = wrist(M, {**q, **dict(zip(VARS, x))})
        return np.r_[p - [reach, height], 200 * (down - want)]
    x = np.array([q[n] for n in VARS], float)
    for _ in range(80):
        r = res(x)
        J = np.array([(res(x + h) - r) / .01 for h in .01 * np.eye(4)]).T
        x -= np.clip(np.linalg.solve(J.T @ J + 1e-2 * np.eye(4), J.T @ r), -4, 4)
    return {**q, **dict(zip(VARS, map(float, x)))}, float(np.linalg.norm(res(x)))
