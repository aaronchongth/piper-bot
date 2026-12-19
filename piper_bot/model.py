"""SO-101 + grinder wrist as a MuJoCo model: clearances and static load.

The payload is an envelope of primitives in the wrist part's frame F, mm: the roll axis is z
through x = y = 0, the gripper motor's shaft runs along y through x = 20, z = 24.35, and the
grinder lies along -y. F -> gripper body is (x, -y, -z).
"""
import math
import mujoco
import numpy as np

from .config import MJCF

BODY = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
# name, F min, F max (mm), mass kg. Grinder 0.4 kg was weighed; printed parts are estimates.
BOXES = [("spine", (-41, -208, -32), (-17, -19, 84), 0.10),
         ("cradle", (-41, -208, -35), (60, -148, 84), 0.10),
         ("grinder_body", (-14, -208, -10), (54, -118, 58), 0.28),
         ("fork_handle", (-26, -91, -22), (66, -22, 71), 0.17)]


class Model:
    def __init__(self):
        s = mujoco.MjSpec.from_file(str(MJCF))
        s.delete(s.body("moving_jaw_so101_v1"))
        g = s.body("gripper").add_body(name="payload")  # its own body: "gripper" has a fixed mass, which hides its geoms
        for name, lo, hi, mass in BOXES:
            lo, hi = np.array(lo) / 1e3, np.array(hi) / 1e3
            g.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=(hi - lo) / 2,
                       pos=(lo + hi) / 2 * [1, -1, -1], mass=mass)
        self.m = s.compile()
        self.d = mujoco.MjData(self.m)
        self.pay = [self.m.geom(b[0]).id for b in BOXES]
        near = {"payload", "gripper", "wrist"}  # bolted to, or adjacent to, the payload
        self.links = [i for i in range(self.m.ngeom)
                      if self.m.body(self.m.geom_bodyid[i]).name not in near | {"world"}]

    def _gap(self, box, mesh):
        """Smallest distance from a link mesh's vertices to a payload box, m.

        mj_geomDistance returned spurious zeros for these mesh/box pairs.
        """
        k = self.m.geom_dataid[mesh]
        if k < 0:
            return 1.0
        v = self.m.mesh_vert[self.m.mesh_vertadr[k]:][:self.m.mesh_vertnum[k]]
        w = v @ self.d.geom_xmat[mesh].reshape(3, 3).T + self.d.geom_xpos[mesh]
        p = (w - self.d.geom_xpos[box]) @ self.d.geom_xmat[box].reshape(3, 3)
        return float(np.linalg.norm(np.maximum(np.abs(p) - self.m.geom_size[box], 0), axis=1).min())

    def check(self, q):
        """q in LeRobot degrees -> dict(min_z mm, gap mm, gap_to, torque Nm)."""
        for n in BODY:
            self.d.joint(n).qpos[0] = math.radians(q[n])
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)
        zmin = min(self.d.geom_xpos[i][2] - np.abs(self.d.geom_xmat[i].reshape(3, 3)[2]) @ self.m.geom_size[i]
                   for i in self.pay)
        gap, who = min((self._gap(a, b), self.m.geom(a).name + "/" + self.m.body(self.m.geom_bodyid[b]).name)
                       for a in self.pay for b in self.links)
        out = self.d.geom("grinder_body").xpos
        return dict(min_z=round(zmin * 1e3), gap=round(gap * 1e3), gap_to=who,
                    grinder=(out * 1e3).round().astype(int).tolist(),
                    torque={n: round(float(self.d.joint(n).qfrc_bias[0]), 2) for n in BODY[1:4]})


if __name__ == "__main__":
    M = Model()
    now = dict(shoulder_pan=-11.9, shoulder_lift=-101.2, elbow_flex=96.4, wrist_flex=-31.4, wrist_roll=62.3)
    print("now", M.check(now))
    for n in BODY:
        for d in (-10, -5, 5, 10):
            print(f"{n:14}{d:+4}", M.check({**now, n: now[n] + d}))
    for r in (-90, 0, 90):
        print("roll", r, M.check({**now, "wrist_roll": r}))
    for a in (10, 20, 30, 40):
        print("fwd lift+elbow-", a, M.check({**now, "shoulder_lift": -101.2 + a, "elbow_flex": 96.4 - a / 2}))
