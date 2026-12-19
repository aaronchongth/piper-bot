"""The sequence and fault cases on the simulated arm, on a simulated clock.

  python tests/sim_cases.py          all cases, in parallel
  python tests/sim_cases.py CASE     one case
"""
import os
import pathlib
import subprocess
import sys
import tempfile
import time

CASES = "normal slow jam no_cube ctrl_c pan camera_lost".split()
if len(sys.argv) < 2:
    runs = [subprocess.Popen([sys.executable, __file__, c], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for c in CASES]
    bad = 0
    for c, r in zip(CASES, runs):
        text = r.communicate()[0]
        bad += r.returncode != 0
        print(text if r.returncode else text.strip().splitlines()[-1], flush=True)
    sys.exit(f"{bad} FAILED" if bad else 0)
if sys.argv[1] not in CASES:
    sys.exit(__doc__)

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")  # before numpy loads

from piper_bot import pepper, rest
from piper_bot.bringup import Abort
from piper_bot.fake import FakeArm, FakeBus, FakeCamera


class Clock:
    """Time moves only when the program sleeps or uses the bus, so CPU load cannot change a result."""
    now = 1000.0

    def sleep(self, s):
        self.now += max(s, 0)


clock = Clock()
time.monotonic, time.sleep = lambda: clock.now, clock.sleep
_read, _write = FakeBus.sync_read, FakeBus.sync_write
FakeBus.sync_read = lambda *a, **k: (clock.sleep(0.0015), _read(*a, **k))[1]
FakeBus.sync_write = lambda *a, **k: (clock.sleep(0.0005), _write(*a, **k))[1]
case, out = sys.argv[1], pathlib.Path(tempfile.mkdtemp(prefix="piper-bot-"))
pepper.OUT = rest.OUT = out
arm, cam, wait = FakeArm(), FakeCamera(1.0), 20
grinds = []
real_grind = pepper.grind
pepper.grind = lambda *a: (grinds.append(1), real_grind(*a))
AT_REST = True
if case == "jam":
    arm = FakeArm(jam=True, tool=3400)
elif case == "no_cube":
    cam, wait = FakeCamera(1e9), 2
elif case == "ctrl_c":
    cam = FakeCamera(1e9)

    def seen():
        arm.stop = arm.stop or (cam.waiting and time.monotonic() - cam.t > 1)
        return False
    cam.waiting, real_clear = False, cam.clear

    def clear():
        real_clear()
        cam.waiting = True
    cam.seen, cam.clear = seen, clear
elif case == "pan":
    arm, AT_REST = FakeArm(shoulder_pan=-70.7), None
elif case == "camera_lost":
    n = [0]

    def seen():
        n[0] += 1
        if n[0] > 3:
            raise TimeoutError("camera stopped delivering frames")
        return False
    cam.seen = seen
saved = []
rest.save_rows = lambda name, rows: saved.extend(rows)
err = None
try:
    pepper.run(arm, cam, 1, "demo", wait, slow=case == "slow")
except Abort as e:
    err = e
pos = arm.sync("Present_Position")
if AT_REST:
    assert err is None, err
    assert rest.near(pos, rest.pose("rest", pos["shoulder_pan"]), 1), pos
    assert bool(grinds) == (case in ("jam", "normal", "slow"))
else:
    assert err and "base is at" in str(err), err
steps = list(dict.fromkeys(r[1] for r in saved))
total = {}
for s in steps:
    q = [r for r in saved if r[1] == s]
    way = "down" if s in ("tilt back", "lower", "approach", "set down") else "up"
    total[way] = total.get(way, 0) + q[-1][0] - q[0][0]
    print(f"STAGE {s:11} {q[-1][0] - q[0][0]:5.1f} s  peak elbow load {max(abs(r[-3]) for r in q) / 10:.0f} %  "
          f"worst elbow path error {max(abs(r[4] - r[9]) for r in q):.1f} deg")
print("STAGE total", {k: round(v, 1) for k, v in total.items()})
assert not arm.bus.on, arm.bus.on
print("PASS", case, "|", err or "ended at rest, torque off")
