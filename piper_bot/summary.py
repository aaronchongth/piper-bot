"""Peak load, peak tracking error and loop rate from a bringup CSV (default: newest)."""
import csv, sys
from .config import OUT
f = sys.argv[1] if len(sys.argv) > 1 else max(OUT.glob("*.csv"), key=lambda p: p.stat().st_mtime)
R = list(csv.DictReader(open(f)))
print(f, len(R), "samples")
for n in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"):
    load = max(R, key=lambda r: abs(int(r["load_" + n])))
    k = (3511 - 2040) * 360 / 4096 / 100 if n == "gripper" else 1  # percent -> deg
    err = max(R, key=lambda r: abs(float(r["pos_" + n]) - float(r["cmd_" + n])))
    print(f"{n:14} peak load {abs(int(load["load_" + n])) / 10:5.1f}% ({load['step']}), "
          f"peak error {(float(err['pos_' + n]) - float(err['cmd_' + n])) * k:+5.2f} deg ({err['step']})")
