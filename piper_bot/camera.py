"""Grab frames from the wrist camera, report rate/sharpness, save the last one."""
import sys, time
import cv2
from .config import CAMERA, OUT
dev = sys.argv[1] if len(sys.argv) > 1 else CAMERA
name = sys.argv[2] if len(sys.argv) > 2 else "camera"
out = OUT / f"{name}.jpg"
cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
good, frame, t = 0, None, time.monotonic()
for i in range(60):
    ok, f = cap.read()
    if i == 20: t, good = time.monotonic(), 0
    if ok: good, frame = good + 1, f
dt = time.monotonic() - t
cap.release()
if frame is None: sys.exit(f"no frames from {dev}")
g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
cv2.imwrite(str(out), frame)
print(dev, frame.shape, f"{good}/40 frames, {good/dt:.1f} fps, mean {g.mean():.0f}, sharpness {cv2.Laplacian(g, cv2.CV_64F).var():.0f}\nsaved {out}")
