"""Live camera window for pepper.py.

It runs in its own process and frames are dropped when it is busy, so a slow, stuck or
closed window cannot hold up the arm.
"""
import math
import multiprocessing as mp
import queue
import random
import signal
import time

import cv2

SIZE = (960, 540)
IDLE, GRINDING = "No pepper needed", "Pepper needed, grinding..."
FONTS = ("/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")
_r = random.Random(7)
SPECKS = [(_r.random(), _r.random(), _r.uniform(0.35, 0.9), _r.uniform(2, 5)) for _ in range(90)]


def font(size):
    from PIL import ImageFont
    for f in FONTS:
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def render(rgb, box, grinding, t, fnt):
    """rgb: SIZE image; box: (x, y, w, h) as fractions of the frame, or None."""
    from PIL import Image, ImageDraw
    W, H = SIZE
    img = Image.fromarray(rgb).convert("RGBA")
    over = Image.new("RGBA", img.size)
    d = ImageDraw.Draw(over)
    pulse = 0.5 + 0.5 * math.sin(t * 6)
    color = (200 + int(40 * pulse), 45, 35) if grinding else (38, 120, 80)
    if grinding:
        for x, phase, speed, r in SPECKS:
            px = x * W + 6 * math.sin(t * 3 + phase * 9)
            py = ((phase + t * speed) % 1.1 - 0.05) * H
            d.ellipse((px - r, py - r, px + r, py + r), fill=(22, 17, 14, 255), outline=(150, 130, 110, 200))
    if box:
        x, y, w, h = box[0] * W, box[1] * H, box[2] * W, box[3] * H
        d.rounded_rectangle((x - 6, y - 6, x + w + 6, y + h + 6), 10, outline=(255, 235, 90, 255), width=4)
    d.rectangle((0, H - 84, W, H), fill=(*color, 225))
    if grinding:
        d.rectangle((0, 0, W - 1, H - 1), outline=(*color, 255), width=6 + int(6 * pulse))
    d.text((W / 2, H - 42), GRINDING if grinding else IDLE, font=fnt, fill="white", anchor="mm")
    return Image.alpha_composite(img, over).convert("RGB")


def _window(q, shown):
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl-C is for the arm program
    import tkinter as tk

    from PIL import ImageTk
    root = tk.Tk()
    root.title("piper-bot")
    root.resizable(False, False)
    label = tk.Label(root, bd=0, width=SIZE[0], height=SIZE[1], bg="black")
    label.pack()
    fnt, last, t0 = font(42), [None], time.monotonic()

    def tick():
        try:
            last[0] = q.get_nowait()
        except queue.Empty:
            pass
        if last[0] is not None:
            photo = ImageTk.PhotoImage(render(*last[0], time.monotonic() - t0, fnt))
            label.configure(image=photo)
            label.image = photo
            shown.value += 1
        root.after(33, tick)
    tick()
    root.mainloop()


class Viewer:
    def __init__(self):
        ctx = mp.get_context("spawn")  # fork would share the arm's serial port
        self.q, self.shown, self.grinding = ctx.Queue(maxsize=1), ctx.Value("i", 0), False
        self.q.cancel_join_thread()
        self.proc = ctx.Process(target=_window, args=(self.q, self.shown), daemon=True)
        self.proc.start()

    def show(self, frame, box):
        """Never blocks; frame is BGR at any size, box in its pixels."""
        if self.q.full() or not self.proc.is_alive():
            return
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(cv2.resize(frame, SIZE, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
        try:
            self.q.put_nowait((rgb, box and (box[0] / w, box[1] / h, box[2] / w, box[3] / h), self.grinding))
        except queue.Full:
            pass

    def close(self):
        if self.proc.is_alive():
            self.proc.terminate()
        self.proc.join(timeout=2)
