"""Write assets/piper_bot.xml (the arm with the grinder wrist) and the pictures in docs/. Also assets/piper_bot_d435.xml,
the same with a RealSense D435 as the overhead camera.

  uv run python tools/build_assembly.py

Run it again after changing a part, a pose in assets/poses.json or the masses in piper_bot/model.py.
Lengths here are mm in the wrist frame F; see docs/assembly.md.
"""
import json
import math
import os
import re

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from piper_bot.config import ASSETS, MJCF, POSES, ROOT
from piper_bot.model import BODY, BOXES
from piper_bot.view import font

AX, AZ, HORN, OUTLET = 20.0, 24.35, -18.78, -207.98   # gripper motor axis, horn face, grinder's output end
CAM, YAW = np.array([-56.34 - 1.5 * 0.5736, -220.25 + 1.5 * 0.8192, 45.0]), math.radians(35)  # on the plate's face
LOOK = np.array([math.sin(YAW), -math.cos(YAW), 0.0])
# part: (print pose -> F rotation, offset, colour, exploded-view offset)
PARTS = {
    "wrist-m4": ([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], (-41, 0, 0), (.80, .80, .84, 1), (0, 0, 0)),
    "clamp-m4": ([[1, 0, 0], [0, 0, -1], [0, 1, 0]], (AX, -147.98, AZ), (.95, .75, .20, 1), (90, 0, 0)),
    "cam-tip": (np.eye(3), (0, 0, 22), (.20, .60, .35, 1), (0, -50, 0)),
    "drive-v2": ([[1, 0, 0], [0, 0, -1], [0, 1, 0]], (AX, HORN, AZ), (.15, .40, .85, 1), (90, 0, 0)),
}
WOOD = (.45, .29, .16, 1)
# The overhead camera's mount, in the arm's base frame, mm. The base's ribs sit in the arm base's grooves and the mast
# clips into its left end. Pieces are drawn y up, x forward. piece: (offset in its own frame, colour)
PLATE = np.array([73.05, -2.4, 53.43])                       # arm base, from the ribs, grooves and screw holes
FOOT = PLATE + [-93.92, -5.0, -205.97]                        # against the arm base's end face, tabs in its slots
MAST = FOOT + [18.7, 188.1, 36.51]                            # the middle and top pieces share a frame
MOUNT = {"arm_base": (PLATE, (.80, .80, .84, 1)), "cam_mount_bottom": (FOOT, (.80, .80, .84, 1)),
         "cam_mount_middle": (MAST, (.15, .15, .17, 1)), "cam_mount_top": (MAST, (.15, .15, .17, 1))}
Y_UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])           # piece -> base
TILT = math.radians(25)                                       # the camera plate's, forward from straight down
DOWN = np.array([math.sin(TILT), 0, -math.cos(TILT)])
OVER = Y_UP @ (MAST + 179.83 * np.array([math.cos(TILT), math.sin(TILT), 0])) + 318.7 * -DOWN   # on the plate's back, between its screw holes
# Or a RealSense D435 on its own top piece (SO-ARM100 pull request 128), which is drawn in its print pose.
D435_TOP = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])       # print pose -> the mast pieces' frame
D435_OFF = MAST + [-12.7, 156, 126.35]
D435_LOOK = Y_UP @ [.3981, -.9173, .006]                      # out of the camera plate: 23.5 degrees forward from straight down
D435_BACK = Y_UP @ (MAST + [31.91, 369.03, .10])              # on the plate, midway between its two screw holes
D435 = (90, 25, 25.05)                                        # width, height, depth
D435_ZERO = 25.05 - 4.3                                       # depth is measured from here, in front of the camera's back
D435_LEFT = 17.5                                              # the left imager, where depth is seen from, off the middle
G = mujoco.mjtGeom


def quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).flatten())
    return q


ALONG_Y = quat([[1, 0, 0], [0, 0, 1], [0, -1, 0]])   # a cylinder's axis onto y
ALONG_X = quat([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])


def camera_axes(look, up):
    """MuJoCo cameras look along -z, with +y up in the picture."""
    return quat(np.c_[np.cross(look, up), up, -np.asarray(look)])


def build(explode=0.0, d435=False):
    s = mujoco.MjSpec.from_file(str(MJCF))
    s.modelname = "piper_bot"
    grip = s.body("gripper")
    for g in list(grip.geoms):
        if g.meshname == "wrist_roll_follower_so101_v1":
            s.delete(g)
    s.delete(s.body("moving_jaw_so101_v1"))     # takes the gripper joint and its actuator with it
    s.delete(s.mesh("wrist_roll_follower_so101_v1"))
    s.delete(s.mesh("moving_jaw_so101_v1"))

    def mm(v, off=(0, 0, 0)):
        return (np.array(v, float) + explode * np.array(off, float)) / 1e3

    def show(body, off=(0, 0, 0), **k):
        k["pos"] = mm(k["pos"], off)
        body.add_geom(contype=0, conaffinity=0, group=2, mass=0, **k)

    def part(body, name):
        R, t, rgba, off = PARTS[name]
        m = s.add_mesh(name=name, file=f"../../parts/{name}.stl", scale=[1e-3] * 3, inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        show(body, off, name=name, type=G.mjGEOM_MESH, meshname=m.name, pos=t, quat=quat(R), rgba=rgba)

    # the stock wrist part's placement, so F is exactly where that part's own frame was
    F = grip.add_body(name="grinder_wrist", pos=[0, -0.000218214, 0.000949706], quat=[0, 1, 0, 0])
    for n in ("wrist-m4", "clamp-m4", "cam-tip"):
        part(F, n)
    grinder = (210, 0, 0)
    show(F, grinder, name="grinder_body", type=G.mjGEOM_CYLINDER, size=[.034, .045, 0], pos=(AX, -162.97, AZ), quat=ALONG_Y, rgba=WOOD)
    cam_axes = camera_axes(LOOK, [0, 0, 1])
    show(F, (0, -90, 0), name="camera_board", type=G.mjGEOM_BOX, size=[.016, .016, .0025], pos=CAM + 2.5 * LOOK, quat=cam_axes, rgba=(.1, .45, .2, 1))
    show(F, (0, -90, 0), name="camera_lens", type=G.mjGEOM_CYLINDER, size=[.007, .006, 0], pos=CAM + 11 * LOOK, quat=cam_axes, rgba=(.05, .05, .05, 1))
    F.add_camera(name="wrist_cam", pos=mm(CAM + 18 * LOOK), quat=cam_axes, fovy=70.5)
    # z points out of the grinder, x is F's x
    F.add_site(name="outlet", pos=mm((AX, OUTLET, AZ)), quat=quat([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), size=[.003] * 3, group=3)

    tool = F.add_body(name="grinder_drive", pos=mm((AX, HORN, AZ)))
    half = math.radians((3511 - 2040) / 2 * 360 / 4096)
    tool.add_joint(name="gripper", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], range=[-half, half], damping=[1, 0, 0])
    # the fork's own frame: F shifted to the motor axis
    R, t, rgba, off = PARTS["drive-v2"]
    PARTS["drive-v2"] = (R, (0, 0, 0), rgba, off)
    part(tool, "drive-v2")
    PARTS["drive-v2"] = (R, t, rgba, off)
    show(tool, grinder, name="grinder_dome", type=G.mjGEOM_ELLIPSOID, size=[.033, .030, .033], pos=(0, -102, 0), rgba=WOOD)
    show(tool, grinder, name="grinder_stem", type=G.mjGEOM_CYLINDER, size=[.007, .018, 0], pos=(0, -58, 0), quat=ALONG_Y, rgba=WOOD)
    show(tool, grinder, name="grinder_handle", type=G.mjGEOM_CAPSULE, size=[.007, .026, 0], pos=(0, -42, 0), quat=ALONG_X, rgba=WOOD)

    # group 3: simple shapes that cover everything on the wrist, and carry the mass
    def cover(body, name, kind, size, pos, mass, q=(1, 0, 0, 0)):
        body.add_geom(name=name, type=kind, size=size, pos=mm(pos), quat=q, mass=mass, contype=0, conaffinity=0, group=3, rgba=(1, .3, .2, .3))
    for name, lo, hi, mass in BOXES:
        lo, hi = np.array(lo, float), np.array(hi, float)
        if name == "fork_handle":   # it turns: cover its sweep
            cover(tool, "cover_drive", G.mjGEOM_CYLINDER, [.0463, (hi - lo)[1] / 2e3, 0], (0, (lo + hi)[1] / 2 - HORN, 0), mass, ALONG_Y)
        else:
            cover(F, "cover_" + name, G.mjGEOM_BOX, (hi - lo) / 2e3, (lo + hi) / 2, mass)
    cover(F, "cover_camera", G.mjGEOM_BOX, [.036, .0315, .023], (-49, -211, 45), 0.02)

    over = s.body("base").add_body(name="overhead_mount")
    for n, (t, rgba) in MOUNT.items():
        r, folder = Y_UP, "overhead_cam_mount"
        if d435 and n == "cam_mount_top":
            t, r, folder = D435_OFF, Y_UP @ D435_TOP, "overhead_cam_mount_d435"
        m = s.add_mesh(name=n, file=f"../{folder}/{n}.stl", scale=[1e-3] * 3, inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        show(over, name=n, type=G.mjGEOM_MESH, meshname=m.name, pos=Y_UP @ t, quat=quat(r), rgba=rgba)
    if d435:
        look = D435_LOOK / np.linalg.norm(D435_LOOK)
        up = np.array([1, 0, 0]) - look[0] * look
        up /= np.linalg.norm(up)
        right, axes = np.cross(look, up), camera_axes(look, up)
        w, h, deep = D435
        # drawn 5 mm short: Gazebo's depth camera sits inside the housing, and would see its front from within
        drawn, silver = deep - 5, (.75, .76, .78, 1)
        middle = D435_BACK + drawn / 2 * look
        show(over, name="d435_body", type=G.mjGEOM_BOX, size=np.array([w - h, h, drawn]) / 2e3, pos=middle, quat=axes, rgba=silver)
        for n, side in ("left", -1), ("right", 1):
            show(over, name="d435_" + n, type=G.mjGEOM_CYLINDER, size=[h / 2e3, drawn / 2e3, 0], pos=middle + side * (w - h) / 2 * right, quat=axes, rgba=silver)
        show(over, name="d435_glass", type=G.mjGEOM_BOX, size=[(w - h) / 2e3, .008, .0003], pos=D435_BACK + drawn * look, quat=axes, rgba=(.05, .05, .05, 1))
        over.add_camera(name="overhead_cam", pos=mm(D435_BACK + D435_ZERO * look - D435_LEFT * right), quat=axes, fovy=58.3)
    else:
        # the board is on the plate's back and the lens comes through it
        axes = camera_axes(DOWN, [math.cos(TILT), 0, math.sin(TILT)])
        show(over, name="overhead_board", type=G.mjGEOM_BOX, size=[.016, .016, .0025], pos=OVER - 2.5 * DOWN, quat=axes, rgba=(.1, .45, .2, 1))
        show(over, name="overhead_lens", type=G.mjGEOM_CYLINDER, size=[.007, .006, 0], pos=OVER + 6 * DOWN, quat=axes, rgba=(.05, .05, .05, 1))
        over.add_camera(name="overhead_cam", pos=mm(OVER + 13 * DOWN), quat=axes, fovy=70.5)
    foot, mast = Y_UP @ FOOT, Y_UP @ MAST
    for name, lo, hi, mass in (   # masses are guesses: part-filled prints
            ("cover_arm_base", (-21, -79.6, -7.5), (68.8, 79.6, -.1), .05),
            ("cover_foot", (foot[0], 79.5, foot[2]), (foot[0] + 37.5, 152.6, foot[2] + 11), .05),
            ("cover_mast", (mast[0] - 12.8, mast[1] - 18.4, foot[2]), (mast[0] + 12.8, mast[1] + 18.4, mast[2] + 358), .30),
            ("cover_overhead_plate", (mast[0] + 11, mast[1] - 27.6, mast[2] + 340), (mast[0] + 38.5, mast[1] + 27.6, mast[2] + 376), .02) if d435 else
            ("cover_overhead_camera", (mast[0] + 12, mast[1] - 18.4, mast[2] + 345), (mast[0] + 47, mast[1] + 18.4, mast[2] + 380), .03)):
        lo, hi = np.array(lo), np.array(hi)
        cover(over, name, G.mjGEOM_BOX, (hi - lo) / 2e3, (lo + hi) / 2, mass)
    if d435:
        cover(over, "cover_overhead_camera", G.mjGEOM_BOX, np.array(D435) / 2e3, D435_BACK + deep / 2 * look, .072, axes)

    act = s.add_actuator(s.find_default("sts3215"))
    act.name, act.target, act.trntype = "gripper", "gripper", mujoco.mjtTrn.mjTRN_JOINT
    act.ctrlrange, act.forcerange = [-half, half], [-3.35, 3.35]
    for name, p in json.loads(POSES.read_text()).items():
        q = [math.radians(p["joints"][n]) for n in BODY] + [0.0]
        s.add_key(name=name, qpos=q, ctrl=q)
    return s


def picture(m, pose, look, dist, az, el, size=(900, 800), table=True):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(pose).id)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = look(d), dist, az, el
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
    with mujoco.Renderer(m, size[1], size[0]) as r:
        r.update_scene(d, cam, opt)
        c = r.scene.camera[0]
        eye, f, up = np.mean([x.pos for x in r.scene.camera], 0), np.array(c.forward), np.array(c.up)
        img = Image.fromarray(r.render())
    k = size[1] / 2 / math.tan(math.radians(m.vis.global_.fovy) / 2)

    def at(geom):   # pixel of a geom's middle
        v = d.geom(geom).xpos - eye
        return size[0] / 2 + k * (v @ np.cross(f, up)) / (v @ f), size[1] / 2 - k * (v @ up) / (v @ f)
    return img, at


def label(img, at, names):
    d, fnt = ImageDraw.Draw(img), font(20)
    for geom, (text, dx, dy) in names.items():
        x, y = at(geom)
        tx, ty = x + dx, y + dy
        d.line((x, y, tx, ty), fill="black", width=2)
        d.ellipse((x - 4, y - 4, x + 4, y + 4), fill="black")
        box = d.textbbox((tx, ty), text, font=fnt, anchor="mm")
        d.rectangle((box[0] - 6, box[1] - 5, box[2] + 6, box[3] + 5), fill="white", outline="black")
        d.text((tx, ty), text, font=fnt, fill="black", anchor="mm")
    return img


def scene(s):
    """For the pictures only: light, sky and size."""
    s.visual.global_.offwidth, s.visual.global_.offheight = 1000, 1000
    s.visual.headlight.ambient, s.visual.headlight.diffuse = [.45] * 3, [.6] * 3
    s.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                  rgb1=[.93, .94, .96], rgb2=[.93, .94, .96], width=64, height=384)
    return s.compile()


def main():
    for f, d435 in (ASSETS / "piper_bot_d435.xml", True), (ASSETS / "piper_bot.xml", False):
        s = build(d435=d435)
        s.compile()
        xml = re.sub(r'meshdir="assets/?"', 'meshdir="so101/assets"', s.to_xml())
        f.write_text("<!-- Written by tools/build_assembly.py; do not edit. Arm from TheRobotStudio/SO-ARM100, Apache-2.0. -->\n" + xml)
    m = mujoco.MjModel.from_xml_path(str(f))
    print(f, "joints", [m.joint(i).name for i in range(m.njnt)], "keys", [m.key(i).name for i in range(m.nkey)],
          f"wrist mass {m.body('grinder_wrist').subtreemass[0]:.2f} kg")
    docs, shown, apart = ROOT / "docs", scene(build()), scene(build(1.0))
    arm = lambda d: np.array([.07, .05, .25])
    a, at = picture(shown, "staging", arm, 1.0, -50, -12)
    label(a, at, {"grinder_dome": ("grinder", 190, -30), "drive-v2": ("drive fork", 190, -50), "clamp-m4": ("clamp cap", 190, 40),
                  "overhead_board": ("overhead camera", -170, 40), "arm_base": ("arm base", -150, 60)})
    b, _ = picture(shown, "rest", arm, 1.0, -50, -12)
    both = Image.new("RGB", (1800, 800))
    for x, (i, t) in enumerate(((a, "staging"), (b, "rest"))):
        ImageDraw.Draw(i).text((20, 16), t, font=font(30), fill="black")
        both.paste(i, (900 * x, 0))
    both.save(docs / "arm.png")
    mid = lambda d: d.body("grinder_wrist").xpos + d.body("grinder_wrist").xmat.reshape(3, 3) @ [.09, -.12, .024]
    c, at = picture(apart, "staging", mid, .62, 200, -10, (1000, 900))
    label(c, at, {"wrist-m4": ("1 wrist frame", -170, 0), "drive-v2": ("2 drive fork", 0, -130), "grinder_body": ("3 grinder", 0, 130),
                  "clamp-m4": ("4 clamp cap", 0, 130), "cam-tip": ("5 camera bracket", 200, 0), "camera_board": ("6 camera", 170, 10)})
    c.save(docs / "wrist_exploded.png")


if __name__ == "__main__":
    main()
