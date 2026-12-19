"""Look at the table with the overhead D435 and put what stands on it in the planner's way.

  bazel run //tools/move:obstacles                 move the arm out of the picture, look, raise the pillars
  bazel run //tools/move:obstacles -- --stay       look from where the arm is
  bazel run //tools/move:obstacles -- --clear      lower the pillars again
  bazel run //tools/move:obstacles -- --area=0.15,0.5,-0.05,0.35    look only there: x and y from the base, m

Depth picture -> points -> without the table and the arm -> the height in each 5 cm square -> one pillar per square that
has something in it. The pillars are objects that are always there, under the table when not needed: RViz does not
follow an object that changes shape, and goes blank when one is deleted.

It is one look, not a guard: whatever moves or arrives afterwards is not seen. Needs `tools/deploy.sh d435`.
"""
import datetime
import math
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
from absl import app, flags
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.python import data_types
from intrinsic.motion_planning.skills import move_robot_pb2
from intrinsic.perception.client.v1.python.camera import cameras
from intrinsic.resources.client import resource_registry_client
from intrinsic.solutions import deployments, errors

from tools.move import motion

MODELS = pathlib.Path(__file__).resolve().parents[2] / "models"
CAMERA, PILLARS = "overhead_d435", 40       # PILLARS as in BUILD and tools/build_sdf.py
CELL, PILLAR = 0.05, 0.40                   # m: a pillar's side and height, as in models/pillar
NEAR, FAR = (0.10, -0.35), (0.50, 0.35)     # the part of the table that is looked at: x, y from the arm's base
LOW = 0.010                                 # what is lower than this counts as table
PAD, RISE = 0.010, 0.010                    # kept clear around and above what is seen
ARM_PAD = 0.015                             # points this near the arm are the arm
FINE, FEW = 0.005, 3                        # in a square of this side, most points and at least this many must stick up
FRAMES = 5                                  # a real camera's depth is the median of this many pictures
LEVEL, LIFT = 6, 0.03                       # degrees and m: how far off the mount's design a real camera may sit
PARKED = -0.35                              # a lowered pillar's top: under the table
LOOK = [math.radians(a) for a in (100, -30, -40, 60, 92.5)]    # the arm to its right, out of the picture

_ADDRESS = flags.DEFINE_string("address", "localhost:17080", "The cluster.")
_STAY = flags.DEFINE_bool("stay", False, "Do not move the arm out of the picture first.")
_CLEAR = flags.DEFINE_bool("clear", False, "Only lower the pillars.")
_AREA = flags.DEFINE_list("area", [NEAR[0], FAR[0], NEAR[1], FAR[1]], "Look only at this part: x from, x to, y from, y to, m. Outside it nothing is avoided.")
_SAVE = flags.DEFINE_string("save", None, "Also write the pictures and points to this .npz file.")


def transform(text):
    """SDF pose text as a 4x4 matrix."""
    x, y, z, r, p, w = (float(v) for v in (text or "0 0 0 0 0 0").split())
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return np.array([[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr, x],
                     [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr, y],
                     [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]])


def turn(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    m = np.eye(4)
    m[:3, :3] += math.sin(angle) * k + (1 - math.cos(angle)) * k @ k
    return m


def boxes(sdf, joints, start):
    """[(4x4 in the root frame, size)] of a model's collision boxes, with its joints at `joints`; and its frames."""
    model = ET.parse(sdf).getroot().find("model")
    links = {link.get("name"): None for link in model.findall("link")}
    links[next(iter(links))] = start
    for j in model.findall("joint"):        # parents come first in the file
        axis = np.array([float(v) for v in j.find("axis/xyz").text.split()])
        links[j.find("child").text] = links[j.find("parent").text] @ transform(j.find("pose").text) @ turn(axis, joints[j.get("name")])
    found = [(links[link.get("name")] @ transform(c.findtext("pose")), np.array([float(v) for v in c.findtext("geometry/box/size").split()]))
             for link in model.findall("link") for c in link.findall("collision")]
    frames = {f.get("name"): links[f.get("attached_to")] @ transform(f.findtext("pose")) for f in model.findall("frame")}
    return found, frames


def arm_boxes(world):
    def joints(name):
        o = world.get_kinematic_object(name)
        return dict(zip(o.joint_entity_names, o.joint_positions))
    arm, frames = boxes(MODELS / "piper_arm/piper_arm_d435.sdf", joints("piper_arm"), np.eye(4))
    return arm + boxes(MODELS / "piper_grinder/piper_grinder.sdf", joints("piper_grinder"), frames["grinder_mount"])[0]


def look(solution):
    """The colour picture, the depth picture (m) and its points in the root frame."""
    world, top = solution.world, motion.table_top(solution.world)
    camera = cameras.Camera.create_from_resource_registry(
        resource_registry_client.ResourceRegistryClient.connect(solution.grpc_channel), CAMERA, channel=solution.grpc_channel)
    real = "ir_left" in camera.sensor_names
    depths = []
    for _ in range(FRAMES if real else 1):
        images = camera.capture(timeout=datetime.timedelta(seconds=5)).sensor_images     # a real one may first restart its streams
        colour = next(i.array for i in images.values() if i.array.ndim == 3 and i.array.shape[2] == 3)
        image = next(i for i in images.values() if i.array.dtype == np.float32)
        depths.append(np.asarray(image.array).reshape(image.array.shape[:2]))
    depths = np.ma.masked_less_equal(np.ma.masked_invalid(depths), 0)
    depth = np.where(depths.count(0) > len(depths) / 2, np.ma.median(depths, 0).filled(0), 0)
    k = image.intrinsic_matrix
    v, u = np.nonzero(depth)
    z = depth[v, u]
    seen = np.c_[(u - k[0, 2]) / k[0, 0] * z, (v - k[1, 2]) / k[1, 1] * z, z]
    at = world.get_transform("root", CAMERA)
    if real:        # its pictures are from the colour lens, and the model's frame is the left infrared one
        at = at.multiply(camera.camera_t_sensor("ir_left").inverse())
    points = seen @ at.rotation.matrix3x3().T + at.translation
    return colour, depth, level(points, np.asarray(at.translation), top) if real else points


def level(points, eye, top):
    """The points turned about the camera and lifted so that the table they show is flat and at `top`. This corrects the
    camera's tilt and height. Where it is sideways, and which way it is turned, stay as the mount's design has them."""
    rng = np.random.default_rng(0)
    some = points[rng.choice(len(points), min(len(points), 20000), replace=False)] if len(points) else points
    best, most = None, 0
    for _ in range(500 if len(some) > 100 else 0):
        a, b, c = some[rng.choice(len(some), 3, replace=False)]
        n = np.cross(b - a, c - a)
        size = np.linalg.norm(n)
        if size < 1e-6 or abs(n[2]) < size * math.cos(math.radians(LEVEL)):
            continue
        n *= math.copysign(1 / size, n[2])
        on = np.abs((some - a) @ n) < 0.006
        if abs(a[2] + (a - eye)[:2] @ n[:2] / n[2] - top) < 2 * LIFT and on.sum() > most:
            best, most = on, on.sum()
    if most < 0.2 * max(len(some), 1):
        raise SystemExit("Could not find the table in the picture. Nothing was changed.")
    for _ in range(5):
        middle_ = some[best].mean(0)
        n = np.linalg.svd(some[best] - middle_, full_matrices=False)[2][2]
        n *= math.copysign(1, n[2])
        best = np.abs((some - middle_) @ n) < 0.006
    angle = math.acos(min(1, n[2]))
    axis = np.array([n[1], -n[0], 0]) / max(math.hypot(n[0], n[1]), 1e-9)
    tilt = turn(axis, angle)[:3, :3]
    lift = top - (eye + tilt @ (middle_ - eye))[2]
    print(f"  the camera sits {math.degrees(angle):.1f} degrees and {1000 * lift:+.0f} mm off its design: corrected")
    if math.degrees(angle) > LEVEL or abs(lift) > LIFT:
        raise SystemExit("That is too far off. Is the camera tight, and is that the table? Nothing was changed.")
    return eye + (points - eye) @ tilt.T + [0, 0, lift]


def heights(points, top, arm, area=(NEAR[0], FAR[0], NEAR[1], FAR[1])):
    """{cell: height above the table} of what stands on it. A cell that was not seen is taken to be as tall as the tallest
    thing next to it, which is what hides it; with nothing next to it, there is no telling."""
    for t, size in arm:
        local = (points - t[:3, 3]) @ t[:3, :3]
        points = points[(np.abs(local) > size / 2 + ARM_PAD).any(1)]
    points = points - [0, 0, top]
    shape = np.round((np.array(FAR) - NEAR) / CELL).astype(int)

    def cells(p, move=(0, 0)):
        c = np.floor((p[:, :2] + move - NEAR) / CELL + 1e-9).astype(int)
        ok = ((c >= 0) & (c < shape)).all(1)
        return c[ok] @ [shape[1], 1], p[ok, 2]
    seen = set(cells(points)[0].tolist())
    # One point that sticks up is noise; a patch where most do is a thing.
    inside = points[((points[:, :2] > np.array(NEAR) - PAD) & (points[:, :2] < np.array(FAR) + PAD)).all(1)]
    fine = np.floor(inside[:, :2] / FINE).astype(int)
    patch = np.unique(fine, axis=0, return_inverse=True)[1].ravel()
    up = inside[:, 2] > LOW
    high, all_ = np.bincount(patch, up), np.bincount(patch)
    things = inside[up & ((high >= FEW) & (high > all_ / 2))[patch]]
    found = {}
    for move in [(x, y) for x in (-PAD, 0, PAD) for y in (-PAD, 0, PAD)]:
        c, z = cells(things, move)
        for cell in np.unique(c):
            in_it = z[c == cell]
            if len(in_it) >= FEW:
                found[int(cell)] = max(found.get(int(cell), 0), float(np.percentile(in_it, 98)))
    wanted = {c for c in (divmod(c, int(shape[1])) for c in range(shape.prod())) if area[0] < middle(c)[0] < area[1] and area[2] < middle(c)[1] < area[3]}
    found = {divmod(c, int(shape[1])): h for c, h in found.items() if divmod(c, int(shape[1])) in wanted}
    hidden = wanted - {divmod(c, int(shape[1])) for c in seen} - set(found)
    while hidden:
        guess = {c: max(found[n] for n in around(c) if n in found) for c in hidden if around(c) & set(found)}
        if not guess:
            raise SystemExit(f"Could not see {len(hidden)} squares of the table, with nothing there to hide them. Is the arm in the way? "
                             "Nothing was changed.")
        found.update(guess)
        hidden -= set(guess)
    return found


def around(c):
    return {(c[0] + x, c[1] + y) for x in (-1, 0, 1) for y in (-1, 0, 1)} - {c}


def middle(cell):
    return np.array(NEAR) + (np.array(cell) + 0.5) * CELL


def groups(found):
    """Neighbouring cells together: one list of cells per thing."""
    left, out = set(found), []
    while left:
        todo, group = [left.pop()], []
        while todo:
            c = todo.pop()
            group.append(c)
            near = around(c) & left
            left -= near
            todo += near
        out.append(group)
    return sorted(out)


def raise_pillars(world, found, top):
    """Pillars up where something was found, the others down."""
    if len(found) > PILLARS:
        raise SystemExit(f"Too much on the table: {len(found)} squares, and there are {PILLARS} pillars. Nothing was changed.")
    if found and max(found.values()) + RISE > PILLAR:
        raise SystemExit(f"Something is {100 * max(found.values()):.0f} cm tall, more than a pillar. Nothing was changed.")
    places = [(*middle(c), top + h + RISE) for c, h in sorted(found.items())]
    places += [(0.1 + 0.06 * (k % 8), -0.12 + 0.06 * (k // 8), PARKED) for k in range(len(places), PILLARS)]
    for k, at in enumerate(places):
        world.update_transform("root", f"pillar_{k}", data_types.Pose3(translation=list(at)))


def update(solution, stay=False):
    """Look and raise the pillars. Returns the heights by cell."""
    world, top = solution.world, motion.table_top(solution.world)
    area = [float(a) for a in _AREA.value]
    if not stay:
        motion.run(solution, move_robot_pb2.MotionSegment(joint_position=joint_space_pb2.JointVec(joints=LOOK)))
    colour, depth, points = look(solution)
    if _SAVE.value:
        np.savez_compressed(_SAVE.value, colour=colour, depth=depth, points=points)
    found = heights(points, top, arm_boxes(world), area)
    if area != [NEAR[0], FAR[0], NEAR[1], FAR[1]]:
        print("  looked only at x {:.2f}..{:.2f} y {:.2f}..{:.2f} m: nothing outside it is avoided".format(*area))
    for group in groups(found):
        at = np.array([middle(c) for c in group])
        print("  something at x {:.2f}..{:.2f} y {:.2f}..{:.2f} m,".format(*np.c_[at.min(0) - CELL / 2, at.max(0) + CELL / 2].ravel()),
              f"{100 * max(found[c] for c in group):.1f} cm tall, {len(group)} pillars")
    if not found:
        print("  the table is empty")
    raise_pillars(world, found, top)
    return found


def main(argv):
    del argv
    if len(_AREA.value) != 4:
        raise SystemExit("--area takes four numbers: x from, x to, y from, y to.")
    solution = deployments.connect(address=_ADDRESS.value)
    if CAMERA not in solution.world.list_object_names():
        raise SystemExit("There is no D435 in this solution. Deploy the one that has it: tools/deploy.sh d435")
    if _CLEAR.value:
        raise_pillars(solution.world, {}, 0)
        return
    try:
        update(solution, _STAY.value)
    except errors.Error as e:
        raise SystemExit(f"The arm could not get out of the picture: {motion.reason(e)}") from e


if __name__ == "__main__":
    app.run(main)
