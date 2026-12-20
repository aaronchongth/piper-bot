"""Find something on the table and grind pepper on it, with the overhead D435.

  bazel run //tools/move:pepper                        on the widest thing that the arm can reach
  bazel run //tools/move:pepper -- --all --grinds=1    on everything it can reach
  bazel run //tools/move:pepper -- --only_look --picture=$PWD/seen.png    only say what is there, and draw it
  bazel run //tools/move:pepper -- --hover             go over it and stay there, without grinding

The arm moves out of the picture and looks once. A thing is what does not have the table's colour, or sticks up from it.
The table must be of one colour, and more of it must show than of things. The arm goes over the widest place near the
thing's top, or if that is out of reach over the side nearest to it, around everything else, turns the grinder there and back, and moves away again.

It is one look: it does not notice when the thing moves away, or a hand gets in between.
"""
import math
import struct
import zlib

import numpy as np
from absl import app, flags, logging
from intrinsic.icon.actions import point_to_point_move_pb2
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.icon.python import actions, icon_api
from intrinsic.solutions import errors
from intrinsic.util.grpc import connection

from tools.move import look, motion

FINE = 0.005                        # m: the side of the squares things are made of
COLOUR = 25                         # how far from the table's colour a thing's is, of 255
SMALL = 0.010                       # m: a thing is at least this far across both ways
EDGE = 0.02                         # m: stay this far from the edge when the middle is out of reach
SHOULDER = 0.02                     # m: grind on what is no further than this below the thing's top
GAPS = (0.06, 0.07, 0.09, 0.11)     # m from the thing to the outlet, the first that the arm can reach. The real arm is about
                                    # 2.5 cm lower than it knows: its shoulder has play, which the grinder's weight takes up
TILT = math.radians(3)
TURN = math.radians(60)             # the grinder goes this far to either side of its middle: 120 degrees, as piper_bot/pepper.py
JAMMED, PUSHED = math.radians(25), math.radians(5)      # off by more than this, the grinder is stuck or the arm is pushed away

_ADDRESS = flags.DEFINE_string("address", "localhost:17080", "The cluster.")
_INSTANCE = flags.DEFINE_string("instance", "icon", "The ICON instance.")
_GRINDS = flags.DEFINE_integer("grinds", 3, "How often the grinder turns there and back.", lower_bound=1)
_ALL = flags.DEFINE_bool("all", False, "Grind on everything in reach, not only on the widest thing.")
_LOOK = flags.DEFINE_bool("only_look", False, "Only say what is on the table.")
_HOVER = flags.DEFINE_bool("hover", False, "Only go over the thing and stay there. The grinder does not turn.")
_AREA = flags.DEFINE_list("area", [str(n) for n in look.ALL], "Look only at this part: x from, x to, y from, y to, m. Outside it nothing is avoided.")
_PICTURE = flags.DEFINE_string("picture", None, "Write what was seen to this .png file, with the things marked.")


def unlike(colours, table):
    """How far colours are from the table's, however brightly it is lit: shadows on the table are still the table."""
    light = np.clip(colours @ table / max(table @ table, 1), 0.4, 1.4)
    return np.linalg.norm(colours - light[:, None] * table, axis=1)


def find(colour, depth, points, arm, top, area):
    """[(places on the thing: its middle, and its side nearest to the arm; how wide it is in the middle; pixels)], the
    widest first. Places are x, y, z in the root frame."""
    inside = (points[:, 0] > area[0]) & (points[:, 0] < area[1]) & (points[:, 1] > area[2]) & (points[:, 1] < area[3])
    inside &= ~look.on_arm(points, arm)
    pixels = np.argwhere(depth)[inside]
    points = points[inside] - [0, 0, top]
    colours = colour[pixels[:, 0], pixels[:, 1]].astype(float)
    flat = np.abs(points[:, 2]) < look.LOW
    if flat.sum() < 100:
        raise SystemExit("Could not see the table.")
    off = (unlike(colours, np.median(colours[flat], 0)) > COLOUR) | (points[:, 2] > look.LOW)

    # Squares where most points are off the table, and their neighbours that are too, make one thing.
    squares, square = np.unique(np.floor((points[:, :2] - [area[0], area[2]]) / FINE).astype(int), axis=0, return_inverse=True)
    square = square.ravel()
    share = np.bincount(square, off) / np.bincount(square)
    number = {s: k for k, s in enumerate(map(tuple, squares.tolist()))}
    things = []
    for group in look.groups({tuple(s) for s in squares[share > 0.5].tolist()}):
        mine = np.isin(square, [number[s] for s in group]) & off
        height = np.percentile(points[mine, 2], 98)
        high = set(map(tuple, squares[np.unique(square[mine & (points[:, 2] > height - SHOULDER)])].tolist()))
        layers = inwards(high)
        width = (2 * len(layers) - 1) * FINE
        if width < SMALL:
            continue
        centre = np.mean(list(layers[-1]), 0)
        corner = np.array([area[0], area[2]])
        chosen = [min(layers[-1], key=lambda s: (np.linalg.norm(s - centre), s))]
        if len(layers) > EDGE / FINE:
            chosen.append(min(layers[round(EDGE / FINE)], key=lambda s: (np.linalg.norm(corner + np.array(s) * FINE), s)))
        places = []
        for at in corner + (np.array(chosen) + 0.5) * FINE:
            near = mine & (np.linalg.norm(points[:, :2] - at, axis=1) < 0.02)
            places.append((*at, top + max(0.0, np.percentile(points[near, 2], 95))))
        things.append((places, width, pixels[mine]))
    return sorted(things, key=lambda t: -t[1])


def inwards(squares):
    """The squares, those of them that are not on the edge, those that are not next to these, and so on."""
    layers = [set(squares)]
    while inner := {s for s in layers[-1] if look.around(s) <= layers[-1]}:
        layers.append(inner)
    return layers


def draw(file, colour, depth, points, things):
    """The colour picture with the things tinted and a cross where pepper goes."""
    picture = np.array(colour[..., :3])
    pixels = np.argwhere(depth)
    for (at, *_), _, mine in things:
        v, u = mine.T
        picture[v, u] = picture[v, u] // 2 + np.array([0, 127, 0], np.uint8)
        v, u = pixels[np.argmin(np.linalg.norm(points - at, axis=1))]
        picture[max(v - 1, 0):v + 2, max(u - 12, 0):u + 13] = picture[max(v - 12, 0):v + 13, max(u - 1, 0):u + 2] = (255, 0, 0)
    h, w = picture.shape[:2]
    rows = b"".join(b"\0" + row.tobytes() for row in picture.astype(np.uint8))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    with open(file, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def go_over(solution, places):
    """The outlet above the first place that the arm can reach, as near as it can. Returns place and gap, or None."""
    for x, y, z in places:
        for gap in GAPS:
            try:
                motion.reach(solution, (x, y, z + gap), TILT)
                return (x, y, z), gap
            except motion.TooFar as e:
                print(f"  {e}")
                break
            except errors.Error as e:
                if not motion.refused(e):
                    raise
    return None


def joints(icon, part):
    return np.array([j.position_sensed for j in icon.get_status().part_status[part].joint_states])


def grind(icon, times):
    """Turn the grinder there and back, and to its middle again. The arm holds still."""
    held = joints(icon, "arm")
    with icon.start_session(["grinder"]) as session:
        for k, goal in enumerate([TURN] + [-TURN, TURN] * times + [0.0], 1):
            action = actions.Action(k, "intrinsic.point_to_point_move", "grinder", point_to_point_move_pb2.PointToPointMoveFixedParams(
                goal_position=joint_space_pb2.JointVec(joints=[goal]), goal_velocity=joint_space_pb2.JointVec(joints=[0.0])))
            session.add_action(action)
            if not session.start_action_and_wait(action, timeout_s=15):
                raise SystemExit("The grinder did not get there in time. The arm stays where it is.")
            if abs(joints(icon, "grinder")[0] - goal) > JAMMED:
                raise SystemExit("The grinder is stuck. The arm stays where it is.")
            if np.abs(joints(icon, "arm") - held).max() > PUSHED:
                raise SystemExit("Something pushed the arm away. It stays where it is.")


def main(argv):
    del argv
    if _HOVER.value and (_ALL.value or _LOOK.value):
        raise app.UsageError("--hover goes with neither --all nor --only_look.")
    area = look.area(_AREA.value)
    solution = motion.connect(_ADDRESS.value, _INSTANCE.value)
    logging.set_verbosity(logging.FATAL)    # a refused plan is not worth a traceback
    icon = icon_api.Client.connect_with_params(connection.ConnectionParams(_ADDRESS.value, _INSTANCE.value))
    done = 0
    try:
        colour, depth, points, arm = look.update(solution, area)
        things = find(colour, depth, points, arm, motion.table_top(solution.world), area)
        if _PICTURE.value:
            draw(_PICTURE.value, colour, depth, points, things)
        for k, ((at, *_), width, _) in enumerate(things, 1):
            print(f"{k}. {100 * width:.0f} cm wide at x {at[0]:.2f} y {at[1]:.2f} m, {100 * (at[2] - motion.table_top(solution.world)):.1f} cm above the table")
        if not things:
            print("Nothing to put pepper on.")
        if _LOOK.value:
            return
        for k, (places, _, _) in enumerate(things, 1):
            there = go_over(solution, places)
            if there is None:
                print(f"{k}: the arm cannot get over it.")
                continue
            at, gap = there
            if _HOVER.value:
                outlet = motion.outlet(solution.world).translation
                print(f"{k}: the outlet is {100 * gap:.0f} cm above x {at[0]:.3f} y {at[1]:.3f} m, "
                      f"{1000 * math.dist(outlet[:2], at[:2]):.1f} mm to the side of it. The arm stays there.")
                return
            print(f"{k}: grinding {100 * gap:.0f} cm above x {at[0]:.2f} y {at[1]:.2f} m.")
            grind(icon, _GRINDS.value)
            done += 1
            if not _ALL.value:
                break
        if done:
            look.get_out(solution)
    except errors.Error as e:
        raise SystemExit(f"A move failed: {motion.reason(e)}") from e
    except (motion.Sagged, motion.Stalled) as e:
        raise SystemExit(f"\nSTOPPED WITHOUT FINISHING. Things ground on: {done}.\n{e}") from None
    except KeyboardInterrupt:
        raise SystemExit("\nStopped. The arm stays where it is.") from None
    if things and not done:
        raise SystemExit("No pepper: nothing is in reach.")


if __name__ == "__main__":
    app.run(main)
