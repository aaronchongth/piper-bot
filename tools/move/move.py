"""Move the arm with the move_robot skill: plan around the table, the mast and the arm itself, then run it in ICON.

  bazel run //tools/move -- --pose=staging                      a saved pose; on the real arm staging or hold
  bazel run //tools/move -- --joints=0,-45,-40,-30,92.5          degrees, from the base to the wrist
  bazel run //tools/move -- --x=0.25 --y=0.05 --height=0.10     the grinder's outlet over a point of the table

x (forward) and y (left) are metres from the arm's base; height is metres above the table. The outlet points down. The
five-joint arm cannot also choose how it is turned about that axis, so that is left free.
"""
import math

from absl import app, flags
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.motion_planning.skills import move_robot_pb2
from intrinsic.solutions import errors

from tools.move import motion

_ADDRESS = flags.DEFINE_string("address", "localhost:17080", "The cluster.")
_POSE = flags.DEFINE_string("pose", None, "Name of a saved pose.")
_JOINTS = flags.DEFINE_list("joints", None, "The five joint angles, degrees.")
_X = flags.DEFINE_float("x", None, "Metres forward of the arm's base.")
_Y = flags.DEFINE_float("y", None, "Metres to the left of the arm's base.")
_HEIGHT = flags.DEFINE_float("height", 0.10, "Metres from the table to the outlet.", lower_bound=0.0)
_TILT = flags.DEFINE_float("tilt", 3.0, "How far the outlet may lean from straight down, degrees.", lower_bound=0.0)


def main(argv):
    del argv
    point = _X.value is not None and _Y.value is not None
    if (_POSE.value is not None) + (_JOINTS.value is not None) + point != 1:
        raise app.UsageError("Give one of --pose, --joints, or --x and --y.")
    if _JOINTS.value and len(_JOINTS.value) != 5:
        raise app.UsageError("--joints takes five numbers.")
    solution = motion.connect(_ADDRESS.value)
    world = solution.world
    saved = world.get_kinematic_object(motion.ARM).joint_configurations
    target = None
    if not point:
        if _POSE.value and _POSE.value not in saved:
            raise app.UsageError(f"No pose {_POSE.value!r} in {list(saved)}")
        joints = saved[_POSE.value].joint_position if _POSE.value else [math.radians(float(a)) for a in _JOINTS.value]
        segment = move_robot_pb2.MotionSegment(joint_position=joint_space_pb2.JointVec(joints=joints))
    else:
        target = (_X.value, _Y.value, motion.table_top(world) + _HEIGHT.value)
    try:
        if target:
            motion.reach(solution, target, math.radians(_TILT.value))
        else:
            motion.run(solution, segment)
    except (motion.Sagged, motion.Stalled, motion.TooFar) as e:
        raise SystemExit(str(e)) from None
    except errors.Error as e:
        raise SystemExit(f"Did not get there: {e}") from e
    at = motion.outlet(world)
    lean = math.degrees(math.acos(max(-1.0, min(1.0, -at.rotation.matrix3x3()[2][2]))))
    print("outlet at x {:.3f} y {:.3f} z {:.3f} m,".format(*at.translation), f"{lean:.1f} deg from straight down")
    if target:
        print(f"off target by {1e3 * math.dist(at.translation, target):.1f} mm")


if __name__ == "__main__":
    app.run(main)
