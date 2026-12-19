"""Show what stops the arm, and what only makes it go around. Simulation only. Watch it in RViz (tools/rviz.sh).

  bazel run //tools/move:demo                     waits for Enter before each step
  bazel run //tools/move:demo -- --nopause

1. A planned move across the table, with nothing in the way.
2. The same move back, with a post in between: the planner goes around it.
3. A target inside the post: the planner refuses.
4. Goals beyond the joints' limits sent straight to ICON, without the planner: ICON refuses.

The post stands in a corner of the table until it is needed. It is moved only where the planner looks (the belief world,
which RViz shows). In Gazebo it stays in the corner.
"""
import math

from absl import app, flags, logging
from intrinsic.icon.actions import point_to_point_move_pb2
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.icon.python import actions, icon_api
from intrinsic.icon.python import errors as icon_errors
from intrinsic.math.python import data_types
from intrinsic.solutions import deployments, errors
from intrinsic.util.grpc import connection

from tools.move import motion

POST = "post"                        # models/post: 4 x 4 cm, 16 cm tall
PARKED = (0.75, -0.45)               # out of the arm's reach, as in configs/scene.updates.pbtxt
LEFT, RIGHT, MIDDLE = (0.22, 0.15), (0.22, -0.15), (0.24, 0.0)
HEIGHT = 0.08                        # of the outlet above the table: lower than the post

_ADDRESS = flags.DEFINE_string("address", "localhost:17080", "The cluster.")
_INSTANCE = flags.DEFINE_string("instance", "icon", "The ICON instance.")
_PART = flags.DEFINE_string("part_name", "arm", "The ICON part.")
_PAUSE = flags.DEFINE_bool("pause", True, "Wait for Enter before each step.")


def step(text):
    print(f"\n{text}")
    if _PAUSE.value:
        try:
            input("  Enter to go on, Ctrl-C to stop. ")
        except (KeyboardInterrupt, EOFError):
            raise SystemExit("\n  Stopped.") from None


def put_post(world, at, top):
    """Moved, never created or deleted: RViz's bridge clears the whole view when an object goes away."""
    world.update_transform("root", POST, data_types.Pose3(translation=[*at, top + 0.001]))


def go(solution, point, top):
    target = (*point, top + HEIGHT)
    motion.run(solution, motion.over(target, math.radians(3)))
    at = motion.outlet(solution.world).translation
    print("  Arrived: outlet at x {:.3f} y {:.3f} z {:.3f} m".format(*at))


def joints(icon):
    return [j.position_sensed for j in icon.get_status().part_status[_PART.value].joint_states]


def ask_icon(icon, what, goal, velocity=None):
    """Send a joint goal that ICON should refuse."""
    before = joints(icon)
    print(f"  {what}")
    params = point_to_point_move_pb2.PointToPointMoveFixedParams(
        goal_position=joint_space_pb2.JointVec(joints=goal),
        goal_velocity=joint_space_pb2.JointVec(joints=velocity or [0.0] * len(goal)))
    try:
        with icon.start_session([_PART.value]) as session:
            session.add_action(actions.Action(1, "intrinsic.point_to_point_move", _PART.value, params))
            # Never started: adding it is where ICON checks the goal.
    except icon_errors.Session.ActionError as e:
        print("  ICON refused:", str(e).partition(". [")[0].rpartition(" - ")[2])
    else:
        raise SystemExit("  ICON took it. It should not have.")
    moved = max(abs(a - b) for a, b in zip(joints(icon), before))
    print(f"  The arm moved {moved:.4f} rad.")


def main(argv):
    del argv
    solution = deployments.connect(address=_ADDRESS.value)
    world = solution.world
    logging.set_verbosity(logging.FATAL)    # ICON's client logs a traceback for every refusal
    icon = icon_api.Client.connect_with_params(connection.ConnectionParams(_ADDRESS.value, _INSTANCE.value))
    top = motion.table_top(world)
    put_post(world, PARKED, top)     # in case an earlier run was killed
    try:
        go(solution, LEFT, top)
        step("1. Nothing in the way: across the table.")
        go(solution, RIGHT, top)

        put_post(world, MIDDLE, top)
        step("2. Now there is a post in between: back again.")
        go(solution, LEFT, top)

        step("3. A target inside the post.")
        try:
            go(solution, MIDDLE, top)
        except errors.Error as e:
            print(f"  The planner refused: {motion.reason(e)}")
        else:
            raise SystemExit("  It went there. It should not have.")

        step("4. Straight to ICON, without the planner.")
        here = joints(icon)
        ask_icon(icon, "shoulder_pan to 2.10 rad (it may go to 1.90)", [2.10, *here[1:]])
        ask_icon(icon, "shoulder_pan where it is, but at 10 rad/s (it may do 1)", here, [10.0] + [0.0] * (len(here) - 1))
    finally:
        put_post(world, PARKED, top)


if __name__ == "__main__":
    app.run(main)
