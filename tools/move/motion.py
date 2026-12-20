"""Planned moves of the arm, shared by move.py and demo.py."""
import contextlib
import io
import math
import re
import threading
import time

from intrinsic.icon.python import icon_api
from intrinsic.math.proto import point_pb2, vector3_pb2
from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2 as constraints
from intrinsic.motion_planning.skills import move_robot_pb2
from intrinsic.solutions import deployments, errors
from intrinsic.util.grpc import connection
from intrinsic.world.proto import object_world_refs_pb2 as refs

ARM, TOOL, TABLE = "piper_arm", "outlet", "table"
DOWN = (0.0, 0.0, -1.0)
ABOVE = 0.03                        # m: where to stop first, to see how far the arm sags
CLOSE = 0.005                       # m: near enough
USABLE = 0.02                       # m: still good enough, if it cannot be corrected any further
BEHIND, HELD_BEHIND = math.radians(15), math.radians(10)    # a joint this far behind its command, on the way or at its end, is too weak
FAR = 0.25                          # m from the base: further out the real arm is too weak for the grinder
MOST, MOST_LEAN = 0.05, math.radians(15)    # a larger correction than this is not sag


_icon = None


class TooFar(Exception):
    """Out where the grinder is too heavy for the arm."""


class Stalled(Exception):
    """The arm is too weak for where it was sent."""


def connect(address, instance="icon"):
    """The solution. Also connects to ICON, for run() to see whether the arm keeps up."""
    global _icon
    solution = deployments.connect(address=address)
    _icon = icon_api.Client.connect_with_params(connection.ConnectionParams(address, instance))
    return solution


def behind():
    """How far the arm's worst joint is behind its command: radians, and which joint."""
    states = _icon.get_status().part_status["arm"].joint_states
    return max((abs(j.position_sensed - j.position_commanded_last_cycle), k) for k, j in enumerate(states))


def stalled(found):
    joint = ("shoulder pan", "shoulder lift", "elbow", "wrist bend", "wrist roll")[found[1]]
    return Stalled(f"STOPPED: the {joint} is {math.degrees(found[0]):.0f} degrees behind, too weak to go on. It may drop or overheat. "
                   "Hold the arm from below, then: inctl solution stop --address=localhost:17080")


def node(name, frame=None):
    if frame:
        return refs.TransformNodeReference(by_name=refs.TransformNodeReferenceByName(
            frame=refs.FrameReferenceByName(object_name=name, frame_name=frame)))
    return refs.TransformNodeReference(by_name=refs.TransformNodeReferenceByName(
        object=refs.ObjectReferenceByName(object_name=name)))


def over(point, tilt, axis=DOWN):
    """The outlet at `point` (root frame, m), pointing along `axis` to within `tilt` radians."""
    return move_robot_pb2.MotionSegment(constraint_intersection=constraints.ConstraintIntersection(constraints=[
        constraints.GeometricConstraint(position_equality=constraints.PositionEquality(
            moving_frame=node(ARM, TOOL), target_frame=node("root"),
            target_frame_offset=point_pb2.Point(x=point[0], y=point[1], z=point[2]))),
        constraints.GeometricConstraint(rotation_cone=constraints.RotationCone(
            moving_frame=node(ARM, TOOL), target_frame=node("root"), moving_axis=vector3_pb2.Vector3(z=1),
            target_axis=vector3_pb2.Vector3(x=axis[0], y=axis[1], z=axis[2]), cone_opening_half_angle=tilt)),
    ]))


def run(solution, segment):
    """Plan and execute. Raises intrinsic.solutions.errors.Error if either fails, and Stalled if the arm does not keep up:
    it is stopped then. Ctrl-C stops it too.

    Starts from the last command, not from where the arm is: it hangs below its command, and would drop by as much again.
    """
    arm = solution.world.get_kinematic_object(ARM)
    done, found = threading.Event(), []

    def watch():
        late = 0
        while not done.wait(0.05):
            worst = behind()
            late = late + 1 if worst[0] > BEHIND else 0
            if late == 4:
                found.append(worst)
                with contextlib.suppress(errors.InvalidArgumentError):      # it had just finished
                    solution.executive.cancel()
                return

    watcher = threading.Thread(target=watch, daemon=True)
    watcher.start()
    with contextlib.redirect_stdout(io.StringIO()):     # silence_outputs=True would also leave the reason out of the error
        try:
            solution.executive.run(solution.skills.ai.intrinsic.move_robot(motion_segments=[segment], arm_part=arm,
                                                                          plan_using_last_commanded_position=True))
        except KeyboardInterrupt:
            with contextlib.suppress(errors.InvalidArgumentError):      # it had just finished
                solution.executive.cancel()     # the interrupt alone lets the arm finish its move
            raise
        except errors.Error:
            if not found:
                raise
        finally:
            done.set()
            watcher.join()
    if not found:
        time.sleep(0.3)
        worst = behind()
        if worst[0] > HELD_BEHIND:
            found.append(worst)
    if found:
        raise stalled(found[0])


def outlet(world):
    """Where the grinder's outlet is, in the root frame."""
    return world.get_transform("root", world.get_frame(TOOL, ARM))


def settled(world):
    """The outlet once it stands still: its place, and the way it points."""
    last = None
    for _ in range(20):
        at = outlet(world)
        place, way = [float(v) for v in at.translation], [float(v) for v in at.rotation.matrix3x3()[:, 2]]
        if last and math.dist(place, last) < 0.0005:
            break
        last = place
        time.sleep(0.2)
    return place, way


def reach(solution, point, tilt):
    """The outlet to `point`, pointing down, for an arm that sags. Returns how far off it ends, m.

    Stops ABOVE the point first, sees how far the arm hangs below where it was sent, and aims that much off from there on.
    Raises as run() does, TooFar without moving, and Sagged if the arm is further off than sag explains: it then stays where it is.
    """
    if math.hypot(*point[:2]) > FAR:
        raise TooFar(f"x {point[0]:.2f} y {point[1]:.2f} m is {100 * math.hypot(*point[:2]):.0f} cm from the base. "
                     f"Beyond {100 * FAR:.0f} cm the grinder is too heavy for the arm.")
    shift, lean = [0.0] * 3, [0.0] * 3
    for step, height in enumerate((ABOVE, 0.0, 0.0, 0.0)):
        axis = [d + a for d, a in zip(DOWN, lean)]
        size = math.hypot(*axis)
        run(solution, over([p + s + h for p, s, h in zip(point, shift, (0, 0, height))], tilt, [a / size for a in axis]))
        place, way = settled(solution.world)
        error = [p + h - at for p, h, at in zip(point, (0, 0, height), place)]
        off, leaning = math.hypot(*error), math.acos(max(-1.0, min(1.0, -way[2])))
        if step and off < CLOSE:
            break
        shift = [s + e for s, e in zip(shift, error)]
        if leaning > tilt:
            lean = [a + d - w for a, d, w in zip(lean, DOWN, way)]
        if math.hypot(*shift) > MOST or math.hypot(*lean) > MOST_LEAN:
            if step and off <= USABLE:
                break
            raise Sagged(f"The arm is {1000 * off:.0f} mm and {math.degrees(leaning):.0f} degrees off. It stays where it is.")
    if off > USABLE:
        raise Sagged(f"The arm is still {1000 * off:.0f} mm off. It stays where it is.")
    return off


class Sagged(Exception):
    """The arm hangs too far from where it was sent."""


def table_top(world):
    """Height of the table in the root frame, m."""
    return world.get_transform("root", TABLE).translation[2]


def reason(error):
    """The planner's own sentence out of a long error."""
    found = re.search(r"^ *(IK .*)$", str(error), re.M)
    return found[1] if found else str(error)


def refused(error):
    """Whether the planner said no, so that the arm has not moved. Anything else went wrong on the way."""
    return "when planning for motion segment" in str(error)
