"""Planned moves of the arm, shared by move.py and demo.py."""
import contextlib
import io
import re

from intrinsic.math.proto import point_pb2, vector3_pb2
from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2 as constraints
from intrinsic.motion_planning.skills import move_robot_pb2
from intrinsic.solutions import errors
from intrinsic.world.proto import object_world_refs_pb2 as refs

ARM, TOOL, TABLE = "piper_arm", "outlet", "table"


def node(name, frame=None):
    if frame:
        return refs.TransformNodeReference(by_name=refs.TransformNodeReferenceByName(
            frame=refs.FrameReferenceByName(object_name=name, frame_name=frame)))
    return refs.TransformNodeReference(by_name=refs.TransformNodeReferenceByName(
        object=refs.ObjectReferenceByName(object_name=name)))


def over(point, tilt):
    """The outlet at `point` (root frame, m), pointing down to within `tilt` radians."""
    return move_robot_pb2.MotionSegment(constraint_intersection=constraints.ConstraintIntersection(constraints=[
        constraints.GeometricConstraint(position_equality=constraints.PositionEquality(
            moving_frame=node(ARM, TOOL), target_frame=node("root"),
            target_frame_offset=point_pb2.Point(x=point[0], y=point[1], z=point[2]))),
        constraints.GeometricConstraint(rotation_cone=constraints.RotationCone(
            moving_frame=node(ARM, TOOL), target_frame=node("root"), moving_axis=vector3_pb2.Vector3(z=1),
            target_axis=vector3_pb2.Vector3(z=-1), cone_opening_half_angle=tilt)),
    ]))


def run(solution, segment):
    """Plan and execute. Raises intrinsic.solutions.errors.Error if either fails. Ctrl-C stops the arm."""
    arm = solution.world.get_kinematic_object(ARM)
    with contextlib.redirect_stdout(io.StringIO()):     # silence_outputs=True would also leave the reason out of the error
        try:
            solution.executive.run(solution.skills.ai.intrinsic.move_robot(motion_segments=[segment], arm_part=arm))
        except KeyboardInterrupt:
            with contextlib.suppress(errors.InvalidArgumentError):      # it had just finished
                solution.executive.cancel()     # the interrupt alone lets the arm finish its move
            raise


def outlet(world):
    """Where the grinder's outlet is, in the root frame."""
    return world.get_transform("root", world.get_frame(TOOL, ARM))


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
