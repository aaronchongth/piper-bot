"""Look at the table with the overhead D435 and put what stands on it in the planner's way.

  bazel run //tools/move:obstacles                 move the arm out of the picture, look, raise the pillars
  bazel run //tools/move:obstacles -- --stay       look from where the arm is
  bazel run //tools/move:obstacles -- --clear      lower the pillars again
  bazel run //tools/move:obstacles -- --area=0.15,0.5,-0.05,0.35    look only there: x and y from the base, m

It is one look, not a guard: whatever moves or arrives afterwards is not seen. Needs `tools/deploy.sh d435` or
`real-d435`.
"""
from absl import app, flags
from intrinsic.solutions import errors

from tools.move import look, motion

_ADDRESS = flags.DEFINE_string("address", "localhost:17080", "The cluster.")
_STAY = flags.DEFINE_bool("stay", False, "Do not move the arm out of the picture first.")
_CLEAR = flags.DEFINE_bool("clear", False, "Only lower the pillars.")
_AREA = flags.DEFINE_list("area", [str(n) for n in look.ALL], "Look only at this part: x from, x to, y from, y to, m. Outside it nothing is avoided.")
_SAVE = flags.DEFINE_string("save", None, "Also write the pictures and points to this .npz file.")


def main(argv):
    del argv
    area = look.area(_AREA.value)
    solution = motion.connect(_ADDRESS.value)
    if _CLEAR.value:
        look.raise_pillars(solution.world, {}, 0)
        return
    try:
        look.update(solution, area, _STAY.value, _SAVE.value)
    except motion.Stalled as e:
        raise SystemExit(str(e)) from None
    except errors.Error as e:
        raise SystemExit(f"The arm could not get out of the picture: {motion.reason(e)}") from e


if __name__ == "__main__":
    app.run(main)
