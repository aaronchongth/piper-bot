# The arm on Intrinsic Core

`//:piper_solution` runs the arm on [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core): ICON controls
it, a motion planner plans for it and Gazebo simulates it. Simulation only so far. It needs no GPU, and there is no perception.

## Once per machine

1. Follow Core's [getting started](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/getting_started.md)
   up to and including `intrinsic-base`, at the release pinned in `MODULE.bazel` (20261022.0).
2. Install bazelisk as `bazel`, git-lfs (`git lfs install`), and the `libxml2.so.2` link from the same guide.
3. For RViz: `sudo apt install ros-lyrical-desktop ros-lyrical-rmw-zenoh-cpp`.

## Deploy

```bash
tools/deploy.sh
```

It builds and deploys (`bazel run //:piper_solution -- --address=localhost:17080 --operation_mode=sim`), then does what a
changed model also needs: reload the simulator (`inctl world reset`), restart RViz's bridge (RViz follows
about half a minute later), and clear ICON's fault.

The first build compiles Core from source, Gazebo included. Later ones take seconds.

## See it

```bash
tools/rviz.sh       # where the solution believes the arm is
tools/gazebo.sh     # the physics simulation; needs the `gz` command
```

Your own ROS commands need the same settings as `tools/rviz.sh`, `ROS_DOMAIN_ID=0` included. `/joint_states` carries
only one of the two ICON parts, and which one can change when the bridge restarts: check for `arm_joint_*` or
`grinder_joint_*` in the names, or use `/tf`, which has everything.

The cameras are shapes and frames so far, `wrist_cam` and `overhead_cam` (z out of the lens, x right, y down). They do
not produce pictures yet.

## Jog it

```bash
bazel run //tools/jogging:jog_interactive -- --instance=icon
```

Type a joint's number, then hold the left or right arrow key. Space stops, `q` goes back.

| 0 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll |

The grinder is a part of its own, with one joint: add `--part_name=grinder`.

**Jogging does not check for collisions.** It will not stop you from driving into the table, the mast or the arm itself.

## Move it

`move_robot` plans a path around the table, the mast and the arm itself, and runs it in ICON:

```bash
bazel run //tools/move -- --pose=staging                     # or demo
bazel run //tools/move -- --x=0.25 --y=0.05 --height=0.10    # the grinder's outlet over a point of the table
```

x is forward and y is left of the arm's base, in metres; height is from the table to the outlet. The outlet points down
to within 3 degrees (`--tilt`). Five joints cannot also choose how it is turned about that axis, so that is left free.

- The wrist camera hangs about 29 mm below the outlet, so heights of 3 cm and less are refused.
- `--pose=rest` is refused: that pose is inside the arm base ([assembly.md](assembly.md#arm-base-and-overhead-camera)).
- The table is assumed to be where the arm base stands. Its size and colour are made up.
- It only knows what is in the model: not hands, plates or anything else on the table.

### Demo: what goes around, what is refused

With RViz open:

```bash
bazel run //tools/move:demo      # Enter for each step; -- --nopause to run through
```

1. Across the table with nothing in the way: a flat sweep.
2. Back, with a post in between: the planner goes over or around it, not always the same way.
3. A target inside the post: the planner refuses.
4. `shoulder_pan` beyond its range, then too fast, sent to ICON without the planner: ICON refuses, the arm stays put.

ICON checks joint limits, not collisions. Only the planner knows about the post, the table and the mast. The post waits
in a corner of the table, and the demo moves it only in the planner's world, which RViz shows. In Gazebo it stays there.

If ICON is `FAULTED`: `inctl icon clear-faults --address=localhost:17080 --instance_name=icon`, twice if needed.
Stop everything with `inctl solution stop --address=localhost:17080`.

## What is where

| | |
|---|---|
| `models/piper_arm/`, `models/piper_grinder/` | the five-joint arm and the grinder's drive, each an ICON device. The SDF, GLB, limits and poses are written by `tools/build_sdf.py` from `assets/piper_bot.xml` |
| `models/table/`, `models/post/` | the table top, and the demo's obstacle |
| `configs/scene.updates.pbtxt` | where the grinder, the table and the post are, and which parts may overlap |
| `configs/icon_sim.textproto` | ICON: the parts `arm` (five joints) and `grinder` |
| `configs/flowstate_ros_bridge.textproto`, `configs/piper.rviz` | RViz's bridge and view |
| `tools/move/` | planned moves, and the demo |
| `tools/jogging/` | the jogging tool, from [intrinsic-omts](https://github.com/intrinsic-ai/intrinsic-omts) |
| `MODULE.bazel`, `bazel/` | the Core pin and its patches, adapted from intrinsic-omts |

After changing a part or a pose: `uv run python tools/build_assembly.py && uv run python tools/build_sdf.py`.
