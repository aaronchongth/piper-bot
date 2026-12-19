# The arm on Intrinsic Core

`//:piper_solution` runs the arm on [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core): ICON controls
it and Gazebo simulates it. Simulation only so far. It needs no GPU, and there is no perception.

## Once per machine

1. Follow Core's [getting started](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/tutorials/getting_started.md)
   up to and including `intrinsic-base`, at the release pinned in `MODULE.bazel` (20261022.0).
2. Install bazelisk as `bazel`, git-lfs (`git lfs install`), and the `libxml2.so.2` link from the same guide.
3. For RViz: `sudo apt install ros-lyrical-desktop ros-lyrical-rmw-zenoh-cpp`.

## Deploy

```bash
bazel run //:piper_solution -- --address=localhost:17080 --operation_mode=sim
inctl icon status --address=localhost:17080 --instance_name=icon     # wait for ENABLED
```

If a solution was already running, also reload the simulator, or Gazebo keeps the old model:

```bash
inctl world reset --address=localhost:17080
```

The first build compiles Core from source, Gazebo included. Later ones take seconds.

## See it

```bash
tools/rviz.sh       # where the solution believes the arm is
tools/gazebo.sh     # the physics simulation; needs the `gz` command
```

Your own ROS commands need the same settings as `tools/rviz.sh`, `ROS_DOMAIN_ID=0` included. On `/joint_states` the
bridge uses a UR arm's joint names, in the order of the table below.

The cameras are shapes and frames so far, `wrist_cam` and `overhead_cam` (z out of the lens, x right, y down). They do
not produce pictures yet.

## Jog it

```bash
bazel run //tools/jogging:jog_interactive -- --instance=icon
```

Type a joint's number, then hold the left or right arrow key. Space stops, `q` goes back.

| 0 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper (turns the grinder) |

The simulation has no table, and the arm does not collide with itself or the overhead camera's mast, which is part of
the same model. It will not stop you from jogging into any of them.

If ICON is `FAULTED`: `inctl icon clear-faults --address=localhost:17080 --instance_name=icon`, twice if needed.
Stop everything with `inctl solution stop --address=localhost:17080`.

## What is where

| | |
|---|---|
| `models/piper_arm/` | the arm as an ICON device. The SDF, GLB, limits and poses are written by `tools/build_sdf.py` from `assets/piper_bot.xml` |
| `configs/icon_sim.textproto` | ICON: one part, `arm`, with all six joints |
| `configs/piper.rviz` | the RViz view |
| `tools/jogging/` | the jogging tool, from [intrinsic-omts](https://github.com/intrinsic-ai/intrinsic-omts) |
| `MODULE.bazel`, `bazel/` | the Core pin and its patches, adapted from intrinsic-omts |

After changing a part or a pose: `uv run python tools/build_assembly.py && uv run python tools/build_sdf.py`.
