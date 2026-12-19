# The arm on Intrinsic Core

`//:piper_solution` runs the arm on [Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core): ICON controls
it, a motion planner plans for it and Gazebo simulates it. Simulation only so far. It needs no GPU. Perception is optional: [a RealSense D435 overhead](#see-and-avoid-with-an-overhead-d435).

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

The cameras are shapes and frames, `wrist_cam` and `overhead_cam` (z out of the lens, x right, y down). Only the D435
produces pictures.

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

## See and avoid, with an overhead D435

An option: the overhead camera as a RealSense D435, on the mount of
[SO-ARM100 pull request 128](https://github.com/TheRobotStudio/SO-ARM100/pull/128).

```bash
tools/deploy.sh d435             # plain tools/deploy.sh goes back to the small camera
tools/things.sh put              # a plate, a cup and a box, in Gazebo only: the planner is not told
bazel run //tools/move:obstacles
bazel run //tools/move -- --x=0.22 --y=0.15 --height=0.08
bazel run //tools/move -- --x=0.24 --y=-0.18 --height=0.08     # goes around the cup
tools/things.sh remove
```

`obstacles` moves the arm out of the picture, takes one depth picture, removes the table and the arm from it, and raises
a pillar in every 5 cm square that has something in it, 1 cm higher than what it saw. The planner goes around the
pillars; RViz shows them. `-- --clear` lowers them.

- **It is one look, not a guard.** Nothing that moves or arrives afterwards is seen, hands included. Look again before
  every move.
- It covers x 0.10 to 0.50 and y -0.35 to 0.35 m from the arm's base. Things outside that, or lower than 1 cm, do not
  count. A square it cannot see counts as tall as the tallest thing next to it; if nothing is next to it, it refuses.
- At most 40 squares, and things up to 39 cm.
- The simulated depth has no noise and no holes. A real D435 has both, above all on glass, shiny metal and edges.
  Do not count on it to see glass.

### The real camera, with the arm still simulated

Tested with a D435i. It needs a USB 3 cable and Docker; many USB-C cables are only USB 2, and then its depth does not start.

```bash
for d in /sys/bus/usb/devices/*; do grep -qs 0b3a $d/idProduct && cat $d/speed; done   # 0b3a is a D435i; must say 5000 or more
tools/build_camera_image.sh      # the driver, in ../ros_cameras_ws; about 50 minutes the first time, 600 MB
tools/deploy.sh real-d435
kubectl logs -n app-resources rs-realsense-driver-0 --all-containers | grep "Serial No"   # into configs/d435_real_camera.textproto, deploy again
bazel run //tools/move:obstacles
```

- The driver is [an open pull request](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56), pinned in
  `tools/build_camera_image.sh`. It runs as a privileged container, to reach the camera.
- Every look levels the camera on the table it sees, which must fill at least a fifth of the picture. That corrects tilt
  and height. Sideways position and heading are the mount's design, unmeasured.
- The real arm is not connected, so where it stands is unknown and it counts as an obstacle, cables included. Turn it out
  of the picture, and clear the table: 40 squares are soon full. Or leave out the part where it stands:
  `bazel run //tools/move:obstacles -- --area=0.15,0.5,-0.05,0.35` (x from, x to, y from, y to). Nothing outside is avoided.
- The picture does not reach the far right of the area (about y below -0.25). What it cannot see counts as tall.
- The grinder is wide and a pillar is wider than the thing in it, so a target needs about 10 cm to the side of a thing.

If ICON is `FAULTED`: `inctl icon clear-faults --address=localhost:17080 --instance_name=icon`, twice if needed.
Stop everything with `inctl solution stop --address=localhost:17080`.

## What is where

| | |
|---|---|
| `models/piper_arm/`, `models/piper_grinder/` | the five-joint arm and the grinder's drive, each an ICON device. The SDF, GLB, limits and poses are written by `tools/build_sdf.py` from `assets/piper_bot.xml` |
| `models/realsense_driver/`, `images/` | the real D435's driver, and its container image (not in git) |
| `models/overhead_d435/`, `models/pillar/`, `configs/d435*` | the D435 option: the camera's sensors, the pillars, and where they are |
| `models/table/`, `models/post/` | the table top, and the demo's obstacle |
| `configs/scene.updates.pbtxt` | where the grinder, the table and the post are, and which parts may overlap |
| `configs/icon_sim.textproto` | ICON: the parts `arm` (five joints) and `grinder` |
| `configs/flowstate_ros_bridge.textproto`, `configs/piper.rviz` | RViz's bridge and view |
| `tools/move/` | planned moves, the demo, and what the D435 sees as obstacles |
| `tools/jogging/` | the jogging tool, from [intrinsic-omts](https://github.com/intrinsic-ai/intrinsic-omts) |
| `MODULE.bazel`, `bazel/` | the Core pin and its patches, adapted from intrinsic-omts |

After changing a part or a pose: `uv run python tools/build_assembly.py && uv run python tools/build_sdf.py`.
