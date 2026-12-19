# How it is put together

A stock SO-101 follower arm, except that the last link and the jaw are replaced. The wrist frame takes the
place of `Wrist_Roll_Follower` and holds a Piper grinder in line with the gripper motor. The gripper motor
turns a fork, and the fork turns the grinder's T-handle while the frame holds its body still.

![Exploded view of the wrist](wrist_exploded.png)

## Parts

| | Printed part (`assets/parts/`) | Fasteners |
|---|---|---|
| 1 | `wrist-m4.stl`, wrist frame, PLA, strong | the stock motor and wrist-roll horn screws |
| 2 | `drive-v2.stl`, drive fork, PLA, strong | 4 M3x6 pan head and the horn's centre screw (stock); 1 M3x12 socket head and 1 M3 nut (pinch) |
| 2 | `drive-v2-pad.stl`, pinch pad, PLA, strong | none |
| 3 | Piper grinder, about 400 g (not printed) | none |
| 4 | `clamp-m4.stl`, clamp cap, PLA | 2 M4x20 socket head, 2 M4 nuts |
| 5 | `cam-tip.stl`, camera bracket, PLA, strong | 2 M3x20 socket head (M3x16 also fits), 2 M3 nuts |
| 6 | 32 x 32 mm USB camera board, Innomaker U20CAM-720P (not printed) | 4 M2 servo screws |

The STLs are in the orientation they print in. Do not line them up by their own origins; use the model below.

## Order

This order follows from the design notes; it is not a record of the first build.

1. Slide the nuts into the wrist frame: 2 M4 in the ears from their outer sides, 2 M3 in the block at the
   cradle's end from the outer face.
2. Fit the gripper motor and the wrist-roll horn to the frame with the stock screws, as on the stock part.
3. Screw the fork to the gripper motor's horn, with the key down the fork's bore.
4. Drop the M3 nut into the slot in the fork's jaw, start the M3x12 screw from outside, and put the pad in its
   pocket inside the jaw.
5. Turn the fork so its jaws open towards the cradle's open side. Slide the grinder in sideways, handle into
   the fork and body into the cradle. The handle fits one way round only.
6. Close the clamp cap with the 2 M4x20 bolts (3 mm key). A 1 mm gap is designed in, so it squeezes the body.
7. Tighten the pinch screw until the handle has no play. Do not force it.
8. Bolt on the camera bracket (2.5 mm key), then the camera, lens outwards, with the plug through the window.

To take the grinder out, go backwards from 7.

## Arm base and overhead camera

The arm stands on an `arm_base`, and a mast clipped into the arm base's left end (the arm's own left, +y) carries a
second 32 x 32 mm camera. The four printed parts are SO-ARM100's
[overhead camera mount](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Optional/Overhead_Cam_Mount_32x32_UVC_Module),
unchanged, in `assets/so101/overhead_cam_mount/`; its README has the assembly steps. The board sits on the back of the
top plate, and the lens looks through it, 25 degrees forward from straight down.

**The mast is in the arm's way.** By the model:

- **`rest` runs into the arm base and the mast's foot.** It was set by hand before they were fitted.
- `demo` clears the mast by 26 mm, `staging` by 62 mm.
- At staging height, turning left past pan -69 degrees comes within 20 mm of the mast, and it touches at about -78.

`piper_bot/rest.py` and `stage.py` do not know about the mount.

**Or a RealSense D435**, on the mount's other top piece from
[SO-ARM100 pull request 128](https://github.com/TheRobotStudio/SO-ARM100/pull/128), unchanged, in
`assets/so101/overhead_cam_mount_d435/`. The rest of the mast is the same. It looks 23.5 degrees forward from straight
down. `assets/piper_bot_d435.xml` is the model with it, and only the simulation uses that so far
([intrinsic.md](intrinsic.md#see-and-avoid-with-an-overhead-d435)). The camera's top faces the front, as built. On
the real mount the table came out 2.3 degrees and 1 mm off this design.

## The model

`assets/piper_bot.xml` is the whole robot in MuJoCo, with `rest`, `staging` and `demo` as keyframes:

```bash
uv run python -m mujoco.viewer --mjcf=assets/piper_bot.xml
```

- The printed parts are the real meshes, in the positions they were designed in. The grinder and the camera
  board are simple shapes.
- Arm joints are the same angles as in `assets/poses.json`, in radians.
- Geom group 3 on the wrist (`cover_*`) is a few simple shapes that enclose everything there, for planning.
  They carry the mass. The whole wrist is estimated at 0.67 kg; only the grinder was weighed.
- No geom collides with anything until you set `contype` and `conaffinity`.
- There is no table, and its height has not been measured. The arm base's underside is 7.4 mm below the arm's base
  origin, but at `rest` the model's lowest point is 58 mm below it.

`tools/build_assembly.py` writes the model and these pictures. Run it again after changing a part or a pose.

## Frames

The wrist frame **F** is the body `grinder_wrist`, the stock part's own frame. In mm:

| | |
|---|---|
| wrist-roll axis | z, through x = 0, y = 0 |
| gripper motor axis, and the grinder's | along y, through x = 20, z = 24.35 |
| motor horn face | y = -18.78 |
| grinder outlet (site `outlet`, z pointing out) | (20, -207.98, 24.35) |
| camera plate's centre (camera `wrist_cam` is 18 mm in front) | (-57.2, -219.0, 45), turned 35 degrees in towards the grinder |

The camera `overhead_cam` is at (31.6, 116.0, 533.8) mm in the arm's base frame, by design: x forward, y left, z up.

F in the arm's `gripper` body: half a turn about x, moved by (0, -0.22, 0.95) mm.

Not measured on the real robot, so check before relying on them:

- **The fork's angle.** Joint `gripper` is 0 in the middle of the motor's stored range (raw 2040 to 3511), with
  the handle drawn along x. How the fork really sits on the horn, and which way is positive, are not known.
- **The cameras.** Their positions are from the design, and which way up the overhead picture comes out is assumed.
  The 70.5 degree vertical field of view was borrowed from an earlier calibration at another resolution. Calibrate them
  before measuring anything from a picture.
