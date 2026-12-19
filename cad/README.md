# CAD source

One folder per printed part: `part.py` (build123d), `part.step`, and `requirements.json` with the dimensions,
fits and sources. The printable STLs are in `assets/parts/`.

To change a part, edit the STEP, or `part.py`. The scripts read each other, so keep the folder names. They were
made with [fab-agent](https://github.com/yadunund/fab-agent) and need these files, which are not here:

| Missing file | What it is |
|---|---|
| `so101-grinder-wrist-m4/ref/piper-body.stl`, `so101-grinder-drive-v2/ref/piper-top.stl` | models of the Piper grinder |
| `so101-grinder-wrist-m4/ref/Wrist_Roll_Follower_SO101.step` | stock part, from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO101/Wrist_Roll_Follower_SO101.step) |
| `so101-grinder-wrist-m4/ref/motor6_in_follower.step` | the gripper motor in place, from the SO-101 assembly STEP |

The wrist frame includes geometry from the stock SO-101 part (Apache-2.0).
