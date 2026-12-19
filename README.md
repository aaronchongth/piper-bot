# piper-bot

An SO-101 arm (`velma_arm`) that grinds pepper: it carries a Piper grinder on a printed wrist, and the
gripper motor turns it. When the wrist camera sees a red cube, it grinds. A second camera looks down from a mast on its left.

![The arm at staging and at rest](docs/arm.png)

How it is put together, the frames and the model: [docs/assembly.md](docs/assembly.md).
Simulating, jogging and moving it with Intrinsic Core's ICON and Gazebo: [docs/intrinsic.md](docs/intrinsic.md).

## Set up a machine

Tested on Ubuntu 24.04, x86_64, Python 3.12. Needs [uv](https://docs.astral.sh/uv/).

```bash
sudo apt install python3 python3-tk              # tk is for the camera window
sudo usermod -aG dialout,video $USER            # arm and camera access; log out and back in
git clone git@github.com:aaronchongth/piper-bot && cd piper-bot
uv sync
```

Check it without the robot:

```bash
uv run python tests/sim_cases.py                # 7 cases, each must say PASS
uv run python -m piper_bot.rest plan            # clearances on the way down
uv run python -m piper_bot.pepper sim           # simulated arm, with the window
```

Then with the robot, one at a time:

```bash
uv run python -m piper_bot.probe                # read-only; must say "calibration matches motors: True"
uv run python -m piper_bot.camera               # saves outputs/camera.jpg
uv run python -m piper_bot.pepper detect        # 30 s, camera only: show it the red cube
uv run python -m piper_bot.pepper run --grinds 1 --slow
```

The calibration comes from `assets/calibration/`, not LeRobot's cache. It belongs to the arm, not the
computer. If `probe` says `False`, stop and find out why; do not accept a LeRobot calibration prompt,
which writes to the motors.

For a different arm or camera, change `piper_bot/config.py`.

## Run it

```bash
uv run python -m piper_bot.pepper run [--grinds N] [--pose demo|staging] [--wait SECONDS] [--slow] [--no-window]
```

Rest to staging, wait for the cube (60 s), grind 3 times, back to rest, torque off. Ctrl-C while it waits
sends it back to rest.

**The default speed has only run in simulation.** `--slow` is the speed that has run on the real arm. The
faster lift is predicted to reach 55 % elbow load, and the stop is at 60 %, so stay near it the first time.

## Safety

- **Do not run `pepper run` or `piper_bot.rest` with the overhead camera's mount fitted until `rest` has been set again.**
  The saved pose runs into the mount ([docs/assembly.md](docs/assembly.md#arm-base-and-overhead-camera)), and the
  programs do not know it is there.
- Start with the grinder resting on the table, within 8 degrees of the `rest` pose in `assets/poses.json`.
- It knows about the table and itself, not walls, objects or people. Clear the area.
- After a fault while moving, it stops and **holds with torque on**. Support the arm before cutting power.
  `python -m piper_bot.rest` lowers it if it is at staging height or just above the table.
- It stops for load over 60 %, a joint 6 degrees off its path, or a weight correction over 12 degrees.
- The motors power up with goal 0, and writing a goal switches torque on. Write goal = present first.
- The `gripper` motor turns the grinder. Do not run ordinary gripper moves with this wrist fitted.
- Only one program can use the arm's serial port at a time.

## What is where

| | |
|---|---|
| `piper_bot/pepper.py` | the program: cube detection, grinding, the sequence |
| `piper_bot/rest.py`, `goto.py` | the path to and from the table; moves that correct for the grinder's weight |
| `piper_bot/bringup.py` | `Arm`: safe reads, torque on, simple moves. Also first-motion tests |
| `piper_bot/stage.py`, `level.py`, `model.py` | clearances from the real part meshes; poses that keep the grinder vertical |
| `piper_bot/fake.py`, `view.py` | simulated arm and camera; the camera window |
| `piper_bot/config.py` | device names and file locations |
| `piper_bot/probe.py`, `camera.py`, `pan.py`, `summary.py` | tools: read the motors, take a picture, save or turn a held pose, summarise a `bringup` log |
| `assets/poses.json` | `rest`, `staging` and `demo` poses, degrees |
| `assets/parts/` | the printed parts, ready to print |
| `assets/so101/` | arm model from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), Apache-2.0 |
| `assets/piper_bot.xml` | MuJoCo model of the whole robot, written by `tools/build_assembly.py` |
| `cad/` | source of the printed parts |
| `outputs/` | logs and pictures, not in git |

Pan is negative anticlockwise seen from above. Control is P-only (P=16, I=0), so the arm sags under the
grinder unless the move corrects for it, as `goto.follow` does.
