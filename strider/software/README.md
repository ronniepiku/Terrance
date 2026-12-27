# Strider: simulation, calculations and training

Everything that was written for Strider in software. There is no program yet that runs on the robot itself: see
[what is still missing](#what-is-still-missing).

| Folder | What it holds |
| --- | --- |
| `companion_lab/` | The training package for NVIDIA Isaac Lab: the robot, the stairs, the rewards, nine exams and the tests. [Start here to train](companion_lab/README.md) |
| `models/strider_3.xml` | The robot as a MuJoCo model, written by `scripts/robots.py` |
| `scripts/` | The calculations behind the design: model, stairs, stops, lifting and cost |
| `onboard/` | What Strider's own computer has to hold and run without internet. [The design](#working-offline) |

Centaur, the four-legged version, is in the same files because the two robots share their arms, head and code. It does
nothing unless you name it in a command.

## Look at the robot in MuJoCo

    python3 -m venv ~/strider-env
    source ~/strider-env/bin/activate
    pip install mujoco numpy scipy usd-core
    python -m mujoco.viewer --mjcf=models/strider_3.xml

Nothing holds the robot up in this view, so it folds to the floor when the simulation runs. Press Space to stop it.

## The scripts

Run them from the `scripts` folder, with the environment above switched on.

| Command | What it does | Time |
| --- | --- | --- |
| `python robots.py` | Writes the MuJoCo models and prints where the mass is | 1 s |
| `python climb.py strider` | Every flight of stairs in the report, up and down, with loads and shoves | 13 min |
| `python climb.py strider steep down 0 2 12` | 12 random flights of one case: no shove, 2 kg load | 1 min |
| `python stops.py` | 100 stops on the stairs: a controlled kneel, one dead motor, or no power | 5 min |
| `python hands.py` | Two-handed lifts and the forces at a door handle | 1 min |
| `python bom.py` | What the robot costs, part by part | 1 s |
| `python make_usd.py` | Writes the robot for the training package | 2 s |
| `python check_usd.py` | Compares that file with the MuJoCo model | 5 s |
| `python -m unittest` | Quick checks of all of the above | 1 min |

Times are for four CPU cores. The scripts were last run with MuJoCo 4.2.0 on Python 3.12 and 3.13.

## When you change the robot

1. Put the new length, mass or motor in `scripts/robots.py` (`StriderSpec` and `Arms`) or `scripts/parts.py` (motors).
   Lengths there are in metres and masses in kilograms.
2. Run `python robots.py`, `python make_usd.py`, `python check_usd.py` and `python -m unittest`.
3. Train again. A policy only fits the robot that it was trained on.

| In the CAD | In `scripts/robots.py` |
| --- | --- |
| Thigh length, 205 mm | `StriderSpec.thigh` |
| Shin length, 290 mm | `StriderSpec.shin` |
| Ankle height, 55 mm with the sole | `StriderSpec.ankle_height` |
| Half the distance between the hips, 65 mm | `StriderSpec.half_hips` |
| Yaw axis behind the hip, 60 mm | `StriderSpec.yaw_behind` |
| Sole ahead of and behind the ankle, 105 and 55 mm | `StriderSpec.toe`, `StriderSpec.heel` |
| Ankle crank, 24 mm, and the lever on the foot, 36 mm | `StriderSpec.crank`, `StriderSpec.horn` |
| Upper arm 220 mm, forearm 180 mm | `Arms.upper`, `Arms.fore` |
| Weight of a printed part | the field with that part's name |

## Working offline

Strider must do everything it has learned with no internet and no desktop in reach. The desktop trains and stores, and
nothing that Strider does may wait for it. The whole design (private link):
https://claude.ai/artifact/DQKRSPRchDEXSqP3pFeDrL

    cd onboard
    python budget.py
    python -m unittest

`budget.py` needs nothing but Python. It adds up the memory of every program on the 8 GB computer, with the source of each
number, and shows which skill model and which language model fit together. On paper the 2B language model and the SmolVLA
skill model fit, with 1.3 GB to spare after a reserve of 1 GB. The 4B language model doesn't fit beside a skill, and GR00T
doesn't fit at all beside the programs that always run. Nobody has run the whole set together yet, so measure it on the
real computer first.

Change a number in `budget.py` when you have measured it, or when you choose another model or computer.

## What is still missing

- **A trained policy.** The training was started, saved and scored for a few steps on a machine without a graphics card.
  Nothing has learned to walk yet, and the rewards will need adjusting.
- **The software on the robot.** Still to be written: the motor drivers over CAN, the program that runs the policy 50
  times a second, the safety controller that makes the robot kneel, the battery monitor, the cameras, speech, the
  skill manager and the gripper control. Its inputs, its outputs and the ankle conversion are described in
  `companion_lab/README.md`.

## Limits of the calculations

- `climb.py` uses one slow scripted controller, which knows exactly where the robot is on the stairs. It shows what the
  hardware can do, not how a trained robot will move. Backlash and flex are not modelled, and parts of the robot can
  pass through each other.
- `stops.py` uses assumed gearbox drag, so compare its cases with each other and don't trust the last digit.
- `hands.py` is static. Allow about double in motion.
- Masses of wiring and electronics are estimates.
