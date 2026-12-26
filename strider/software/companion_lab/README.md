# Companion Lab: training for Strider 3 and Centaur 2

Reinforcement learning tasks for both robots in NVIDIA Isaac Lab 3.1. One policy per robot learns to walk at a given speed, first on low steps and then on stairs up to 23 cm high, while its arms move and carry loads. Nothing here needs Isaac Sim: physics runs in Newton (MuJoCo-Warp) on the graphics card.

Nothing has been trained yet. All tasks were run for a few steps on a machine without a graphics card, which shows that they start, learn, save, load and score. It says nothing about how well the robots will walk. Expect to adjust the rewards after the first runs.

## What you need

- Ubuntu 24.04 or Windows 11, and Python 3.12 (`uv` installs it for you)
- An NVIDIA driver of at least 595.58.03 on Linux or 595.97 on Windows ([Isaac Lab 3.1 requirements](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/isaaclab/installation.html))
- About 15 GB of disk

## Install

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), open a terminal in the folder that holds this README, and run:

```
uv venv --python 3.12 env_isaaclab
source env_isaaclab/bin/activate               (Windows: env_isaaclab\Scripts\activate)
uv pip install isaaclab==3.1.0 --index https://pypi.nvidia.com --torch-backend cu130
uv pip install --no-deps -e .
```

Check the installation. Eleven tests should pass:

```
python -m unittest discover tests
```

## Train

Do a short run on the flat first. It shows in minutes whether everything works, and the robot should walk by the end.

```
isaaclab train --rl_library rsl_rl --task Companion-Strider-Flat --num_envs 4096 physics=newton_mjwarp
```

Then the stairs:

```
isaaclab train --rl_library rsl_rl --task Companion-Strider-Stairs --num_envs 4096 physics=newton_mjwarp
```

- For Centaur, write `Centaur` in place of `Strider` in any command here. Four legs learn sooner, so if Strider doesn't learn to walk, a run with Centaur shows whether the set-up is at fault.
- Each run uses one card: add `--device cuda:0` for the RTX 5080 or `--device cuda:1` for the RTX 3080 Ti, and you can run two at once. The order of the cards can differ, so check it with `nvidia-smi`.
- If a card runs out of memory, halve `--num_envs`.
- Watch the curves with `tensorboard --logdir logs/rsl_rl`. `Curriculum/stairs` is the average difficulty that the robots have reached, from 0 (5 cm steps) to 9 (23 cm steps). If it stops well below 9, look at which penalty in `Episode_Reward/` is largest.

## Watch and score

```
isaaclab play --rl_library rsl_rl --task Companion-Strider-Exam-Steep-Up --num_envs 1 --viz newton physics=newton_mjwarp env.scene.terrain.terrain_generator.num_rows=1 env.scene.terrain.terrain_generator.num_cols=1
```

The last two settings give one staircase in front of the camera. Without them the floor is a grid of tiles, and the camera can start where there is no robot, so you see an empty floor. Use them for watching, not for training. To watch a training run, add `--viz newton --max_visible_envs 64 "env.viewer.eye=[0.0,-30.0,22.0]"` to its command.

This takes the newest stair policy by itself, and saves it as `policy.onnx` and `policy.pt` in the `exported` folder of its run, ready for the robot's computer. For an older one, add `--checkpoint` and the path of its `model_….pt` file under `logs/rsl_rl`.

Nine exams for each robot put it on one staircase at full height, with random loads, friction, motor strength and shoves. They match the staircases in the design report.

```
isaaclab play --rl_library rsl_rl --task Companion-Strider-Exam-Steep-Up --evaluate --num_envs 200 physics=newton_mjwarp
```

| Exam | Step height and depth |
| --- | --- |
| `Exam-Standard-Up`, `-Down` | 200 and 240 mm |
| `Exam-Tall-Up`, `-Down` | 220 and 245 mm |
| `Exam-Steep-Up`, `-Down` | 230 and 210 mm |
| `Exam-Shallow-Up`, `-Down` | 150 and 300 mm |
| `Exam-Winders` | 200 mm, turning steps |

`finished` is the share that walked the whole flight. `fallen` and `tipped` are falls, and `time_out` means too slow. I suggest 95% finished on every exam before you try a real staircase.

## What the robot knows

The policy sees only what the real robot can measure: turning speed and tilt, joint angles and speeds, its own last commands, the wanted speed, and a map of the ground 1.2 m by 0.8 m ahead, which will come from the depth camera. Noise and delay are added to all of it. It sends joint angles 50 times a second, and the motors follow them with the torque, speed and heat limits from their data sheets.

## What to change

| You want to | Change |
| --- | --- |
| Use your own stairs | the sizes in `companion_lab/tasks/terrains.py` |
| Walk faster or slower | `lin_vel_x` in `companion_lab/tasks/strider.py` or `centaur.py` |
| Change a reward | `RewardsCfg` in `companion_lab/tasks/base.py`, or the robot's own file |
| Train longer | `--max_iterations`, or `companion_lab/tasks/agents.py` |
| Change a mass, length or motor | `robots.py` in the design scripts, then run `make_usd.py` there |

## Known limits

- The motors' rotor inertia and gearbox drag are estimates, because the makers don't publish them. Training varies them by about half. Measure them on your first motor and put the real values into `parts.py`.
- Parts of the robot can pass through each other in training. A penalty keeps the feet apart, but look for crossing legs when you watch a policy.
- Strider's ankle is modelled as two separate joints. On the robot two push-rods move both and share their travel, so a foot that points far up can't tilt sideways as well. A penalty keeps the policy inside that travel. The controller on the robot has to convert: `sin(motor angle) = 1.5 sin(ankle + 8°) ± 1.46 sin(ankle_roll)`, with the numbers from `strider_rods.json`.
