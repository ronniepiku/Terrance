"""Train the Terrance walking policy with Brax PPO (legacy MuJoCo Playground 0.2.0).

    python train_walk.py --logdir ~/terrance/runs/walk1            # full run
    python train_walk.py --logdir /tmp/smoke --smoke              # 1-minute check
"""
import argparse, functools, json, time
from pathlib import Path

import jax
from brax.training.agents.ppo import networks as ppo_networks
from brax.training.agents.ppo import train as ppo
from mujoco_playground import wrapper
from mujoco_playground._src import locomotion

import terrance_walk  # registers TerranceJoystick

p = argparse.ArgumentParser()
p.add_argument("--logdir", required=True)
p.add_argument("--timesteps", type=int, default=150_000_000)
p.add_argument("--num_envs", type=int, default=2048)   # RTX 3060 12 GB; lower if out of memory
p.add_argument("--impl", default="jax", choices=["jax", "warp"])
p.add_argument("--smoke", action="store_true")
a = p.parse_args()

cfg = locomotion.get_default_config("TerranceJoystick")
env = locomotion.load("TerranceJoystick", config=cfg, config_overrides={"impl": a.impl})
eval_env = locomotion.load("TerranceJoystick", config=cfg, config_overrides={"impl": a.impl})

params = dict(
    num_timesteps=a.timesteps, num_evals=15, reward_scaling=1.0, episode_length=cfg.episode_length,
    normalize_observations=True, action_repeat=1, unroll_length=20, num_minibatches=32,
    num_updates_per_batch=4, discounting=0.97, learning_rate=3e-4, entropy_cost=0.005,
    num_envs=a.num_envs, batch_size=256, max_grad_norm=1.0, clipping_epsilon=0.2,
    num_resets_per_eval=1, num_eval_envs=128,
)
if a.smoke:
    params.update(num_timesteps=8192, num_envs=64, batch_size=16, num_minibatches=4,
                  num_evals=2, num_eval_envs=8, episode_length=100, unroll_length=8)
net = functools.partial(
    ppo_networks.make_ppo_networks,
    policy_hidden_layer_sizes=(512, 256, 128), value_hidden_layer_sizes=(512, 256, 128),
    policy_obs_key="state", value_obs_key="privileged_state")

logdir = Path(a.logdir).expanduser().resolve()
ckpt = logdir / "checkpoints"
ckpt.mkdir(parents=True, exist_ok=True)
(ckpt / "config.json").write_text(json.dumps(cfg.to_dict(), indent=2))
t0 = time.monotonic()

def progress(step, metrics):
    print(f"{step:>12,d} steps  reward {metrics['eval/episode_reward']:8.2f}  "
          f"len {metrics['eval/avg_episode_length']:6.1f}  {time.monotonic()-t0:6.0f}s", flush=True)

train_fn = functools.partial(
    ppo.train, **params, network_factory=net, seed=1, save_checkpoint_path=ckpt,
    wrap_env_fn=wrapper.wrap_for_brax_training, progress_fn=progress)
make_inference_fn, pparams, _ = train_fn(environment=env, eval_env=eval_env)
print("done; checkpoints in", ckpt)
