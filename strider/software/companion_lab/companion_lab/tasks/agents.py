"""Learning settings: PPO from rsl_rl. They follow Isaac Lab's own settings for legged robots of this kind."""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


@configclass
class StairsPPOCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 5000
    save_interval = 100
    experiment_name = "companion_stairs"
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    actor = RslRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.8),
    )
    critic = RslRlMLPModelCfg(hidden_dims=[512, 256, 128], activation="elu", obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.008,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class StriderStairsPPOCfg(StairsPPOCfg):
    experiment_name = "strider_stairs"


@configclass
class CentaurStairsPPOCfg(StairsPPOCfg):
    experiment_name = "centaur_stairs"
    max_iterations = 3000


@configclass
class StriderFlatPPOCfg(StairsPPOCfg):
    experiment_name = "strider_flat"
    max_iterations = 1000

    def __post_init__(self):
        super().__post_init__()
        self.actor.hidden_dims = self.critic.hidden_dims = [256, 128, 128]


@configclass
class CentaurFlatPPOCfg(StriderFlatPPOCfg):
    experiment_name = "centaur_flat"
    max_iterations = 500
