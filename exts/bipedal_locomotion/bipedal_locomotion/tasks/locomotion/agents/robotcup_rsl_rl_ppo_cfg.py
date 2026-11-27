"""RSL-RL runner configurations for the RobotCup tasks."""

from isaaclab.utils import configclass

from .limx_rsl_rl_ppo_cfg import SF_TRON2AFlatPPORunnerCfg


@configclass
class RobotCupMiniFlatPPORunnerCfg(SF_TRON2AFlatPPORunnerCfg):
    """PPO settings for the RobotCup Mini asset."""

    experiment_name = "robotcup_mini_flat"


@configclass
class RobotCupFullFlatPPORunnerCfg(SF_TRON2AFlatPPORunnerCfg):
    """PPO settings for the RobotCup Full asset."""

    experiment_name = "robotcup_full_flat"

