"""RobotCup Mini and Full environment wiring."""

from isaaclab.utils import configclass

from bipedal_locomotion.assets.config.robotcup_cfg import (
    ROBOTCUP_FULL_CFG,
    ROBOTCUP_MINI_CFG,
)
from bipedal_locomotion.tasks.locomotion.cfg.ROBOTCUP.limx_base_env_cfg import (
    RobotCupEnvCfg,
)


def _configure_play(cfg):
    """Apply deterministic settings shared by both RobotCup Play configs."""

    cfg.scene.num_envs = 32
    cfg.observations.policy.enable_corruption = False
    cfg.observations.obsHistory.enable_corruption = False
    cfg.events.mass_inertia = None
    cfg.events.body_physics_material = None
    cfg.events.actuator_gains = None
    cfg.events.base_com = None
    cfg.events.push_robot = None
    cfg.events.reset_base.params["velocity_range"] = {}
    cfg.events.reset_joints.params["position_range"] = (0.0, 0.0)
    cfg.commands.base_velocity.ranges.lin_vel_x = (0.5, 1.0)
    cfg.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
    cfg.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)


@configclass
class RobotCupMiniBaseEnvCfg(RobotCupEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOTCUP_MINI_CFG.replace(
            prim_path="{ENV_REGEX_NS}/Robot"
        )
        self.viewer.origin_type = "env"


@configclass
class RobotCupMiniBaseEnvCfg_PLAY(RobotCupMiniBaseEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _configure_play(self)


@configclass
class RobotCupMiniBlindFlatEnvCfg(RobotCupMiniBaseEnvCfg):
    """RobotCup Mini flat-ground blind locomotion training environment."""


@configclass
class RobotCupMiniBlindFlatEnvCfg_PLAY(RobotCupMiniBaseEnvCfg_PLAY):
    """RobotCup Mini deterministic Play environment."""


@configclass
class RobotCupFullBaseEnvCfg(RobotCupEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = ROBOTCUP_FULL_CFG.replace(
            prim_path="{ENV_REGEX_NS}/Robot"
        )
        self.viewer.origin_type = "env"


@configclass
class RobotCupFullBaseEnvCfg_PLAY(RobotCupFullBaseEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _configure_play(self)


@configclass
class RobotCupFullBlindFlatEnvCfg(RobotCupFullBaseEnvCfg):
    """RobotCup Full flat-ground blind locomotion training environment."""


@configclass
class RobotCupFullBlindFlatEnvCfg_PLAY(RobotCupFullBaseEnvCfg_PLAY):
    """RobotCup Full deterministic Play environment."""

