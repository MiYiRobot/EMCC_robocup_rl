"""Isaac Lab asset configurations for the RobotCup models."""

import os

import isaaclab.sim as sim_utils
from isaaclab.assets.articulation import ArticulationCfg

from bipedal_locomotion.actuators import DelayedImplicitActuatorCfg


_CURRENT_DIR = os.path.dirname(__file__)

ROBOTCUP_JOINT_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
    "waist_yaw_joint",
]

ROBOTCUP_DEFAULT_JOINT_POS = {
    "left_hip_pitch_joint": -0.2,
    "left_hip_roll_joint": 0.0,
    "left_hip_yaw_joint": 0.0,
    "left_knee_joint": 0.42,
    "left_ankle_pitch_joint": -0.23,
    "left_ankle_roll_joint": 0.0,
    "right_hip_pitch_joint": -0.2,
    "right_hip_roll_joint": 0.0,
    "right_hip_yaw_joint": 0.0,
    "right_knee_joint": 0.42,
    "right_ankle_pitch_joint": -0.23,
    "right_ankle_roll_joint": 0.0,
    "waist_yaw_joint": 0.0,
}


def _make_robotcup_cfg(usd_path: str) -> ArticulationCfg:
    """Create the common RobotCup articulation configuration."""

    return ArticulationCfg(
        spawn=sim_utils.UsdFileCfg(
            usd_path=usd_path,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                rigid_body_enabled=True,
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=10000.0,
                max_angular_velocity=10000.0,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=4,
                solver_velocity_iteration_count=0,
            ),
            activate_contact_sensors=True,
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            # The default pose puts the lowest foot point about 0.5558 m below
            # the pelvis frame. Keep a small clearance above the plane at reset.
            pos=(0.0, 0.0, 0.558),
            joint_pos=ROBOTCUP_DEFAULT_JOINT_POS,
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.9,
        actuators={
            "legs_heavy": DelayedImplicitActuatorCfg(
                joint_names_expr=[
                    ".*_hip_(pitch|roll|yaw)_joint",
                    ".*_knee_joint",
                    "waist_yaw_joint",
                ],
                armature=0.161777558,
                effort_limit=60.0,
                velocity_limit=5.0,
                stiffness=159.67,
                damping=10.16,
                friction=0.0,
                min_delay=0,
                max_delay=4,
            ),
            "ankles": DelayedImplicitActuatorCfg(
                joint_names_expr=[".*_ankle_(pitch|roll)_joint"],
                armature=0.053923687,
                effort_limit=36.0,
                velocity_limit=5.0,
                stiffness=53.22,
                damping=3.39,
                friction=0.0,
                min_delay=0,
                max_delay=4,
            ),
        },
    )


ROBOTCUP_MINI_CFG = _make_robotcup_cfg(
    os.path.join(_CURRENT_DIR, "../usd/ROBOTCUP_MINI/usd/robotcupmini.usd")
)
ROBOTCUP_FULL_CFG = _make_robotcup_cfg(
    os.path.join(_CURRENT_DIR, "../usd/ROBOTCUP_FULL/usd/robotcup.usd")
)

