"""Shared flat-ground environment configuration for the RobotCup robot."""

import math
from dataclasses import MISSING

from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import (
    EventTermCfg as EventTerm,
    ObservationGroupCfg as ObsGroup,
    ObservationTermCfg as ObsTerm,
    RewardTermCfg as RewTerm,
    SceneEntityCfg,
    TerminationTermCfg as DoneTerm,
)
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg, RayCasterCfg
from isaaclab.sim import DomeLightCfg, MdlFileCfg, RigidBodyMaterialCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAACLAB_NUCLEUS_DIR, ISAAC_NUCLEUS_DIR
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

from bipedal_locomotion.tasks.locomotion import mdp


ROBOTCUP_FOOT_BODIES = ["left_ankle_roll_link", "right_ankle_roll_link"]
# Keep this regex for exclusion expressions.  Foot rewards use the explicit
# list below with preserve_order=True so asset and sensor channels agree.
ROBOTCUP_FOOT_PATTERN = "(left|right)_ankle_roll_link"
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

ROBOTCUP_POWER_WEIGHTS = {
    "left_hip_pitch_joint": 0.01,
    "left_hip_roll_joint": 0.1,
    "left_hip_yaw_joint": 0.1,
    "left_knee_joint": 0.01,
    "left_ankle_pitch_joint": 0.1,
    "left_ankle_roll_joint": 0.1,
    "right_hip_pitch_joint": 0.01,
    "right_hip_roll_joint": 0.1,
    "right_hip_yaw_joint": 0.1,
    "right_knee_joint": 0.01,
    "right_ankle_pitch_joint": 0.1,
    "right_ankle_roll_joint": 0.1,
    "waist_yaw_joint": 0.05,
}

ROBOTCUP_DEVIATION_WEIGHTS = {name: 0.005 for name in ROBOTCUP_JOINT_NAMES}


@configclass
class RobotCupSceneCfg(InteractiveSceneCfg):
    """Flat scene shared by the Mini and Full RobotCup assets."""

    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        terrain_generator=None,
        max_init_terrain_level=0,
        collision_group=-1,
        physics_material=RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
            restitution=1.0,
        ),
        visual_material=MdlFileCfg(
            mdl_path=(
                f"{ISAACLAB_NUCLEUS_DIR}/Materials/TilesMarbleSpiderWhiteBrickBondHoned/"
                "TilesMarbleSpiderWhiteBrickBondHoned.mdl"
            ),
            project_uvw=True,
            texture_scale=(0.25, 0.25),
        ),
        debug_vis=False,
    )
    light = AssetBaseCfg(
        prim_path="/World/skyLight",
        spawn=DomeLightCfg(
            intensity=750.0,
            color=(0.9, 0.9, 0.9),
            texture_file=(
                f"{ISAAC_NUCLEUS_DIR}/Materials/Textures/Skies/PolyHaven/"
                "kloofendal_43d_clear_puresky_4k.hdr"
            ),
        ),
    )
    robot: ArticulationCfg = MISSING
    height_scanner: RayCasterCfg | None = None
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/.*",
        history_length=4,
        track_air_time=True,
        update_period=0.0,
    )


@configclass
class CommandsCfg:
    gait_command = mdp.UniformGaitCommandCfg(
        resampling_time_range=(10.0, 10.0),
        debug_vis=False,
        ranges=mdp.UniformGaitCommandCfg.Ranges(
            frequencies=(0.8, 1.0),
            offsets=(0.5, 0.5),
            durations=(0.5, 0.5),
            swing_height=(0.10, 0.20),
        ),
    )
    base_velocity = mdp.UniformVelocityCommandCfg(
        asset_name="robot",
        heading_command=True,
        heading_control_stiffness=1.0,
        rel_standing_envs=0.10,
        rel_heading_envs=1.0,
        debug_vis=True,
        resampling_time_range=(10.0, 10.0),
        ranges=mdp.UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-1.0, 1.0),
            lin_vel_y=(-0.8, 0.8),
            ang_vel_z=(-1.0, 1.0),
            heading=(-math.pi, math.pi),
        ),
    )


@configclass
class ActionsCfg:
    joint_pos = mdp.JointPositionActionCfg(
        asset_name="robot",
        joint_names=ROBOTCUP_JOINT_NAMES,
        scale=0.25,
        use_default_offset=True,
        preserve_order=True,
    )


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        base_ang_vel = ObsTerm(
            func=mdp.base_ang_vel,
            noise=Unoise(n_min=-0.2, n_max=0.2),
            scale=0.25,
        )
        proj_gravity = ObsTerm(
            func=mdp.projected_gravity,
            noise=Unoise(n_min=-0.05, n_max=0.05),
        )
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", joint_names=ROBOTCUP_JOINT_NAMES, preserve_order=True
                )
            },
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", joint_names=ROBOTCUP_JOINT_NAMES, preserve_order=True
                )
            },
            noise=Unoise(n_min=-1.5, n_max=1.5),
            scale=0.05,
        )
        last_action = ObsTerm(func=mdp.last_action)
        gait_phase = ObsTerm(func=mdp.get_gait_phase)
        gait_command = ObsTerm(
            func=mdp.get_gait_command, params={"command_name": "gait_command"}
        )

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    @configclass
    class HistoryObsCfg(PolicyCfg):
        def __post_init__(self):
            super().__post_init__()
            self.history_length = 10
            self.flatten_history_dim = False

    @configclass
    class CriticCfg(ObsGroup):
        base_lin_vel = ObsTerm(func=mdp.base_lin_vel)
        base_ang_vel = ObsTerm(func=mdp.base_ang_vel, scale=0.25)
        proj_gravity = ObsTerm(func=mdp.projected_gravity)
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", joint_names=ROBOTCUP_JOINT_NAMES, preserve_order=True
                )
            },
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", joint_names=ROBOTCUP_JOINT_NAMES, preserve_order=True
                )
            },
            scale=0.05,
        )
        last_action = ObsTerm(func=mdp.last_action)
        gait_phase = ObsTerm(func=mdp.get_gait_phase)
        gait_command = ObsTerm(
            func=mdp.get_gait_command, params={"command_name": "gait_command"}
        )
        robot_joint_torque = ObsTerm(func=mdp.robot_joint_torque, scale=0.05)
        robot_joint_acc = ObsTerm(func=mdp.robot_joint_acc, scale=0.0025)
        feet_lin_vel = ObsTerm(
            func=mdp.feet_lin_vel,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
                )
            },
        )
        robot_mass = ObsTerm(func=mdp.robot_mass)
        feet_contact_force = ObsTerm(
            func=mdp.robot_contact_force,
            params={
                "sensor_cfg": SceneEntityCfg(
                    "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
                )
            },
            scale=0.01,
        )

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    @configclass
    class CommandsObsCfg(ObsGroup):
        velocity_commands = ObsTerm(
            func=mdp.generated_commands, params={"command_name": "base_velocity"}
        )

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()
    commands: CommandsObsCfg = CommandsObsCfg()
    obsHistory: HistoryObsCfg = HistoryObsCfg()


@configclass
class EventsCfg:
    prepare_quantity_for_tron = EventTerm(
        func=mdp.prepare_quantity_for_tron,
        mode="startup",
        params={"asset_cfg": SceneEntityCfg("robot"), "foot_radius": 0.074},
    )
    mass_inertia = EventTerm(
        func=mdp.randomize_rigid_body_mass_inertia,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "mass_inertia_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )
    body_physics_material = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.4, 1.2),
            "dynamic_friction_range": (0.7, 0.9),
            "restitution_range": (0.0, 0.5),
            "num_buckets": 48,
        },
    )
    actuator_gains = EventTerm(
        func=mdp.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "stiffness_distribution_params": (0.8, 1.2),
            "damping_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )
    base_com = EventTerm(
        func=mdp.randomize_rigid_body_coms,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "com_distribution_params": ((-0.05, 0.05),) * 3,
            "operation": "add",
            "distribution": "uniform",
        },
    )
    reset_base = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
            "velocity_range": {
                "x": (-0.5, 0.5),
                "y": (-0.5, 0.5),
                "z": (-0.5, 0.5),
                "roll": (-0.5, 0.5),
                "pitch": (-0.5, 0.5),
                "yaw": (-0.5, 0.5),
            },
        },
    )
    reset_joints = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={"position_range": (-0.2, 0.2), "velocity_range": (0.0, 0.0)},
    )
    push_robot = EventTerm(
        func=mdp.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(5.0, 6.0),
        params={
            "velocity_range": {
                "x": (-0.5, 0.5),
                "y": (-0.5, 0.5),
                "z": (-0.4, 0.4),
                "roll": (-0.52, 0.52),
                "pitch": (-0.52, 0.52),
                "yaw": (-0.78, 0.78),
            }
        },
    )


@configclass
class RewardsCfg:
    track_lin_vel_x_exp = RewTerm( # x方向速度跟踪
        func=mdp.track_lin_vel_x_yaw_frame_exp,
        weight=1.0,
        params={"command_name": "base_velocity", "std": math.sqrt(0.30)},
    )
    track_lin_vel_y_exp = RewTerm(  # y方向速度跟踪
        func=mdp.track_lin_vel_y_yaw_frame_exp,
        weight=1.0,
        params={"command_name": "base_velocity", "std": math.sqrt(0.30)},
    )
    track_ang_vel_z_exp = RewTerm(  # z轴角速度跟踪
        func=mdp.track_ang_vel_z_exp,
        weight=0.8,
        params={"command_name": "base_velocity", "std": math.sqrt(0.25)},
    )
    base_height_exp = RewTerm(  # 基座高度
        func=mdp.base_height_exp,
        weight=0.6,
        params={"std": math.sqrt(0.005), "target_height": 0.558},
    )
    keep_balance = RewTerm(func=mdp.stay_alive, weight=1.0)     # 存活奖励
    gait_reward = RewTerm(  # 步态奖励
        func=mdp.GaitReward,
        weight=0.5,
        params={
            "tracking_contacts_shaped_force": 0.8,   # 接触力匹配权重,鼓励摆动脚不要碰地
            "tracking_contacts_shaped_vel": 1.0,     # 脚步速度匹配权重
            "tracking_contacts_shaped_height": 0.00,   # 脚步高度匹配权重 
            "gait_force_sigma": 25.0,   # 误差项尺度参数
            "gait_vel_sigma": 0.25,
            "gait_height_sigma": 0.005,
            "touch_down_vel": 0.0,  # 脚落地时的目标速度
            "kappa_gait_probs": 0.05,   # 接触概率平滑参数
            "command_name": "gait_command", # 从 gait_command中读取步态参数
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "use_reference_motion": True,    # 使用参数运动轨迹辅助步态奖励
        },
    )
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.15) # 基座稳定性奖励，负值为惩罚基座绕xy轴摆动
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-0.5)  #  惩罚基座上下窜动
    body_lin_acc = RewTerm(
        func=mdp.body_lin_acc_l2,
        weight=-0.002,  # 惩罚基座线性加速度，减少震动和冲击
        params={"asset_cfg": SceneEntityCfg("robot", body_names="pelvis")},
    )
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-1.0) # 惩罚身体倾斜，鼓励平稳姿态
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01) # same  惩罚相邻时间步动作变化太大
    # action_smoothness = RewTerm(func=mdp.ActionSmoothnessPenalty, weight=-0.0004)
    action_smoothness = RewTerm(func=mdp.ActionSmoothnessPenalty, weight=-0.0004) # 进一步惩罚曲线不平滑
    undesired_contacts = RewTerm( 
        func=mdp.undesired_contacts, # 接触约束惩罚
        weight=-0.8,
        # weight=-1.0,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces",
                body_names="(?!left_ankle_roll_link|right_ankle_roll_link).*",
            ),
            "threshold": 10.0,
        },
    )
    feet_distance = RewTerm(
        func=mdp.distance_aligned, # 脚部控制奖励，用于保持左右脚之间合理的距离
        weight=0.4,
        params={
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "min_dist": 0.14,  # 最小间距
            "max_dist": 0.34,  # 最大间距
            # The default RobotCup Mini pose has about 0.239 m between foot
            # frames; 0.40 m would encourage an unnecessarily wide stance.
            "desired_dist": 0.24,
            "std": math.sqrt(0.01),
            "command_name": "base_velocity",
            "vy_max": 0.8,
            "decay_power": 1.0,
        },
    )
    feet_air_time = RewTerm( # 空中时间奖励
        func=mdp.feet_air_time_positive_biped,
        weight=0.05,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            )
        },
    )
    feet_slide = RewTerm(  #脚滑动惩罚
        func=mdp.feet_slide_penalty,
        weight=-0.05, 
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
        },
    )
    feet_ang_slide_penalty = RewTerm( # 脚步角滑动惩罚
        func=mdp.feet_angle_slide,
        weight=-0.15, # 惩罚脚接触时发生不希望的旋转或角度滑动
        # weight=-0.10, 
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "command_name": "base_velocity",
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
        },
    )
    dof_torques_l2 = RewTerm(func=mdp.joint_torques_l2, weight=-4e-7) # 关节力矩惩罚
    dof_vel_l2 = RewTerm(func=mdp.joint_vel_l2, weight=-5e-5)       # 关节速度惩罚    
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-5e-7)      # 关节加速度惩罚
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-0.2)   # 关节位置限位惩罚 
    dof_vel_limits = RewTerm(
        func=mdp.joint_vel_limits,  # 关节速度限位惩罚
        weight=-0.025,
        params={"soft_ratio": 0.92},
    )
    applied_torque_limits = RewTerm(func=mdp.applied_torque_limits, weight=-1e-2)    # 关节力矩限位惩罚
    dof_power_l1 = RewTerm(
        func=mdp.weighted_joint_power_l1,
        weight=-2.5e-7,
        params={"power_weight": ROBOTCUP_POWER_WEIGHTS},
    )
    joint_deviation_l1 = RewTerm(
        func=mdp.weighted_joint_deviation_l1,   # 关节偏离默认姿态惩罚
        # weight=-0.8,
        weight=-1.0,
        params={"deviation_weight": ROBOTCUP_DEVIATION_WEIGHTS},
    )
    knee_joint_orientation = RewTerm(     # 膝关节方向惩罚
        func=mdp.joint_orientation_l1,
        weight=-1.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*_knee_joint")},
    )
    foot_joint_orientation = RewTerm(   # 脚步关节对称性
        func=mdp.joint_orientation_l1_symmetric,
        weight=-0.1,
        params={
            "asset_cfg": SceneEntityCfg(
                "robot", joint_names=".*_ankle_(pitch|roll)_joint"
            )
        },
    )
    feet_flat_orientation = RewTerm(
        func=mdp.feet_flat_orientation,     # 脚步平整落地
        weight=-0.05,
        params={
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "asset_cfg": SceneEntityCfg(
                "robot", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
            "contact_force_threshold": 1.0,
        },
    )
    torques_smoothness_penalty = RewTerm(   # 力矩平滑
        func=mdp.torques_smoothness_penalty, weight=-1.5e-7
    )
    foot_contact_force = RewTerm(   # 脚部接触力惩罚
        func=mdp.contact_forces,
        weight=-0.002,
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "sensor_cfg": SceneEntityCfg(
                "contact_forces", body_names=ROBOTCUP_FOOT_BODIES, preserve_order=True
            ),
        },
    )


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    base_contact = DoneTerm(
        func=mdp.illegal_contact,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=["pelvis"]),
            "threshold": 1.0,
        },
    )
    bad_orientation = DoneTerm(
        func=mdp.bad_orientation, params={"limit_angle": math.radians(80.0)}
    )
    action_out_of_limits = DoneTerm(
        func=mdp.action_out_of_limits, params={"threshold": 100.0}
    )


@configclass
class CurriculumCfg:
    pass


@configclass
class RobotCupEnvCfg(ManagerBasedRLEnvCfg):
    """Common 13-DoF RobotCup locomotion environment."""

    scene: RobotCupSceneCfg = RobotCupSceneCfg(num_envs=4096, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventsCfg = EventsCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 20.0
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        if self.scene.contact_forces is not None:
            self.scene.contact_forces.update_period = self.sim.dt

