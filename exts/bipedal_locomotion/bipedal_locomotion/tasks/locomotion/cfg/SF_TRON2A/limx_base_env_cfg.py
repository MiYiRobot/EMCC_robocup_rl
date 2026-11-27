import math
from dataclasses import MISSING

from isaaclab.assets import ArticulationCfg, AssetBaseCfg # ArticulationCfg为机器人等多关节系统配置，AssetBaseCfg为普通场景配置
from isaaclab.envs import ManagerBasedRLEnvCfg # 强化学习环境的总配置基类
from isaaclab.managers import CurriculumTermCfg as CurrTerm  # 课程学习
from isaaclab.managers import EventTermCfg as EventTerm # 事件项
from isaaclab.managers import ObservationGroupCfg as ObsGroup # 观测组
from isaaclab.managers import ObservationTermCfg as ObsTerm # 观测项
from isaaclab.managers import RewardTermCfg as RewTerm  # 奖励项
from isaaclab.managers import SceneEntityCfg    # 场景
from isaaclab.managers import TerminationTermCfg as DoneTerm    # 终止项
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg, RayCasterCfg, patterns
from isaaclab.sim import DomeLightCfg, MdlFileCfg, RigidBodyMaterialCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR, ISAACLAB_NUCLEUS_DIR
from isaaclab.utils.noise import UniformNoiseCfg as Unoise

from bipedal_locomotion.tasks.locomotion import mdp

##################
# Scene Definition
##################


@configclass  # Isaac Lab 配置类装饰器，它使这些类可以作为结构化配置使用，并支持默认值、嵌套配置、配置继承、__pose_init__()后处理
class SF_TRON2A_SceneCfg(InteractiveSceneCfg):  #机器人的基础信息（地形、光照、传感器等）
    """Configuration for the SF_TRON2A scene"""

    # terrain
    terrain = TerrainImporterCfg( #地形配置
        prim_path="/World/ground", # 地面在USD场景中的路径
        terrain_type="plane",   # 地形类型为平面
        terrain_generator=None, # 不使用地形生成器
        max_init_terrain_level=0,   # 最大地形初始等级为0
        collision_group=-1, # 地形碰撞组设置
        physics_material=RigidBodyMaterialCfg(  # 地面物理材质
            friction_combine_mode="multiply", #机器人材质与地面接触时，双方属性按照乘法组合
            restitution_combine_mode="multiply",
            static_friction=1.0,    # 静摩擦
            dynamic_friction=1.0,   # 动摩擦
            restitution=1.0,    # 恢复系数
        ),
        visual_material=MdlFileCfg( # 地面视觉材质，只影响视觉显示，不直接影响物理
            mdl_path=f"{ISAACLAB_NUCLEUS_DIR}/Materials/TilesMarbleSpiderWhiteBrickBondHoned/"
            + "TilesMarbleSpiderWhiteBrickBondHoned.mdl", # 路径
            project_uvw=True,   # 使用UV投影
            texture_scale=(0.25, 0.25), # 纹理缩放
        ),
        debug_vis=False, #不显示地形调试可视化
    )

    # sky light
    light = AssetBaseCfg( # 光照配置
        prim_path="/World/skyLight",
        spawn=DomeLightCfg(
            intensity=750.0,
            color=(0.9, 0.9, 0.9),
            texture_file=f"{ISAAC_NUCLEUS_DIR}/Materials/Textures/Skies/PolyHaven/kloofendal_43d_clear_puresky_4k.hdr",
        ),
    )

    # bipedal robot
    robot: ArticulationCfg = MISSING  # 机器人占位符

    # height sensors
    height_scanner: RayCasterCfg = MISSING # 高度扫描器占位符

    # contact sensors
    contact_forces = ContactSensorCfg( # 接触传感器
        prim_path="{ENV_REGEX_NS}/Robot/.*", #  匹配每个环境下 RoBot 下面的所有刚体
        history_length=4, # 保留最近4帧接触数据
        track_air_time=True,    # 跟踪刚体处于空中的时间，常用于脚步奖励
        update_period=0.0, # 传感器每个物理步更新
    )


##############
# MDP settings
##############


@configclass
class CommandsCfg:          # 指令配置
    """Command terms for the MDP"""

    # 步态命令
    gait_command = mdp.UniformGaitCommandCfg(
        resampling_time_range=(10.0, 10.0), # 每隔10s重采样一次步态参数
        debug_vis=False,
        ranges=mdp.UniformGaitCommandCfg.Ranges(
            frequencies=(0.8, 1.0),  # Gait frequency range [Hz]
            offsets=(0.5, 0.5),  # Phase offset range [0-1]
            durations=(0.5, 0.5),  # Contact duration range [0-1]
            swing_height=(0.10, 0.20), # 摆脚高度
        ),
    )

    # 基座速度命令
    base_velocity = mdp.UniformVelocityCommandCfg(
        asset_name="robot",
        heading_command=True,  # 除了线速度和角速度，还生成朝向速度
        heading_control_stiffness=1.0,  # P
        rel_standing_envs=0.10, # 被设置为站立环境的概率
        rel_heading_envs=1.0,   # 使用heading命令的环境概率
        debug_vis=True, 
        resampling_time_range=(10.0, 10.0), # 速度变化时间范围
        ranges=mdp.UniformVelocityCommandCfg.Ranges(    # 速度范围
            lin_vel_x=(-1.0, 1.0),
            lin_vel_y=(-0.8, 0.8),
            ang_vel_z=(-1.0, 1.0),
            heading=(-math.pi, math.pi),
        ),
    )

# 关节顺序
joint_order_name = [
    "proximal_pitch_L_Joint",
    "proximal_roll_L_Joint",
    "proximal_yaw_L_Joint",
    "knee_L_Joint",
    "ankle_pitch_L_Joint",
    "proximal_pitch_R_Joint",
    "proximal_roll_R_Joint",
    "proximal_yaw_R_Joint",
    "knee_R_Joint",
    "ankle_pitch_R_Joint",
]


@configclass
class ActionsCfg:       # 动作配置
    """Action specifications for the MDP"""

    joint_pos = mdp.JointPositionActionCfg(  # 位置控制
        asset_name="robot",
        joint_names=joint_order_name,
        scale=0.25,  # 动作缩放比例
        use_default_offset=True, # 以默认关节位置为动作中心
        preserve_order=True, # 按照 joint_order_name 的顺序排列动作
    )


@configclass
class ObservarionsCfg:      # 观测配置
    """Observation specifications for the MDP"""

    @configclass
    class PolicyCfg(ObsGroup): # 策略实际能看到的观测，通常用于actor网络
        """Observation for policy group"""

        # robot base measurements
        base_ang_vel = ObsTerm( # 基座角速度
            func=mdp.base_ang_vel,
            noise=Unoise(n_min=-0.2, n_max=0.2),
            scale=0.25,
        )
        proj_gravity = ObsTerm( # 重力投影
            func=mdp.projected_gravity,
            noise=Unoise(n_min=-0.05, n_max=0.05),
            scale=1.0,
        )

        # robot joint measurements
        joint_pos = ObsTerm( # 相对关节位置
            func=mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            noise=Unoise(n_min=-0.01, n_max=0.01),
            scale=1.0,
        )
        joint_vel = ObsTerm(    # 相对关节速度
            func=mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            noise=Unoise(n_min=-1.5, n_max=1.5),
            scale=0.05,
        )

        # last action
        last_action = ObsTerm(func=mdp.last_action) # 上一次动作

        # gaits
        gait_phase = ObsTerm(func=mdp.get_gait_phase) #步态相位
        gait_command = ObsTerm(func=mdp.get_gait_command, params={"command_name": "gait_command"}) # 步态命令

        def __post_init__(self):
            self.enable_corruption = True   # 启动观测扰动
            self.concatenate_terms = True   # 把多个观测项拼接成一个向量，输入策略网络

    @configclass
    class HistoryObsCfg(ObsGroup):  # 历史观测
        """Observation for policy group"""

        # robot base measurements
        base_ang_vel = ObsTerm(
            func=mdp.base_ang_vel,
            noise=Unoise(n_min=-0.2, n_max=0.2),
            scale=0.25,
        )
        proj_gravity = ObsTerm(
            func=mdp.projected_gravity,
            noise=Unoise(n_min=-0.05, n_max=0.05),
            scale=1.0,
        )

        # robot joint measurements
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            noise=Unoise(n_min=-0.01, n_max=0.01),
            scale=1.0,
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            noise=Unoise(n_min=-1.5, n_max=1.5),
            scale=0.05,
        )

        # last action
        last_action = ObsTerm(func=mdp.last_action)

        # gaits
        gait_phase = ObsTerm(func=mdp.get_gait_phase)
        gait_command = ObsTerm(func=mdp.get_gait_command, params={"command_name": "gait_command"})

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True
            self.history_length = 10 # 历史观测长度
            self.flatten_history_dim = False    # 不把历史维度全部压平

    @configclass
    class CriticCfg(ObsGroup):  # Critic观测
        """Observation for critic group"""

        # robot base measurements
        base_lin_vel = ObsTerm(     # 基座线速度
            func=mdp.base_lin_vel,
            scale=1.0,
        )
        base_ang_vel = ObsTerm(     # 基座角速度
            func=mdp.base_ang_vel,
            scale=0.25,
        )
        proj_gravity = ObsTerm(     # 重力投影
            func=mdp.projected_gravity,
            scale=1.0,
        )

        # robot joint measurements
        joint_pos = ObsTerm(    # 关节位置
            func=mdp.joint_pos_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            scale=1.0,
        )
        joint_vel = ObsTerm(    # 关节速度 
            func=mdp.joint_vel_rel,
            params={"asset_cfg": SceneEntityCfg("robot", joint_names=joint_order_name, preserve_order=True)},
            scale=0.05,
        )

        # last action
        last_action = ObsTerm(func=mdp.last_action)

        gait_phase = ObsTerm(func=mdp.get_gait_phase)
        gait_command = ObsTerm(func=mdp.get_gait_command, params={"command_name": "gait_command"})

        # heights scan
        height_scan = ObsTerm( # 高度扫描
            func=mdp.height_scan,
            params={"sensor_cfg": SceneEntityCfg("height_scanner"), "offset": 0.8}, # 加了偏置
            clip=(-1.0, 1.0),
            scale=5.0,
        )

        # Privileged observation
        robot_joint_torque = ObsTerm(func=mdp.robot_joint_torque, scale=0.05) # 关节力矩
        robot_joint_acc = ObsTerm(func=mdp.robot_joint_acc, scale=0.0025)   # 关节加速度
        feet_lin_vel = ObsTerm( # 脚步速度
            func=mdp.feet_lin_vel,
            params={"asset_cfg": SceneEntityCfg("robot", body_names="ankle_pitch_.*")},
        )
        robot_mass = ObsTerm(func=mdp.robot_mass)   # 机器人质量
        feet_contact_force = ObsTerm(   # 脚部接触力
            func=mdp.robot_contact_force,
            params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_.*")},
            scale=0.01,
        )

        def __post_init__(self):
            self.enable_corruption = False  # 不适用观测扰动
            self.concatenate_terms = True   # 观测项拼接成向量

    @configclass
    class CommandsObsCfg(ObsGroup): # 命令观测组
        velocity_commands = ObsTerm(func=mdp.generated_commands, params={"command_name": "base_velocity"})

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()
    commands: CommandsObsCfg = CommandsObsCfg()
    obsHistory: HistoryObsCfg = HistoryObsCfg()


@configclass
class EventsCfg:        # 配置启动、重置、和间隔时间等事件
    """Configuration for events"""

    # startup
    prepare_quantity_for_tron1_piper = EventTerm( # 启动时设置脚半径
        func=mdp.prepare_quantity_for_tron,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "foot_radius": 0.074,
        },
    )
    add_base_mass = EventTerm( # 基座质量随机化
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base_Link"),
            "mass_distribution_params": (-5.0, 5.0),
            "operation": "add",
        },
    )
    add_link_mass = EventTerm( # 其他连杆质量缩放
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*_[LR]_Link"),
            "mass_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )
    randomize_rigid_body_mass_inertia = EventTerm( #质量和惯量域随机化
        func=mdp.randomize_rigid_body_mass_inertia,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*_[LR]_Link"]),
            "mass_inertia_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )
    robot_physics_material = EventTerm( # 摩擦和恢复系数随机化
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
    randomize_actuator_gains = EventTerm(   # 执行器增益随机化
        func=mdp.randomize_actuator_gains,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "stiffness_distribution_params": (0.8, 1.2),
            "damping_distribution_params": (0.8, 1.2),
            "operation": "scale",
        },
    )
    robot_center_of_mass = EventTerm(   # 质心随机化
        func=mdp.randomize_rigid_body_coms,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "com_distribution_params": ((-0.05, 0.05), (-0.05, 0.05), (-0.05, 0.05)),
            "operation": "add",
            "distribution": "uniform",
        },
    )

    # reset
    reset_robot_base = EventTerm( # 重置基座状态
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

    reset_robot_joints = EventTerm( # 重置关节状态
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "position_range": (-0.5, 0.5),
            "velocity_range": (-0.0, 0.0),
        },
    )


@configclass
class RewardsCfg:   #奖励
    """Reward terms for the MDP"""

    # Reward terms: ---Task
    track_lin_vel_x_exp = RewTerm( # x方向速度跟踪
        func=mdp.track_lin_vel_x_yaw_frame_exp,
        weight=1.0,
        params={"command_name": "base_velocity", "std": math.sqrt(0.30)},
    )
    track_lin_vel_y_exp = RewTerm( # y方向速度跟踪
        func=mdp.track_lin_vel_y_yaw_frame_exp,
        weight=1.0,
        params={"command_name": "base_velocity", "std": math.sqrt(0.30)},
    )
    track_ang_vel_z_exp = RewTerm(  # z轴角速度跟踪
        func=mdp.track_ang_vel_z_exp,
        weight=0.8,
        params={"command_name": "base_velocity", "std": math.sqrt(0.25)},
    ) 
    base_height_exp = RewTerm( # 基座高度
        func=mdp.base_height_exp,
        weight=0.6,
        params={"std": math.sqrt(0.005)},
    )
    keep_balance = RewTerm(func=mdp.stay_alive, weight=1.0) # 存活奖励，只要环境没有结束，就给正奖励

    # Reward terms: ---Gait
    gait_reward = RewTerm( # 步态奖励
        func=mdp.GaitReward,
        weight=0.5,
        params={
            "tracking_contacts_shaped_force": 1.0, # 接触力匹配权重
            "tracking_contacts_shaped_vel": 1.0,    # 脚步速度匹配权重
            "tracking_contacts_shaped_height": -0.0,    # 脚步高度匹配权重
            "gait_force_sigma": 25.0,   # 误差项尺度参数
            "gait_vel_sigma": 0.25,
            "gait_height_sigma": 0.005,
            "touch_down_vel": 0.0,  # 脚落地时的目标速度
            "kappa_gait_probs": 0.05,   # 接触概率平滑参数
            "command_name": "gait_command", # 从 gait_command中读取步态参数
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_.*"), # 接触传感器只关注脚步刚体
            "asset_cfg": SceneEntityCfg("robot", body_names="ankle_pitch_.*"),  # 机器人状态只关注脚步刚体
            "use_reference_motion": True,   # 使用参数运动轨迹辅助步态奖励
        },
    )

    # Reward terms: ---Base regulation
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.15)   # 基座稳定性奖励，负值为惩罚基座绕xy轴摆动
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-0.5)  #  惩罚基座上下窜动
    body_lin_acc = RewTerm(
        func=mdp.body_lin_acc_l2,
        weight=-0.002,  # 惩罚基座线性加速度，减少震动和冲击
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base_Link"),
        },
    )
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-1.0) # 惩罚身体倾斜，鼓励平稳姿态

    # Reward terms: ---Action regulation
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01)  # same  惩罚相邻时间步动作变化太大
    action_smoothness = RewTerm(func=mdp.ActionSmoothnessPenalty, weight=-0.0004) # 进一步惩罚曲线不平滑

    # Reward terms: ---Contact regulation
    undesired_contacts = RewTerm(   # 接触约束惩罚
        func=mdp.undesired_contacts,
        weight=-1.0,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="(?!ankle_pitch_).*"), "threshold": 10.0},  # 超过10N的接触力后开始产生惩罚
    )

    # Reward terms: ---Body control
    feet_distance = RewTerm(  # 脚部控制奖励，用于保持左右脚之间合理的距离
        func=mdp.distance_aligned,
        weight=0.4,   
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="ankle_pitch_.*"),
            "min_dist": 0.20,   # 最小间距
            "max_dist": 0.60,   # 最大间距
            "desired_dist": 0.40,  # 目标脚间距
            "std": math.sqrt(0.01),
            "command_name": "base_velocity",
            "vy_max": 0.8,
            "decay_power": 1.0,
        },
    )
    feet_air_time = RewTerm(  # 空中时间奖励
        func=mdp.feet_air_time_positive_biped,
        weight=0.05,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_.*"),
        },
    )
    feet_slide = RewTerm(
        func=mdp.feet_slide_penalty,
        weight=-0.05,   #脚滑动惩罚
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_.*"),
            "asset_cfg": SceneEntityCfg("robot", body_names="ankle_pitch_.*"),
        },
    )
    feet_ang_slide_penalty = RewTerm( # 脚步角滑动惩罚
        func=mdp.feet_angle_slide,
        weight=-0.10, # 惩罚脚接触时发生不希望的旋转或角度滑动
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_.*"),
            "command_name": "base_velocity",
            "asset_cfg": SceneEntityCfg("robot", body_names="ankle_pitch_.*"),
        },
    )

    # Reward terms: ---Joint regulation
    dof_torques_l2 = RewTerm(func=mdp.joint_torques_l2, weight=-4e-7) # 关节力矩惩罚
    dof_vel_l2 = RewTerm(func=mdp.joint_vel_l2, weight=-5e-5)         # 关节速度惩罚
    dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-5e-7)         # 关节加速度惩罚
    dof_pos_limits = RewTerm(
        func=mdp.joint_pos_limits,
        weight=-0.2,    # 关节位置限位惩罚
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*")},
    )
    dof_vel_limits = RewTerm(
        func=mdp.joint_vel_limits,
        weight=-0.025,  # 关节速度限位惩罚
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*"), "soft_ratio": 0.92},
    )
    applied_torque_limits = RewTerm(
        func=mdp.applied_torque_limits,     # 关节力矩限位惩罚
        weight=-1e-2,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*"),},
    )
    dof_power_l1 = RewTerm(
        func=mdp.weighted_joint_power_l1,   # 加权关节功率惩罚
        weight=-2.5e-7,
        params={
            "power_weight": {
                "proximal_pitch_L_Joint": 0.01,
                "proximal_roll_L_Joint": 0.1,
                "proximal_yaw_L_Joint": 0.1,
                "knee_L_Joint": 0.01,
                "ankle_pitch_L_Joint": 0.1,
                "proximal_pitch_R_Joint": 0.01,
                "proximal_roll_R_Joint": 0.1,
                "proximal_yaw_R_Joint": 0.1,
                "knee_R_Joint": 0.01,
                "ankle_pitch_R_Joint": 0.1,
            }
        },
    )
    joint_deviation_l1 = RewTerm(
        func=mdp.weighted_joint_deviation_l1,   # 关节偏离默认姿态惩罚
        weight=-1.0,
        params={
            "deviation_weight": {
                "proximal_pitch_L_Joint": 0.005,
                "proximal_roll_L_Joint": 0.005,
                "proximal_yaw_L_Joint": 0.005,
                "knee_L_Joint": 0.005,
                "ankle_pitch_L_Joint": 0.005,
                "proximal_pitch_R_Joint": 0.005,
                "proximal_roll_R_Joint": 0.005,
                "proximal_yaw_R_Joint": 0.005,
                "knee_R_Joint": 0.005,
                "ankle_pitch_R_Joint": 0.005,
            }
        },
    )
    knee_joint_orientation = RewTerm(    # 膝关节方向惩罚
        func=mdp.joint_orientation_l1,
        weight=-1.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["knee_.*"])},
    )
    foot_joint_orientation = RewTerm(   # 脚步关节对称性
        func=mdp.joint_orientation_l1_symmetric,
        weight=-0.1,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["ankle_pitch.*"])},
    )
    orientation_exp_knee = RewTerm( # 膝部朝向，鼓励膝部刚体yaw朝向逼向π
        func=mdp.body_orientation_yaw_exp,
        weight=0.1,
        params={"asset_cfg": SceneEntityCfg("robot", body_names="knee_.*"), "target_yaw": math.pi},
    )
    torques_smoothness_penalty = RewTerm(func=mdp.torques_smoothness_penalty, weight=-1.5e-7)   # 力矩平滑
    foot_contact_force = RewTerm(   # 脚部接触力惩罚
        func=mdp.contact_forces,
        weight=-0.002,
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names="ankle_pitch_[RL]_Link"),
        },
    )


@configclass
class TerminationsCfg:  # 终止条件配置
    """Termination terms for the MDP"""

    time_out = DoneTerm(func=mdp.time_out, time_out=True) # 时间超时
    base_contact = DoneTerm(    # 基座接触
        func=mdp.illegal_contact,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=["base_Link"]), "threshold": 1.0},
    )
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={"limit_angle": math.radians(80.0)})    # 姿态过度倾斜
    action_out_of_limits = DoneTerm(    # 动作越界
        func=mdp.action_out_of_limits,
        params={
            "threshold": 100.0,
        },
    )


@configclass
class CurriculumCfg:        # 课程配置
    """Curriculum terms for the MDP"""

    pass


########################
# Environment definition
########################


@configclass
class SF_TRON2A_EnvCfg(ManagerBasedRLEnvCfg): # 总环境配置
    """Configuration for the SF_TRON2A environment"""

    # Scene settings
    scene: SF_TRON2A_SceneCfg = SF_TRON2A_SceneCfg(num_envs=4096, env_spacing=2.5)  # 场景配置
    # Basic settings
    observations: ObservarionsCfg = ObservarionsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    # MDP settings
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventsCfg = EventsCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):   # 仿真设置
        """Post initialization"""
        self.decimation = 4  # 物理仿真运行多少步后，策略才更新一次
        self.episode_length_s = 20.0  # 每个episode最大时长
        # simulation settings
        self.sim.dt = 0.005 # 物理时间周期
        self.sim.render_interval = self.decimation  # 渲染频率
        self.sim.physics_material = self.scene.terrain.physics_material # 仿真材质同步
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15 # 设置 GPU PhysX 可处理的最大刚体接触 patch 数量

        # update sensor update periods
        if self.scene.height_scanner is not None:
            self.scene.height_scanner.update_period = self.decimation * self.sim.dt   # 高度传感器更新频率
        if self.scene.contact_forces is not None:
            self.scene.contact_forces.update_period = self.sim.dt       # 接触传感器更新频率
