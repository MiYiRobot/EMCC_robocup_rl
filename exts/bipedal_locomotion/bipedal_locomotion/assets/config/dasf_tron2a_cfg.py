import math
import os

import isaaclab.sim as sim_utils
from isaaclab.assets.articulation import ArticulationCfg

from bipedal_locomotion.actuators import DelayedImplicitActuatorCfg

# 加载机器人模型的USD文件路径
current_dir = os.path.dirname(__file__)
usd_path = os.path.join(current_dir, "../usd/DASF_TRON2A/usd/robot.usd")


DASF_TRON2A_CFG = ArticulationCfg(  # 创建机器人全局配置对象
    spawn=sim_utils.UsdFileCfg(     # 将机器人从usd文件中加载出来
        usd_path=usd_path,
        rigid_props=sim_utils.RigidBodyPropertiesCfg( # 刚体属性配置
            rigid_body_enabled=True,    #启动刚体物理模拟
            disable_gravity=False,      #不关闭重力
            retain_accelerations=False, #不保留加速度
            linear_damping=0.0,     #线性阻尼设置为0
            angular_damping=0.0,    #角阻尼设置为0
            max_linear_velocity=10000.0,    #最大线速度
            max_angular_velocity=10000.0,   #最大角速度
            max_depenetration_velocity=5.0, #最大穿透速度
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg( #关节属性配置
            enabled_self_collisions=True,       #开启机器人自身碰撞检测
            solver_position_iteration_count=4,  #位置迭代次数设置为4
            solver_velocity_iteration_count=0,  #速度迭代次数设置为0，不额外进行速度求解迭代
        ),
        activate_contact_sensors=True,  #  激活接触传感器
    ),
    init_state=ArticulationCfg.InitialStateCfg( # 机器人初始状态配置
        # The zero pose reaches the floor at a base height of about 0.726 m.
        pos=(0.0, 0.0, 0.73), #初始基座位置
        joint_pos={ #初始关节位置
            # lower body -- DASF_TRON2A uses the URDF zero pose
            "proximal_pitch_[LR]_Joint": 0.0, # 髋关节俯仰
            "proximal_roll_[LR]_Joint": 0.0,  # 髋关节横滚
            "proximal_yaw_[LR]_Joint": 0.0,   # 髋关节偏航
            "knee_[LR]_Joint": 0.0,           # 膝关节
            "ankle_pitch_[LR]_Joint": 0.0,    # 踝关节俯仰
            # upper body -- user-provided walking pose
            "proximal_pitch_[LR]_U_Joint": 0.0,  # 上肢俯仰关节
            "proximal_roll_L_U_Joint": math.radians(165.0), # 用于构造上肢展开或者行走初始姿态
            "proximal_roll_R_U_Joint": math.radians(-165.0),
            "proximal_yaw_[LR]_U_Joint": 0.0,       #上肢偏航关节
            "elbow_[LR]_U_Joint": 0.0,              # 上肢肘关节
            "wrist_(yaw|pitch|roll)_[LR]_U_Joint": 0.0, # 上肢腕关节
            "head_(yaw|pitch)_Joint": 0.0,      #上肢头部关节
        },
        joint_vel={".*": 0.0},  #初始关节速度
    ),
    # The new +/-165 deg upper-roll defaults remain inside a 0.9-scaled
    # soft range and retain margin to the asymmetric URDF hard limits.
    # Keep the same soft-limit factor as the original SF task.
    soft_joint_pos_limit_factor=0.9,  # 软位置限制
    actuators={  #执行器配置：将机器人关节分成6组，每组使用一套执行器参数
        # Effort and velocity limits follow the DASF_TRON2A URDF. PD gains and
        # reflected inertias retain the corresponding SF_TRON2A motor model.
        "lower_heavy": DelayedImplicitActuatorCfg(   #负责下半身的大负载关节：左右髋俯仰、左右髋横滚、左右膝关节
            joint_names_expr=[  #[RL] 表示匹配 R 或 L，下面的关节名称中包含 [RL] 的部分会被替换为 R 或 L，表达式必须匹配到USD中的关节名称才能生效
                "proximal_pitch_[RL]_Joint",
                "proximal_roll_[RL]_Joint",
                "knee_[RL]_Joint",
            ],
            armature=0.161777558, #表示执行器反射到关节侧的等效转动惯量，单位：kg*m^2
            effort_limit=140.0,   #最大执行力矩，单位：N*m
            velocity_limit=12.57, #关节最大速度，单位：rad/s
            stiffness=159.67,     #PD控制器比例增益
            damping=10.16,        #PD控制器微分增益
            friction=0.0,         #执行器内部的摩擦模型参数
            min_delay=0,          #执行器延迟的最小值，这表示每次环境重置时，会为每个环境随机选择一个 0 到 4 的整数延迟步数
            max_delay=4,          #执行器延迟的最大值，单位：步数
        ),
        "lower_light": DelayedImplicitActuatorCfg(  # 左右髋偏航、左右踝俯仰
            joint_names_expr=[
                "proximal_yaw_[RL]_Joint",
                "ankle_pitch_[RL]_Joint",
            ],
            armature=0.053923687,
            effort_limit=60.0,
            velocity_limit=14.66,
            stiffness=53.22,
            damping=3.39,
            friction=0.0,
            min_delay=0,
            max_delay=4,
        ),
        "upper_pitch_roll": DelayedImplicitActuatorCfg( # 上肢根部俯仰和横滚
            joint_names_expr=[
                "proximal_pitch_[RL]_U_Joint",
                "proximal_roll_[RL]_U_Joint",
            ],
            armature=0.161777558,
            effort_limit=140.0,
            velocity_limit=12.57,
            stiffness=159.67,
            damping=10.16,
            friction=0.0,
            min_delay=0,
            max_delay=4,
        ),
        "upper_yaw": DelayedImplicitActuatorCfg(  # 上肢根部偏航关节
            joint_names_expr=["proximal_yaw_[RL]_U_Joint"],
            armature=0.053923687,
            effort_limit=60.0,
            velocity_limit=14.66,
            stiffness=53.22,
            damping=3.39,
            friction=0.0,
            min_delay=0,
            max_delay=4,
        ),
        "upper_elbow": DelayedImplicitActuatorCfg( # 左右肘关节
            joint_names_expr=["elbow_[RL]_U_Joint"],
            armature=0.053923687,
            effort_limit=60.0,
            velocity_limit=14.66,
            stiffness=53.22,
            damping=3.39,
            friction=0.0,
            min_delay=0,
            max_delay=4,
        ),
        "upper_wrist_head": DelayedImplicitActuatorCfg( # 左右手腕的 yaw、pitch、roll； 头部的 yaw、pitch
            joint_names_expr=[
                "wrist_(yaw|pitch|roll)_[RL]_U_Joint",
                "head_(yaw|pitch)_Joint",
            ],
            armature=0.053923687,
            effort_limit=20.0,
            velocity_limit=14.66,
            stiffness=53.22,
            damping=3.39,
            friction=0.0,
            min_delay=0,
            max_delay=4,
        ),
    },
)
