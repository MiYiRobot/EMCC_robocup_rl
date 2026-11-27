from isaaclab.utils import configclass  #  Isaac Lab 提供的配置类装饰器

from bipedal_locomotion.assets.config.solefoot_tron2a_cfg import SOLEFOOT_TRON2A_CFG   # 导入机器人模型配置类
from bipedal_locomotion.tasks.locomotion.cfg.SF_TRON2A.limx_base_env_cfg import SF_TRON2A_EnvCfg  # 导入底层通用环境配置（代码主要部分在里面）


######################
# SF_TRON2A Base Environment
######################


@configclass
class SF_TRON2A_BaseEnvCfg(SF_TRON2A_EnvCfg):
    def __post_init__(self):
        super().__post_init__()   # 先保留父类已经完成的初始化，再追加当前类的修改 

        self.scene.robot = SOLEFOOT_TRON2A_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")  # 指定场景中的机器人，{ENV_REGEX_NS}是Isaac Lab的环境命名空间占位符，最终生成类似/World/envs/env_0/Robot（/World/envs/env_1/Robot）等并行环境的机器人实例

        self.events.add_base_mass.params["asset_cfg"].body_names = "base_Link"  #修改基座质量随机化
        self.events.add_base_mass.params["mass_distribution_params"] = (-1.0, 2.0)  #修改基座质量随机化范围

        self.terminations.base_contact.params["sensor_cfg"].body_names = ["base_Link"]  #配置基座碰撞终止，如果bask_link与其他物体发生接触，则终止当前回合

        # update viewport camera
        self.viewer.origin_type = "env"  # 设置视角原点，观察窗口的视角原点以当前环境为参考


@configclass
class SF_TRON2A_BaseEnvCfg_PLAY(SF_TRON2A_BaseEnvCfg):  # 继承上一个类，修改为更适合人工观察和策略评估的配置
    def __post_init__(self):
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 32   # 减少并行环境数量

        # disable randomization for play
        self.observations.policy.enable_corruption = False   # 关闭策略观测噪声
        # remove random pushing event
        self.events.push_robot = None  # 关闭随机推力
        # remove random base mass addition event    
        self.events.add_base_mass = None    # 关闭基座随机化


############################
# SF_TRON2A Blind Flat Environment
############################


@configclass
class SF_TRON2A_BlindFlatEnvCfg(SF_TRON2A_BaseEnvCfg):   # 继承第一个类，修改为盲走平地的配置
    def __post_init__(self):
        super().__post_init__()

        self.scene.height_scanner = None        # 删除高度扫描器
        self.observations.critic.height_scan = None # 删除critic高度观测
        self.curriculum.terrain_levels = None   #关闭地形等级课程


@configclass
class SF_TRON2A_BlindFlatEnvCfg_PLAY(SF_TRON2A_BaseEnvCfg_PLAY):  # 最终的Play配置，继承第二个类，修改为盲走平地的配置
    def __post_init__(self):
        super().__post_init__()

        self.scene.height_scanner = None
        self.observations.critic.height_scan = None
        self.curriculum.terrain_levels = None
