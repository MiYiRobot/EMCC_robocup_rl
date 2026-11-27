import gymnasium as gym

from bipedal_locomotion.tasks.locomotion.agents.limx_rsl_rl_ppo_cfg import (
    SF_TRON2AFlatPPORunnerCfg, WF_TRON2AFlatPPORunnerCfg,
)

from . import limx_solefoot_tron2a_env_cfg, limx_wheelfoot_tron2a_env_cfg

##
# Create PPO runners for RSL-RL
##

limx_sf_tron2a_blind_flat_runner_cfg = SF_TRON2AFlatPPORunnerCfg()  #强化学习算法配置类，包含了PPO算法的超参数设置

limx_wf_tron2a_blind_flat_runner_cfg = WF_TRON2AFlatPPORunnerCfg()


##
# Register Gym environments
##


######################################
# SF_TRON2A Blind Flat Environment
######################################
gym.register(               #训练任务注册
    id="Isaac-Limx-SF-TRON2A-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",   #环境类
    disable_env_checker=True,   #禁用环境检查
    kwargs={
        "env_cfg_entry_point": limx_solefoot_tron2a_env_cfg.SF_TRON2A_BlindFlatEnvCfg,  #环境配置类
        "rsl_rl_cfg_entry_point": limx_sf_tron2a_blind_flat_runner_cfg, #强化学习算法配置类
    },
)

gym.register(           #推理任务注册，Bilnd表示不依赖视觉，Flat表示平地，Play是一套专门的环境配置
    id="Isaac-Limx-SF-TRON2A-Blind-Flat-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": limx_solefoot_tron2a_env_cfg.SF_TRON2A_BlindFlatEnvCfg_PLAY,
        "rsl_rl_cfg_entry_point": limx_sf_tron2a_blind_flat_runner_cfg,
    },
)


######################################
# WF_TRON2A Blind Flat Environment
######################################
gym.register(
    id="Isaac-Limx-WF-TRON2A-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": limx_wheelfoot_tron2a_env_cfg.WF_TRON2A_BlindFlatEnvCfg,
        "rsl_rl_cfg_entry_point": limx_wf_tron2a_blind_flat_runner_cfg,
    },
)

gym.register(
    id="Isaac-Limx-WF-TRON2A-Blind-Flat-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": limx_wheelfoot_tron2a_env_cfg.WF_TRON2A_BlindFlatEnvCfg_PLAY,
        "rsl_rl_cfg_entry_point": limx_wf_tron2a_blind_flat_runner_cfg,
    },
)

gym.register(
    id="Isaac-Limx-DASF-TRON2A-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_dasf_tron2a_env_cfg:DASF_TRON2A_BlindFlatEnvCfg"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "dasf_rsl_rl_ppo_cfg:DASF_TRON2AFlatPPORunnerCfg"
        ),
    },
)

gym.register(
    id="Isaac-Limx-DASF-TRON2A-Blind-Flat-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_dasf_tron2a_env_cfg:DASF_TRON2A_BlindFlatEnvCfg_PLAY"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "dasf_rsl_rl_ppo_cfg:DASF_TRON2AFlatPPORunnerCfg"
        ),
    },
)


######################################
# RobotCup Mini Blind Flat Environment
######################################
gym.register(
    id="Isaac-RobotCupMini-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_robotcup_env_cfg:RobotCupMiniBlindFlatEnvCfg"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "robotcup_rsl_rl_ppo_cfg:RobotCupMiniFlatPPORunnerCfg"
        ),
    },
)

gym.register(
    id="Isaac-RobotCupMini-Blind-Flat-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_robotcup_env_cfg:RobotCupMiniBlindFlatEnvCfg_PLAY"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "robotcup_rsl_rl_ppo_cfg:RobotCupMiniFlatPPORunnerCfg"
        ),
    },
)


######################################
# RobotCup Full Blind Flat Environment
######################################
gym.register(
    id="Isaac-RobotCupFull-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_robotcup_env_cfg:RobotCupFullBlindFlatEnvCfg"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "robotcup_rsl_rl_ppo_cfg:RobotCupFullFlatPPORunnerCfg"
        ),
    },
)

gym.register(
    id="Isaac-RobotCupFull-Blind-Flat-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.robots."
            "limx_robotcup_env_cfg:RobotCupFullBlindFlatEnvCfg_PLAY"
        ),
        "rsl_rl_cfg_entry_point": (
            "bipedal_locomotion.tasks.locomotion.agents."
            "robotcup_rsl_rl_ppo_cfg:RobotCupFullFlatPPORunnerCfg"
        ),
    },
)
