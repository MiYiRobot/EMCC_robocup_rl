"""Sub-module containing command generators for the velocity-based locomotion task."""

from __future__ import annotations

import torch
from typing import TYPE_CHECKING

from isaaclab.managers import CommandTerm  # CommandTerm 是 Isaac Lab 命令管理器中的一个命令项

if TYPE_CHECKING:  # 避免循环导入
    from isaaclab.envs import ManagerBasedEnv

    from .commands_cfg import UniformGaitCommandCfg


class GaitCommand(CommandTerm):
    """Command generator that generates gait frequency, phase offset, contact duration and swing height."""

    cfg: UniformGaitCommandCfg      #配置类
    """The configuration of the command generator."""

    # 初始化命令生成器，cfg：步态命令配置  env：当前环境
    def __init__(self, cfg: UniformGaitCommandCfg, env: ManagerBasedEnv):
        """Initialize the command generator.

        Args:
            cfg: The configuration of the command generator.
            env: The environment.
        """
        # initialize the base class
        super().__init__(cfg, env) # 初始化父类

        # create buffers to store the command
        # command format: [frequency, phase offset, contact duration, swing height]
        self.gait_command = torch.zeros(self.num_envs, 4, device=self.device)   # 创建步态命令
        # gait phase phi
        self.gait_indices = torch.zeros(self.num_envs, device=self.device)      # 创建步态相位

        self.stand_still_flag = torch.zeros(self.num_envs, device=self.device)  # 站立标志位
        # create metrics dictionary for logging
        self.metrics = {}   # 日志指标

    def __str__(self) -> str:   # 打印信息
        """Return a string representation of the command generator."""
        msg = "GaitCommand:\n"
        msg += f"\tCommand dimension: {tuple(self.command.shape[1:])}\n"
        msg += f"\tResampling time range: {self.cfg.resampling_time_range}\n"
        return msg

    @property
    def command(self) -> torch.Tensor:  #命令获取函数
        """The gait command. Shape is ``(num_envs, 4)``: frequency, offset, duration, swing height."""
        return self.gait_command

    def _update_metrics(self):  # 命令项指标更新函数
        """Update the metrics based on the current state.

        In this implementation, we don't track any specific metrics.
        """
        pass

    def _resample_command(self, env_ids):  # 重采样步态参数
        """Resample the gait command for specified environments."""
        # sample gait parameters
        r = torch.empty(len(env_ids), device=self.device)  #创建临时随机张量
        # -- frequency
        self.gait_command[env_ids, 0] = r.uniform_(*self.cfg.ranges.frequencies)  # 采样步频
        # -- phase offset
        self.gait_command[env_ids, 1] = r.uniform_(*self.cfg.ranges.offsets)       # 采样相位偏移
        # -- contact duration
        self.gait_command[env_ids, 2] = r.uniform_(*self.cfg.ranges.durations)     # 采样接触持续时间比例

        # -- swing height
        self.gait_command[env_ids, 3] = r.uniform_(*self.cfg.ranges.swing_height)  # 采样摆脚高度

    def _update_command(self):   # 每个环境更新相位
        """Update the command. No additional processing needed in this implementation."""

        self.stand_still_flag = self._env.command_manager.get_term("base_velocity").is_standing_env # type: ignore  判断当前环境是否处于站立状态

        # for standing env, set the gait index to the 0 (or phi_stance)
        standing_env_ids = self.stand_still_flag.nonzero(as_tuple=False).flatten()  # 获取站立环境的索引
        self.gait_indices[standing_env_ids] = 0   # 站立时固定相位

        # for walking env, update the gait index
        self.gait_indices = torch.remainder(
            self.gait_indices + self._env.step_dt * self.gait_command[:, 0] * ~self.stand_still_flag, 1.0) # 行走时推进相位

    # 调试可视化接口
    def _set_debug_vis_impl(self, debug_vis: bool):
        """Set debug visualization into visualization objects.

        In this implementation, we don't provide any debug visualization.
        """
        pass

    def _debug_vis_callback(self, event):
        """Callback for debug visualization.

        In this implementation, we don't provide any debug visualization.
        """
        pass
