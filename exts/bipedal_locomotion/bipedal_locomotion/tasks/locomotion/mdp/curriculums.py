from __future__ import annotations

import torch
from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.managers import SceneEntityCfg

# 训练到一定步数之后，修改某个事件项的某个参数
def modify_event_parameter(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    term_name: str,
    param_name: str,
    value: Any | SceneEntityCfg,
    num_steps: int,
) -> torch.Tensor:
    """Curriculum that modifies a parameter of an event at a given number of steps.

    Args:
        env: The learning environment.
        env_ids: Not used since all environments are affected.
        term_name: The name of the event term.
        param_name: The name of the event term parameter.
        value: The new value for the event term parameter.
        num_steps: The number of steps after which the change should be applied.

    Returns:
        torch.Tensor: Whether the parameter has already been modified or not.
    """
    if env.common_step_counter > num_steps:
        # obtain term settings
        term_cfg = env.event_manager.get_term_cfg(term_name) # 获取事件配置
        # update term settings
        term_cfg.params[param_name] = value #修改参数
        env.event_manager.set_term_cfg(term_name, term_cfg) # 写回事件管理器
        return torch.ones(1)
    return torch.zeros(1)

# 训练到达指定步数后，禁用某个终止条件
def disable_termination(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    term_name: str,
    num_steps: int,
) -> torch.Tensor:
    """Curriculum that modifies the push velocity range at a given number of steps.

    Args:
        env: The learning environment.
        env_ids: Not used since all environments are affected.
        term_name: The name of the termination term.
        num_steps: The number of steps after which the change should be applied.

    Returns:
        torch.Tensor: Whether the parameter has already been modified or not.
    """
    env.command_manager.num_envs
    if env.common_step_counter > num_steps:
        # obtain term settings
        term_cfg = env.termination_manager.get_term_cfg(term_name) # 获取终止项配置
        # Remove term settings
        term_cfg.params = dict() # 清空参数
        term_cfg.func = lambda env: torch.zeros(env.num_envs, device=env.device, dtype=torch.bool) # 把终止函数替换为空函数
        env.termination_manager.set_term_cfg(term_name, term_cfg)   # 写回终止管理器
        return torch.ones(1)
    return torch.zeros(1)
