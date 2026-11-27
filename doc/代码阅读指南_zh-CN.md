# tron2_rl_lab 仓库框架与从零阅读指南

本文面向第一次阅读本仓库、刚接触机器人强化学习的读者，依据 2026-11-04 工作区中的代码梳理。主线选择 SF_TRON2A，再扩展到 WF 和 DASF。本文是静态代码阅读结果，没有启动 Isaac Sim 训练验证；外部框架的执行细节应结合本机安装的 Isaac Lab 版本核对。

## 1. 先理解这个项目在做什么

目标是训练一个神经网络：输入机器人当前状态、最近一段状态历史和期望速度，输出关节控制目标，让机器人在平地上按指令行走。

它由两大部分组成：

- **环境部分 `exts/bipedal_locomotion/`**：定义机器人、地面、传感器、输入、输出、奖励、重置和终止规则。
- **学习部分 `rsl_rl/`**：实现神经网络、PPO 算法、经验缓存以及反复采样和更新的训练循环。

`scripts/rsl_rl/train.py` 将这两部分连接起来；`scripts/rsl_rl/play.py` 加载训练结果进行推理并导出模型。

这里的训练物理引擎来自 **Isaac Sim / PhysX**，环境由 **Isaac Lab** 管理。`assets/.../xml/robot.xml` 是 MuJoCo 的模型入口，查看它可以帮助认识机器人，但不是本仓库训练脚本加载的模型入口。

### 1.1 先掌握的术语

| 名词 | 在本项目中的具体含义 |
|---|---|
| 环境 env | 一个机器人与地面的仿真、奖励和重置规则的组合。 |
| 向量化环境 | GPU 同时运行许多环境；每个环境有各自状态和动作，并非所有机器人执行同一个动作。 |
| task / 任务 ID | 一串注册名称，用于选择环境配置和训练配置。 |
| observation / 观测 | 神经网络读取的数据，例如角速度、关节角、重力方向。 |
| action / 动作 | 网络输出的数字；这里经缩放后主要作为关节位置目标，WF 的轮子使用速度目标。 |
| command / 指令 | 希望机器人完成的目标，如前进速度、横向速度、转向角速度。 |
| reward / 奖励 | 对一个时间步表现的评分，训练算法通过它学习。 |
| episode / 回合 | 从重置开始，到超时或跌倒等终止条件触发的一段轨迹。 |
| rollout / 采样段 | 更新网络之前收集的若干步数据，可以只覆盖回合的一部分。 |
| iteration / 迭代 | 采样一段数据，再更新网络一次；内部会进行多轮小批次梯度更新。 |
| Actor / 策略 | 产生动作的神经网络。 |
| Critic / 价值网络 | 预测未来回报，辅助 Actor 学习，部署时通常不需要。 |
| Encoder / 编码器 | 从 10 步观测历史估计机身三维线速度的 MLP。 |
| 特权观测 | 仿真里容易得到、真实机器人上难以直接得到的信息，主要提供给 Critic。 |
| 域随机化 | 改变质量、摩擦、执行器增益等，使策略适应仿真参数变化。 |
| curriculum / 课程 | 随训练进度改变任务难度，例如扩大速度范围。 |
| checkpoint | 训练状态文件；与导出的仅推理模型用途不同。 |

## 2. 总体架构：五层关系

```mermaid
flowchart TD
    A[命令行 train.py / play.py] --> B[任务注册 robots/__init__.py]
    B --> C[robots 中的具体 EnvCfg]
    B --> D[agents 中的 PPORunnerCfg]
    C --> E[cfg 中的场景与 MDP 配置]
    C --> F[assets/config 资产配置]
    F --> G[USD 机器人 + 执行器]
    E --> H[Isaac Lab ManagerBasedRLEnv]
    G --> H
    H --> I[Isaac Lab RslRlVecEnvWrapper]
    D --> J[本仓库 OnPolicyRunner]
    I --> J
    J --> K[Encoder + Actor/Critic + PPO + Storage]
    K --> L[checkpoint / 日志]
    L --> M[play.py 推理与导出]
```

这五层可以分别理解成：**入口 → 任务装配 → 仿真环境 → 学习算法 → 结果与导出**。

### 2.1 哪些代码在仓库里，哪些在外部

| 能力 | 实现位置 | 阅读时怎么处理 |
|---|---|---|
| 启动 Isaac Sim | 外部 `isaaclab.app.AppLauncher` | 先知道必须先启动，再导入依赖仿真的模块。 |
| 环境通用 `step()`、reset 和 managers 调度 | 外部 `isaaclab.envs.ManagerBasedRLEnv` | 本仓库没有自己的同名环境实现；需要深入时跳转到安装的 Isaac Lab。 |
| Scene、Action/Observation/Reward/Event 等管理器 | 外部 Isaac Lab | 本仓库主要提供配置和回调函数。 |
| 常用 MDP 函数 | 外部 Isaac Lab + 本地 `mdp/` | 遇到本地找不到的 `mdp.xxx`，检查 `mdp/__init__.py` 的导入。 |
| 将环境接到学习库 | 外部 `isaaclab_rl.rsl_rl.RslRlVecEnvWrapper` | `train.py` 和 `play.py` 直接使用它。 |
| PPO、网络、rollout、训练循环 | 本地 `rsl_rl/rsl_rl/` | 属于定制 fork，优先读本地实现。 |
| MuJoCo 仿真部署、实机通信 | 其他配套仓库 | 本仓库主要提供模型资产和策略导出。 |

## 3. 你当前打开的 robots/__init__.py 在干什么

路径：[`tasks/locomotion/robots/__init__.py`](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/__init__.py)。

它是**任务注册表**。以 SF 为例：

```python
gym.register(
    id="Isaac-Limx-SF-TRON2A-Blind-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={
        "env_cfg_entry_point": ...SF_TRON2A_BlindFlatEnvCfg,
        "rsl_rl_cfg_entry_point": ...,
    },
)
```

逐项理解：

| 字段 | 作用 |
|---|---|
| `id` | 与命令行 `--task` 对应。 |
| `entry_point` | 真正的环境类，三种机器人都使用 Isaac Lab 的通用管理器环境。 |
| `env_cfg_entry_point` | 决定机器人、场景、动作、观测、奖励等。 |
| `rsl_rl_cfg_entry_point` | 决定网络、PPO 超参数、编码器和采样步数。 |
| `disable_env_checker=True` | 关闭 Gym 通用环境检查器；不能理解成关闭仿真或训练约束。 |

共注册六个任务：

| 机器人 | 训练任务 | 推理任务 |
|---|---|---|
| SF | `Isaac-Limx-SF-TRON2A-Blind-Flat-v0` | `Isaac-Limx-SF-TRON2A-Blind-Flat-Play-v0` |
| WF | `Isaac-Limx-WF-TRON2A-Blind-Flat-v0` | `Isaac-Limx-WF-TRON2A-Blind-Flat-Play-v0` |
| DASF | `Isaac-Limx-DASF-TRON2A-Blind-Flat-v0` | `Isaac-Limx-DASF-TRON2A-Blind-Flat-Play-v0` |

名称里的 Blind 表示策略不依赖视觉/地形感知，Flat 表示平地。Play 是一套专门的环境配置；它本身不是“读取权重”的函数，读取权重的是 `play.py`。

SF/WF 的注册代码直接绑定环境类和已创建的 runner 配置对象；DASF 使用 `模块路径:类名` 字符串，由配置加载过程解析。字符串是延迟解析入口，不代表另一个训练程序。

导入的触发链也值得理解：

```text
import bipedal_locomotion（或导入它的子模块）
  → bipedal_locomotion/__init__.py
  → tasks/__init__.py 的 import_packages(...)
  → locomotion/__init__.py
  → robots/__init__.py
  → 执行 gym.register(...)
```

所以 `__init__.py` 不全是可跳过的空文件。这里几个初始化文件承担了实质性的注册工作。

## 4. 一条训练命令从启动到保存的全过程

在安装好 README 所要求的 Isaac Sim / Isaac Lab 环境后，入口是：

```bash
python scripts/rsl_rl/train.py \
  --task Isaac-Limx-SF-TRON2A-Blind-Flat-v0 \
  --num_envs 4096 \
  --headless
```

### 4.1 启动阶段：train.py 的顺序

1. 把仓库内 `rsl_rl/` 放到 `sys.path` 前面，优先使用本地定制学习库。
2. 创建命令行解析器，合并脚本参数、`cli_args.py` 参数和 `AppLauncher` 参数。
3. 用 `AppLauncher(args_cli)` 启动 Isaac Sim。不要随意把依赖仿真的导入移到启动之前。
4. 导入环境、wrapper、runner 和项目包，完成任务注册。
5. `parse_env_cfg(task_name=...)` 从注册表读取环境配置，并应用设备、环境数量覆盖。
6. `cli_args.parse_rsl_rl_cfg(...)` 读取该任务的训练配置，应用部分命令行覆盖。
7. 建立日志路径 `logs/rsl_rl/<experiment_name>/<时间戳>_<run_name>/`；没有 run_name 时省略后缀。
8. `gym.make(task, cfg=env_cfg)` 创建环境；外部 Isaac Lab 根据配置构建场景和管理器。
9. 按需加录像 wrapper，再套 `RslRlVecEnvWrapper` 对接学习库。
10. 创建本地 `OnPolicyRunner`，构建 Encoder、Actor/Critic、PPO 和 Storage。
11. 如果 `agent_cfg.resume` 为真，读取 checkpoint；再设置环境 seed。
12. 调用 `runner.learn(...)` 开始采样和更新。结束后关闭环境及仿真程序。

`train.py` 中 YAML/pickle 配置保存代码当前被注释，因此不要以为每次运行都会自动生成 `params/env.yaml` 等文件。

### 4.2 一个学习迭代具体做什么

对应 `rsl_rl/rsl_rl/runner/on_policy_runner.py` 的 `learn()`：

```text
读取 policy / obsHistory / critic / commands
for 每个学习迭代:
    重复 num_steps_per_env 次（默认 24）:
        encoder(history) → 估计速度
        actor([估计速度, policy观测, commands]) → 动作
        critic([critic观测, commands]) → 价值估计
        env.step(actions) → 下一观测、奖励、终止标记、附加信息
        PPO.process_env_step(...) → 写入 rollout storage
    根据末状态价值计算 returns 和 advantages
    PPO.update() → 更新 Actor/Critic，并监督训练 Encoder
    写日志，按间隔保存 checkpoint
```

默认 `4096 × 24 = 98304` 条环境转移构成一个采样段。每个环境采样 24 步并不等于完整跑完一个回合。

这里的“on-policy”表示用当前策略收集数据并更新，更新后清空这段 Storage；不是 DQN/SAC 那样长期积累并反复抽取历史经验的 replay buffer。

### 4.3 一次 env.step(actions) 的含义

下面是概念过程，具体 managers 调度顺序以本机 Isaac Lab `ManagerBasedRLEnv.step()` 为准：

```text
网络动作
 → Action Manager 拆分动作并进行缩放/默认位置偏移
 → 执行器处理目标和延迟
 → 在 decimation 个物理步中应用控制并推进 PhysX
 → 更新机器人状态和接触传感器
 → 计算终止与奖励
 → 重置结束的环境，处理课程、指令及事件
 → 形成新观测和历史观测
 → wrapper 返回学习库需要的接口
```

三种任务的基础配置均设置：

| 参数 | 当前值 | 含义 |
|---|---|---|
| `sim.dt` | `0.005 s` | 物理频率为 200 Hz。 |
| `decimation` | `4` | 一个策略动作跨 4 个物理步。 |
| 策略周期 | `0.005 × 4 = 0.02 s` | 策略频率为 50 Hz。 |
| `episode_length_s` | `20 s` | 不提前终止时，一个回合约 1000 个策略步。 |
| `num_steps_per_env` | `24` | 一次训练采样段覆盖每个环境 0.48 秒仿真时间。 |

XML 里的 MuJoCo `timestep` 属于另一套仿真配置，修改它不会改变这里的 Isaac Lab 训练周期。

## 5. 环境配置到底怎么组织

以 SF 为例，沿继承关系由下往上读：

```text
ManagerBasedRLEnvCfg（外部框架）
  ↑ SF_TRON2A_EnvCfg（cfg/SF_TRON2A/limx_base_env_cfg.py）
  ↑ SF_TRON2A_BaseEnvCfg（robots/limx_solefoot_tron2a_env_cfg.py）
  ↑ SF_TRON2A_BlindFlatEnvCfg（同文件，注册为训练任务）
```

- `cfg/.../limx_base_env_cfg.py` 定义任务各部分与通用设置。
- `robots/...env_cfg.py` 将具体资产放入 `scene.robot`，调整机型相关参数，再定义 Flat/Play 变体。
- `assets/config/...cfg.py` 定义 USD 路径、初始关节姿态、刚体属性和电机参数。
- `__post_init__()` 在配置初始化后修改字段。子类调用 `super().__post_init__()`，再覆盖父类设置；最终效果要读完继承链。

`@configclass` 是 Isaac Lab 的配置类机制；这些类虽然像声明式参数表，却决定运行时创建哪些对象、调用哪些函数。`MISSING` 表示该字段还需要后续装配，`None` 通常用于禁用某个可选项。

### 5.1 基础环境配置中的每一块

| 配置块 | 回答的问题 | 学习重要性 |
|---|---|---|
| `SceneCfg` | 有什么机器人、地面、灯光、传感器？ | A |
| `CommandsCfg` | 要机器人跟踪什么速度，什么时候换指令？ | A |
| `ActionsCfg` | 网络每一维控制哪个关节，是位置还是速度，如何缩放？ | A |
| `ObservationsCfg` | 网络看到什么，各项顺序、噪声、尺度、历史长度是什么？ | A |
| `EventsCfg` | 启动、重置和间隔事件如何改变环境？ | A |
| `RewardsCfg` | 什么行为加分或扣分，各项权重多大？ | A |
| `TerminationsCfg` | 什么时候判定跌倒、非法接触或超时？ | A |
| `CurriculumCfg` | 训练难度是否随时间变化？ | B；DASF 为 A |
| 最终 `...EnvCfg` | 将上述配置组合起来，设定频率、回合时长等。 | A |

下文重要性统一为：**A = 第一轮应理解；B = 第二轮深入；C = 按需查阅**。这是阅读优先级，不代表运行时是否必要；模型资产即使标记 C，仍可能是运行必需文件。

### 5.2 怎么读一个 reward term

SF 中有这样的配置：

```python
track_lin_vel_x_exp = RewTerm(
    func=mdp.track_lin_vel_x_yaw_frame_exp,
    weight=1.0,
    params={"command_name": "base_velocity", "std": math.sqrt(0.30)},
)
```

它声明：每次计算奖励时调用这个函数，传入目标指令名称与误差尺度，用权重将它加入总奖励。接着跳转到 `mdp/rewards.py` 看函数如何比较目标速度和实际速度。

阅读顺序建议是**配置里找启用的项 → 看权重与参数 → 跳入函数公式 → 回到训练日志看这一项**。函数定义存在，不代表当前任务一定使用它。Isaac Lab 的 reward manager 通常还按策略时间步对项进行时间积分，解释日志时要结合框架的 `compute(dt)`。

### 5.3 动作不等于直接输出电机力矩

SF 使用位置动作并启用默认姿态偏移，核心关系是：

```text
目标关节位置 = 默认关节位置 + 0.25 × 策略动作
```

执行器再通过隐式 PD 控制驱动关节。`stiffness`、`damping`、`effort_limit`、`velocity_limit` 和 delay 都在资产/执行器层配置。PD 可以概念性理解成 `Kp×位置误差 + Kd×速度误差`，实际隐式实现由物理引擎处理。

因此，修改网络动作尺度、初始关节位置和 PD 增益是三种不同的修改，不能互相替代。

## 6. 网络的数据流与训练信号

### 6.1 四组观测各自负责什么

| 字典键 | 内容与用途 | 谁读取 |
|---|---|---|
| `policy` | 当前本体观测：角速度、重力方向、关节状态、上一动作、步态信息等；通常带噪声。 | Actor 的部分输入。 |
| `obsHistory` | 最近 10 步 policy 类观测；runner 将历史维度展平。 | Encoder。 |
| `commands` | 目标机身速度指令，通常为前向、横向、偏航三维。 | 拼接到 Actor/Critic 输入。 |
| `critic` | 本体状态和特权信息，例如真实线速度、关节力矩/加速度、足部速度、接触力、质量。 | Critic，同时提供 Encoder 的监督标签。 |

当前注册的 BlindFlat 变体都关闭了 `scene.height_scanner` 和 `observations.critic.height_scan`。基础配置写着 height_scan，不代表这些任务最终会使用高度扫描。

```mermaid
flowchart LR
    H[10步观测历史] --> E[MLP Encoder]
    E --> V[3维线速度估计]
    V --> C[拼接]
    O[当前policy观测] --> C
    CMD[速度指令] --> C
    C --> A[Actor]
    A --> ACT[关节目标动作]
    P[critic特权观测 + 指令] --> Q[Critic]
    T[真实机身线速度] --> LOSS[Encoder均方误差]
    E --> LOSS
```

### 6.2 SF 的维度示例：可以拿来验证自己是否读懂

按当前 SF 配置和共享步态实现静态计算：

| `policy` 项 | 维度 |
|---|---:|
| 机身角速度 | 3 |
| 重力投影 | 3 |
| 相对默认姿态的关节位置 | 10 |
| 关节速度 | 10 |
| 上一动作 | 10 |
| 步态相位 sin/cos | 2 |
| 步态指令 frequency/offset/duration/swing_height | 4 |
| 合计 | **42** |

因此 SF 的历史展平输入是 `10 × 42 = 420`，Actor 输入是 `3 + 42 + 3 = 48`，输出是 10 维动作。这些是当前代码静态推导，运行时以 tensor shape 为准。

注意共享 `get_gait_command()` 和 `GaitCommand.command` 的部分注释仍写 3 维，但实际分配的 `gait_command` 是 **4 维**；阅读真实张量创建和返回代码比只看注释可靠。

DASF 的 policy 使用 20 个关节的位置、速度和上一动作，外加 3 维角速度、3 维重力投影、2 维 phase，静态合计为 68；Encoder 输入 680，Actor 输入 74、输出 20。DASF 不沿用 SF 的四维 gait_command 观测。

### 6.3 Encoder 到底学什么

`PPO.update()` 另外计算：

```python
extra_loss = (encode_batch[:, 0:3] - critic_obs_batch[:, 0:3]).pow(2).mean()
```

Critic 的前三维按配置是机身真实线速度，所以这是**历史观测 → 线速度估计**的监督学习，不是泛化意义上的任意隐藏状态压缩。

当前 agent cfg 使用 `output_detach=True`，Actor 使用的是 detach 后的估计值；Encoder 通过额外的监督优化器训练。不要把它理解成所有网络都只通过同一个 PPO 损失端到端更新。

### 6.4 三个最重要的学习文件

- `runner/on_policy_runner.py`：安排何时采样、更新、记录、保存。
- `algorithm/ppo.py`：实现动作采样、概率比率、clip 损失、价值损失、熵、KL 与 Encoder 监督更新。
- `storage/rollout_storage.py`：保存一段轨迹，计算 GAE/returns 并产生 mini-batch。

推荐先读 runner 的控制流，再看 PPO；不必一开始就逐行推导 PPO 数学。

## 7. 三种机器人怎么区分

| 项目 | SF | WF | DASF |
|---|---|---|---|
| 形态 | 双足，含踝 pitch | 双腿末端为轮子 | SF 双足 + 双臂 + 头部 |
| 策略动作数 | 10 | 10 | 20 |
| 动作类型 | 10 个位置目标 | 8 个腿部位置 + 2 个轮速 | 10 个腿部位置 + 10 个上肢位置 |
| 其他关节 | 无此处 DASF 的额外保持关节 | 轮子不要当位置关节理解 | 6 个腕/头关节通过 PD 保持默认位置 |
| 核心配置 | `cfg/SF_TRON2A/` | `cfg/WF_TRON2A/` | `cfg/DASF_TRON2A/` |
| 学习算法 | `PPO` | `PPO` | `NormalizedPPO` |
| Actor/Critic | `ActorCritic` | `ActorCritic` | `EmpiricalNormalizedActorCritic` |
| 观测归一化 | 未启用经验归一化 | 未启用经验归一化 | Actor/Critic 独立 running mean/variance |
| 步态 | 共享 GaitCommand / GaitReward | 主要看轮式速度跟踪配置 | 独立 phase 与足步态、摆臂、脚臂协调奖励 |

WF 的动作项声明顺序是 **左腿 4 → 左轮 1 → 右腿 4 → 右轮 1**，不是前 8 维全是位置、最后 2 维全是轮速。看 `ActionsCfg` 的字段顺序和 `preserve_order=True`。

DASF 的动作顺序是**下半身 10 → 上半身 10**，确切名称见其 `LOWER_JOINT_NAMES`、`UPPER_POLICY_JOINT_NAMES` 以及[专用说明](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/README.md)。上半身包含 `wrist_roll`，保持默认位置的是 `wrist_yaw`、`wrist_pitch` 和头部两关节；不要把“所有手腕”都当作锁定关节。

DASF 基础环境不继承 SF/WF 环境配置，具有独立奖励和随机化辅助实现；它仍复用部分共享 MDP 函数、执行器、Encoder、runner、Storage 和 PPO 基类，并非完全独立的训练库。

### 7.1 Play 与训练配置的实际差异

- SF/WF 的 Play 默认 32 个环境，关闭 `policy` 噪声，移除 `push_robot` 和 `add_base_mass` 字段；基础配置中的其他启动随机化仍然存在，历史观测噪声也没有一起关闭。
- DASF Play 默认 32 个环境，同时关闭 policy/history 噪声、主要域随机化、推扰及速度课程，并收窄重置和指令范围。
- `--num_envs` 可以进一步覆盖默认环境数量。
- 不能笼统地把所有 Play 理解成“完全没有随机化”。

## 8. 推理、导出、续训与训练产物

### 8.1 play.py 的运行过程

```bash
python scripts/rsl_rl/play.py \
  --task Isaac-Limx-SF-TRON2A-Blind-Flat-Play-v0 \
  --num_envs 32 \
  --checkpoint_path logs/rsl_rl/<实验>/<运行>/model_500.pt
```

它同样启动仿真、解析 task、创建环境和 runner，随后：

1. 找到指定 checkpoint；没有指定时按照实验目录、`load_run`、`load_checkpoint` 查找。
2. `runner.load()` 读取 Actor/Critic 与 Encoder。
3. 获取推理 policy 和 encoder。
4. 当前脚本 `EXPORT_POLICY=True`，自动导出网络。
5. 反复计算 `est = encoder(history)`，再计算 `policy(cat(est, obs, commands))`，调用 `env.step(actions)`；这里不执行 PPO 更新。

### 8.2 输出文件不能混淆

| 文件 | 作用 | 包含什么 |
|---|---|---|
| `model_<iteration>.pt` | checkpoint，供 train/play 加载 | Actor/Critic、Encoder、主 optimizer 状态和迭代字段等。 |
| `exported/policy.pt` | TorchScript 推理模型 | Actor；DASF 额外包含 Actor 输入 normalizer。 |
| `exported/policy.onnx` | ONNX 推理模型 | Actor；DASF 同样包装其输入 normalizer。 |
| `exported/encoder.onnx` | ONNX 速度估计器 | 历史输入到三维速度估计的网络。 |
| TensorBoard events | 学习诊断 | 奖励、回合长度、价值损失、策略损失、Encoder 损失、KL、吞吐率等。 |

Actor 导出文件不自动包含整个环境、历史缓存、Encoder 和关节控制器。部署端仍需按照训练时的顺序、单位、尺度、历史排列和控制周期构造输入，再独立运行 Encoder 与 Actor。

### 8.3 续训与参数解析中的几个细节

```bash
python scripts/rsl_rl/train.py \
  --task Isaac-Limx-SF-TRON2A-Blind-Flat-v0 \
  --resume True \
  --checkpoint_path logs/rsl_rl/<实验>/<运行>/model_500.pt
```

这些是阅读代码时应知道的当前实现行为：

- 只给 `--checkpoint_path`，没有启用 resume，不会在训练入口加载模型。
- `runner.load(..., load_optimizer=False)` 默认不恢复 optimizer；Encoder 的额外 optimizer 也未保存。这里的“续训”不是完整恢复所有优化状态。
- Actor/Critic 参数加载会跳过形状不匹配的项；看到警告时不能假定模型已完整恢复。Encoder 则直接加载自身 state_dict。
- 循环中保存的 `iter` 来自 `current_learning_iteration`，该字段在本次 `learn()` 末尾才增加；中间 checkpoint 文件名数字不保证等于内部恢复迭代字段。
- `--resume` 使用 `type=bool`；不要用 `--resume False` 表达关闭，因为非空字符串可能被解析为 True。无需续训时省略该参数。
- `--experiment_name` 在 CLI 中声明，但 `update_rsl_rl_cfg()` 当前没有将它赋回配置；实验目录主要取决于 agent cfg。
- CLI 提供 `neptune`，runner 实际只支持 tensorboard/wandb 分支；wandb 分支引用的本地 `utils.wandb_utils` 在当前文件树中缺失。初学阶段使用默认 TensorBoard。
- `play.py` 声明了 `--disable_fabric`，当前创建配置的代码没有使用它，不能仅凭参数存在判断它生效。

这些是帮助你准确理解运行行为的阅读提示，本文没有修改这些实现。

## 9. 目录导航与逐组文件职责

下文中 `P/` 代表 `exts/bipedal_locomotion/bipedal_locomotion/`，`R/` 代表 `rsl_rl/rsl_rl/`。完整逐文件索引见文末附录。

```text
tron2_rl_lab/
├── README.md / README_zh-CN.md        项目入口、安装与运行命令
├── scripts/rsl_rl/                   训练与推理脚本
├── exts/bipedal_locomotion/
│   ├── config/extension.toml         Isaac 扩展元数据
│   ├── setup.py / pyproject.toml     Python 包安装与工具配置
│   ├── docs/                        扩展模板变更记录
│   └── bipedal_locomotion/           实际 Python 包 P/
│       ├── __init__.py               导入 tasks，触发注册
│       ├── tasks/locomotion/
│       │   ├── robots/              任务注册、具体机器人环境装配
│       │   ├── cfg/                 每种机器人的核心环境配置
│       │   ├── agents/              PPO 与网络配置
│       │   └── mdp/                 共享观测/奖励/事件/指令辅助函数
│       ├── assets/config/           机器人加载与电机参数
│       ├── assets/usd/              SF/WF/DASF 模型资产
│       ├── actuators/               含随机延迟的隐式 PD 执行器
│       ├── utils/                   数学、学习配置和模型导出工具
│       └── ui_extension_example.py  UI 模板示例
├── rsl_rl/
│   ├── setup.py / pyproject.toml     学习库安装与工具配置
│   ├── CHANGES_VS_UPSTREAM.md        定制 fork 说明
│   ├── licenses/dependencies/       第三方依赖许可文本
│   └── rsl_rl/                      算法 Python 包 R/
│       ├── runner/                  采样、学习、日志、保存调度
│       ├── algorithm/               PPO 与 DASF 归一化采样路径
│       ├── modules/                 Actor/Critic、Encoder、normalizer
│       ├── storage/                 rollout 缓存与 GAE/mini-batch
│       └── env/                     算法需要的环境抽象接口
├── doc/                             展示图片、GIF 与本阅读指南
├── .github/                         CI、Issue/PR 模板、维护责任
└── logs/                            运行生成，不随仓库提交
```

### 9.1 环境与工具文件

| 文件（相对 P/） | 职责 | 优先级 |
|---|---|---|
| `tasks/locomotion/robots/__init__.py` | 六个任务注册，绑定 EnvCfg 和 agent cfg。 | A |
| `tasks/locomotion/robots/limx_solefoot_tron2a_env_cfg.py` | SF 资产装配、基座质量/接触配置、Flat/Play 变体。 | A |
| `tasks/locomotion/robots/limx_wheelfoot_tron2a_env_cfg.py` | WF 对应环境装配。 | B |
| `tasks/locomotion/robots/limx_dasf_tron2a_env_cfg.py` | DASF 装配、Play 随机化关闭、Flat 变体。 | B；学习 DASF 时 A |
| `tasks/locomotion/cfg/SF_TRON2A/limx_base_env_cfg.py` | SF 完整环境规则，建议作为第一份精读配置。 | A |
| `tasks/locomotion/cfg/WF_TRON2A/limx_base_env_cfg.py` | WF 完整环境规则，重点比较轮速动作与观测。 | B |
| `tasks/locomotion/cfg/DASF_TRON2A/limx_base_env_cfg.py` | DASF 全身任务规则、显式关节顺序及课程。 | B；学习 DASF 时 A |
| `tasks/locomotion/cfg/DASF_TRON2A/mdp.py` | 独立 phase、编码器偏置、质量/惯量/材质随机化、速度课程，并导入专用 rewards。 | B |
| `tasks/locomotion/cfg/DASF_TRON2A/rewards.py` | 足步态、摆臂、脚臂协调、足底运动学、落地、滑移与姿态等奖励。 | B |
| `tasks/locomotion/cfg/DASF_TRON2A/README.md` | DASF 加载边界、动作顺序和使用说明。 | A（DASF） |
| `tasks/locomotion/agents/limx_rsl_rl_ppo_cfg.py` | SF/WF 网络层宽、采样 24 步、学习率、PPO 系数、Encoder 和迭代配置。 | A |
| `tasks/locomotion/agents/dasf_rsl_rl_ppo_cfg.py` | DASF 对应训练参数，启用经验归一化与 NormalizedPPO。 | B |
| `tasks/locomotion/mdp/__init__.py` | 导入 Isaac Lab 通用 locomotion MDP，再导出本地实现；追踪函数来源的重要入口。 | A |
| `tasks/locomotion/mdp/observations.py` | 本地观测提取、接触力展平、步态相位、指令、关节状态等。 | A |
| `tasks/locomotion/mdp/rewards.py` | SF/WF 共用的速度、姿态、接触、功率、步态及平滑性奖励实现。 | A（先选几项） |
| `tasks/locomotion/mdp/events.py` | 预计算量、外力扰动、质量/惯量/质心随机化及动作异常终止辅助函数。 | B |
| `tasks/locomotion/mdp/curriculums.py` | 修改事件参数、禁用终止项等课程工具；是否启用取决于 cfg。 | C |
| `tasks/locomotion/mdp/commands/commands_cfg.py` | `UniformGaitCommandCfg` 和步态采样范围的配置结构。 | B |
| `tasks/locomotion/mdp/commands/gait_command.py` | 四维步态指令采样与相位积分。 | B |
| `assets/config/solefoot_tron2a_cfg.py` | SF USD、初始姿态、关节限位、电机增益、延迟。 | A |
| `assets/config/wheelfoot_tron2a_cfg.py` | WF 模型和执行器配置，特别看轮子。 | B |
| `assets/config/dasf_tron2a_cfg.py` | DASF 模型、全身初始姿态及执行器分组。 | B |
| `actuators/actuator_cfg.py` | 延迟执行器配置，`class_type` 将配置关联到实现。 | B |
| `actuators/actuator_pd.py` | `DelayedImplicitActuator`；reset 随机选择延迟，compute 通过 DelayBuffer 后交给父类。 | B |
| `utils/wrappers/rsl_rl/rl_mlp_cfg.py` | 带 history 的 PPO 配置、EncoderCfg，以及 ONNX/JIT 导出函数。 | B |
| `utils/wrappers/rsl_rl/__init__.py` | 导出外部 wrapper 能力与本地配置/导出工具。 | B |
| `utils/math.py` | sigmoid、松弛 barrier、四元数/旋转距离、三次样条等数学工具。 | C，遇到调用再读 |
| `ui_extension_example.py` | Omniverse UI 模板窗口和按钮示例；不是策略网络或训练入口。 | C |

### 9.2 学习库每个实现文件

| 文件（相对 R/） | 职责 | 优先级 |
|---|---|---|
| `runner/on_policy_runner.py` | 构建网络/算法/storage；learn、日志、save/load 和推理接口。 | A |
| `algorithm/ppo.py` | PPO 采样与更新、timeout bootstrap、Encoder 监督学习。 | A（第二阶段精读） |
| `algorithm/normalized_ppo.py` | 继承 PPO，在采样时更新 DASF Actor/Critic 观测归一化统计量。 | B |
| `modules/actor_critic.py` | Actor/Critic MLP、Gaussian 动作分布、log probability 与价值计算。 | A |
| `modules/mlp_encoder.py` | 历史输入到三维速度估计；`forward()`、`encode()` 和 detach 行为。 | A |
| `modules/normalized_actor_critic.py` | running mean/variance、归一化 Actor/Critic 和包含 normalizer 的导出。 | B |
| `storage/rollout_storage.py` | Transition 字段、轨迹 tensor、GAE/returns、PPO 与 Encoder mini-batch。 | B |
| `env/vec_env.py` | 环境抽象协议；不是实际 Isaac Lab 机器人环境，也不是当前 wrapper 实现。 | B |
| 各层 `__init__.py` | 包初始化及类的再导出；详见附录。 | B/C |

## 10. 模型文件夹：训练、MuJoCo 与 URDF 是什么关系

每种机器人都在 `P/assets/usd/<MODEL>/` 下保留多种格式。外层目录叫 usd，不代表所有内部文件都是 USD。

| 路径 | 用途 | 初学优先级 |
|---|---|---|
| `usd/robot.usd` | 资产配置直接指向的 Isaac Sim 模型入口。 | A：知道入口；C：手工研究二进制内容 |
| `usd/configuration/robot_base.usd` | USD 基础模型分层文件，通常承载基础场景/几何定义。 | C |
| `usd/configuration/robot_physics.usd` | 通常承载刚体、关节、碰撞等物理配置层。 | B/C |
| `usd/configuration/robot_robot.usd` | 通常承载机器人装配/配置层。 | C |
| `usd/configuration/robot_sensor.usd` | 传感器配置层。 | C |
| `xml/robot.xml` | MuJoCo MJCF：body、joint、inertial、geom、actuator 等。 | B（理解结构） |
| `urdf/*.urdf` | 机器人 link/joint、惯性、visual/collision 等结构描述及不同用途变体。 | B |
| `xacro/robot.urdf.xacro` | 参数化的机器人结构描述。 | C |
| `xacro/macros.xacro` | 被主 Xacro 文件使用的宏/材料/结构定义。 | C |
| `meshes/*.STL` | 各 link 的三角网格；不是训练算法。 | C，模型异常时优先排查 |

上述 USD 文件当前是 `PXR-USDC` 二进制格式，具体层内容和引用关系应通过 Isaac Sim / USD 工具确认；表内分层职责是按命名与常见导出结构解释，未声称已解码逐字段审查。

URDF、MJCF、USD 是同一机器人在不同工具里的描述，**本仓库 train.py 不在每次启动时自动将 XML 或 URDF 转成 USD**。修改 URDF/MJCF 不保证训练资产同步变化，修改 STL 也需要检查 USD 是否内嵌几何或重新引用该网格。

当前保留的 URDF 变体包括 SF 的 `robot.urdf`、`robot_rl.urdf`，WF 的 `robot.urdf`、`robot_primitive.urdf`、`robot_rl.urdf` 及 `meshes/robot.urdf`，DASF 的 `robot_rl.urdf`、`robot_zeromass_graser.urdf`。不要仅凭 `rl`、`primitive` 或 `zeromass` 文件名认定它们被训练入口使用或有特定质量值，需实际看内容和引用。

关于前面遇到的 STL 错误：MuJoCo XML 能否加载主要取决于其引用的网格是否有效，不代表 Python PPO 逻辑有问题。反过来，MuJoCo 模型加载成功也不能证明 USD、动作顺序或训练配置已经正确。

## 11. 从零阅读的推荐顺序与检查目标

### 第一步：建立全局地图

读 `README_zh-CN.md`，再读本文第 1～4 节和 `robots/__init__.py`。

完成标准：能说出“任务 ID 选择两套配置：环境配置和 agent 配置”，能区分 Isaac Lab 训练与 MuJoCo 模型查看。

### 第二步：只沿 SF 环境装配读一遍

依次阅读：

1. `robots/limx_solefoot_tron2a_env_cfg.py`。
2. `cfg/SF_TRON2A/limx_base_env_cfg.py`，先看最底部 `SF_TRON2A_EnvCfg`，再回头读 Scene/Actions/Observations/Rewards/Terminations/Events。
3. `assets/config/solefoot_tron2a_cfg.py`。
4. 从 actions 和 observations 找到并记下 `joint_order_name`。

完成标准：能解释每一维 action 控制哪个关节、目标位置如何计算、策略周期是多少。

### 第三步：把观测和奖励落实到函数

先看 `mdp/__init__.py`，然后从 SF cfg 选择几个具体项追踪：

- `get_gait_phase`、`get_gait_command` → `mdp/observations.py`。
- `track_lin_vel_x_yaw_frame_exp` → `mdp/rewards.py`。
- `GaitReward` → 同文件，第二轮再深入其接触概率和参考轨迹。
- `bad_orientation` 等本地未定义函数 → 外部 Isaac Lab。

完成标准：能区分“cfg 决定调用哪项、权重多大”和“函数负责计算结果”，能独立算出 SF Actor 输入/输出维度。

### 第四步：理解训练调度

阅读 `scripts/rsl_rl/train.py` 的 `main()` → `agents/limx_rsl_rl_ppo_cfg.py` → `R/runner/on_policy_runner.py` 的 `__init__()` 和 `learn()`。

先跳过日志字符串、许可证头和注释掉的旧代码。沿 `obs → action → env.step → storage → update` 找变量传递。

完成标准：能说清一轮迭代为什么采样 24 步，为什么 24 步不等于一个回合。

### 第五步：读网络与算法

按以下顺序：

1. `R/modules/actor_critic.py`：Actor、Critic、动作分布、推理输出。
2. `R/modules/mlp_encoder.py`：MLP、输入展平、detach。
3. `R/algorithm/ppo.py`：先 `act()`、`process_env_step()`，再 `update()`。
4. `R/storage/rollout_storage.py`：结合 PPO 阅读 `compute_returns()` 和 mini-batch 生成。

完成标准：能解释奖励、价值估计、优势、策略损失与速度估计损失分别服务谁。此阶段再补 PPO/GAE 数学会更容易对应代码。

### 第六步：推理与导出闭环

读 `play.py` → `utils/wrappers/rsl_rl/rl_mlp_cfg.py` 的导出函数 → runner 的 save/load。

完成标准：知道训练 checkpoint 与导出 Actor 的区别，能列出部署端还需要维护的历史输入、Encoder、关节映射和 PD 控制。

### 第七步：横向比较 WF 与 DASF

WF 重点看位置/速度动作混合；DASF 依次读专用 README、机器人装配、基础 cfg、`mdp.py`/`rewards.py`、专用 agent cfg，再读 `normalized_actor_critic.py` 与 `normalized_ppo.py`。

完成标准：能说明 DASF 的 26 个自由度为什么只输出 20 个动作，以及归一化统计量为什么必须随模型一起用于推理。

### 第八步：按需求补外部框架

在 IDE 中跳转外部 `ManagerBasedRLEnv.step()`、ObservationManager、ActionManager、RewardManager、EventManager 及 RslRlVecEnvWrapper。第一轮无需阅读整个 Isaac Lab。

如果缺少基础知识，建议同步补：Python 类继承/包导入 → PyTorch tensor 与 MLP → 关节位置/速度/力矩与坐标系 → MDP/Actor-Critic → PPO/GAE。

## 12. 想改某件事，应该从哪里下手

| 目标 | 优先查找的位置 | 需要一起核对 |
|---|---|---|
| 减少显存、加快小规模调试 | CLI `--num_envs` | 默认 4096 不适合所有机器。 |
| 修改训练迭代数 | CLI `--max_iterations` 或 agent cfg | iteration 不是物理步，也不是 episode。 |
| 改前进/横向/转向速度范围 | `CommandsCfg.base_velocity` | DASF curriculum 后续可能再次覆盖范围。 |
| 改抬脚、滑移或身体姿态 | 当前模型 RewardsCfg 及其调用的函数 | 同时观察跟踪奖励和平滑/力矩惩罚。 |
| 增加 policy 输入 | 当前模型 ObservationsCfg | 同步 policy/history、Encoder 长度、导出及部署端，旧权重可能不兼容。 |
| 调动作幅度/动作顺序 | ActionsCfg、关节名称列表 | preserve_order、默认姿态、部署映射。 |
| 调 PD、力矩限制或延迟 | `assets/config/...cfg.py`、`actuators/` | 控制频率、关节类型和目标尺度。 |
| 改跌倒判定 | TerminationsCfg | 相关 reward 不一定等同于终止条件。 |
| 改模型几何或惯性 | 资产源文件与 USD | 确认训练真正加载的路径，重新导出/转换是否必要。 |
| 改网络宽度/学习率 | agent cfg | actor/critic 与 Encoder 是不同参数块。 |
| 改 PPO 更新逻辑 | 本地 `R/algorithm/ppo.py` | SF/WF/DASF 共享基类，影响范围较大。 |
| 排查找不到 task | 包导入与 `robots/__init__.py` | 项目 editable install、仿真启动后的注册导入。 |
| 排查模型输入/输出不匹配 | runner 构建 shape、ObservationsCfg、ActionsCfg | checkpoint 形状跳过警告不能忽略。 |

## 13. 最小实践路线：让阅读有反馈

先在 IDE 中静态阅读，无需马上开始长时间训练。环境可用后，在仓库根目录执行少量环境、少量迭代的冒烟运行：

```bash
python scripts/rsl_rl/train.py \
  --task Isaac-Limx-SF-TRON2A-Blind-Flat-v0 \
  --num_envs 16 \
  --max_iterations 2 \
  --headless
```

这用于检查加载和数据通路，不会得到可行走策略。如果当前 SF 资产仍有加载问题，可以沿相同入口换成可加载的 DASF 任务进行验证；不要将资产问题归因于 PPO。

建议设置断点的位置：`train.main()` 配置解析后、`gym.make()` 后、runner 构建网络后、`learn()` 第一轮 `alg.act()` 前、`env.step()` 后、`PPO.update()` 起点。

在调试器里观察：

```text
obs_dict.keys()
obs_dict['policy'].shape
obs_dict['obsHistory'].shape
obs_dict['critic'].shape
obs_dict['commands'].shape
actions.shape
rewards.shape
dones.shape
```

完成两轮后找到日志目录中的 checkpoint，再用同一机器人的 Play 任务、`--num_envs 1` 和显式 `--checkpoint_path` 加载。即使此时机器人还不会走，也已经把“配置装配 → 采样 → 更新 → 保存 → 读取 → 推理/导出”的链路验证了一遍。

项目没有随附独立的完整单元测试目录。CI 主要进行静态检查、Python 编译、安装元数据和产物规则检查，不能替代真实的 Isaac Sim 训练验证。更多开发检查见 [`CONTRIBUTING.md`](../CONTRIBUTING.md)。


## 附录：当前仓库逐文件索引
本索引覆盖生成时 `git ls-files` 列出的全部 207 个受版本管理文件；本指南本身为新增文档。路径均可点击。相似网格按名称解释所属部件，准确几何、坐标和引用用途需打开模型核对。运行时产生的 `logs/`、`__pycache__/` 和本机 IDE 配置不作为仓库源码逐项列出。

### 根目录与协作配置
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [.gitattributes](../.gitattributes) | Git 文件属性及 LFS 匹配规则 | C |
| [.github/CODEOWNERS](../.github/CODEOWNERS) | 代码维护责任分配 | C |
| [.github/ISSUE_TEMPLATE/bug_report.md](../.github/ISSUE_TEMPLATE/bug_report.md) | Bug 反馈模板 | C |
| [.github/ISSUE_TEMPLATE/config.yml](../.github/ISSUE_TEMPLATE/config.yml) | Issue 模板入口配置 | C |
| [.github/ISSUE_TEMPLATE/feature_request.md](../.github/ISSUE_TEMPLATE/feature_request.md) | 功能请求模板 | C |
| [.github/PULL_REQUEST_TEMPLATE.md](../.github/PULL_REQUEST_TEMPLATE.md) | PR 描述与检查模板 | C |
| [.github/workflows/ci.yml](../.github/workflows/ci.yml) | 静态检查、Python 编译、安装试检查及仓库产物规则 | C |
| [.gitignore](../.gitignore) | 忽略缓存、训练日志、权重等生成文件 | C |
| [CHANGELOG.md](../CHANGELOG.md) | 仓库版本变更、发布状态及待确认事项 | C |
| [CONTRIBUTING.md](../CONTRIBUTING.md) | 开发与验证方法、贡献规范、内嵌 fork 更新约定 | B |
| [LICENSE](../LICENSE) | 顶层 Apache-2.0 许可正文 | C |
| [NOTICE](../NOTICE) | 版权与归属声明 | C |
| [README.md](../README.md) | 项目英文总览、安装、任务和命令 | A |
| [README_zh-CN.md](../README_zh-CN.md) | 项目中文总览、安装、任务和命令 | A |
| [SECURITY.md](../SECURITY.md) | 安全问题反馈方式与范围 | C |
| [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) | 外部代码、资产与依赖来源和许可说明 | C |
| [pyproject.toml](../pyproject.toml) | 根级构建后端及 isort/Pyright 等工具设置 | C |

### 入口脚本
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [scripts/rsl_rl/cli_args.py](../scripts/rsl_rl/cli_args.py) | 学习相关 CLI 参数声明、注册表配置读取与部分参数覆盖 | B |
| [scripts/rsl_rl/play.py](../scripts/rsl_rl/play.py) | checkpoint 推理与 JIT/ONNX 导出入口 | A |
| [scripts/rsl_rl/train.py](../scripts/rsl_rl/train.py) | 训练入口：启动仿真、读配置、建环境和 runner、加载与学习 | A |

### 扩展安装与文档
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [exts/bipedal_locomotion/config/extension.toml](../exts/bipedal_locomotion/config/extension.toml) | Isaac 扩展元数据、依赖和 Python 模块入口 | B |
| [exts/bipedal_locomotion/docs/CHANGELOG.rst](../exts/bipedal_locomotion/docs/CHANGELOG.rst) | 扩展自身/模板的变更记录 | C |
| [exts/bipedal_locomotion/pyproject.toml](../exts/bipedal_locomotion/pyproject.toml) | 扩展的构建/开发工具配置 | C |
| [exts/bipedal_locomotion/setup.py](../exts/bipedal_locomotion/setup.py) | 读取 extension.toml，声明扩展 Python 包安装元数据和依赖 | B |

### 环境、资产配置与工具源码
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [exts/bipedal_locomotion/bipedal_locomotion/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/__init__.py) | 导入 tasks 触发注册，并导入 UI 扩展示例 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/actuators/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/actuators/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/actuators/actuator_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/actuators/actuator_cfg.py) | DelayedImplicitActuatorCfg，配置延迟范围和实现类 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/actuators/actuator_pd.py](../exts/bipedal_locomotion/bipedal_locomotion/actuators/actuator_pd.py) | 延迟隐式执行器：随机 delay、目标缓存和 PD 父类调用 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/assets/__init__.py) | 资产子包导入入口，不是资产加载器实现 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/config/dasf_tron2a_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/assets/config/dasf_tron2a_cfg.py) | DASF USD 路径、全身初始状态和执行器分组 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/config/solefoot_tron2a_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/assets/config/solefoot_tron2a_cfg.py) | SF USD 路径、初始状态和延迟 PD 执行器参数 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/config/wheelfoot_tron2a_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/assets/config/wheelfoot_tron2a_cfg.py) | WF USD 路径、初始状态和腿/轮执行器参数 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/__init__.py) | 调用 import_packages 扫描任务子包 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/__init__.py) | 导入 robots，进入 locomotion 任务注册 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/dasf_rsl_rl_ppo_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/dasf_rsl_rl_ppo_cfg.py) | DASF 的 NormalizedPPO、归一化开关及网络参数 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/limx_rsl_rl_ppo_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/limx_rsl_rl_ppo_cfg.py) | SF/WF 的 PPO、Actor/Critic、Encoder 和迭代参数 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/README.md](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/README.md) | DASF 隔离边界、动作顺序和启动说明 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/limx_base_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/limx_base_env_cfg.py) | 该形态的 Scene/Commands/Actions/Observations/Events/Rewards/Terminations/Curriculum 与仿真周期 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/mdp.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/mdp.py) | DASF phase/观测/随机化/速度课程辅助函数与奖励导出 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/rewards.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/DASF_TRON2A/rewards.py) | DASF 全身步态、摆臂、脚臂协调及足底/姿态奖励实现 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/SF_TRON2A/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/SF_TRON2A/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/SF_TRON2A/limx_base_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/SF_TRON2A/limx_base_env_cfg.py) | 该形态的 Scene/Commands/Actions/Observations/Events/Rewards/Terminations/Curriculum 与仿真周期 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/WF_TRON2A/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/WF_TRON2A/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/WF_TRON2A/limx_base_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/WF_TRON2A/limx_base_env_cfg.py) | 该形态的 Scene/Commands/Actions/Observations/Events/Rewards/Terminations/Curriculum 与仿真周期 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/__init__.py) | 导出 SF/WF 环境配置包 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/__init__.py) | 汇合外部 Isaac Lab MDP 和本地函数/指令导出 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/commands_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/commands_cfg.py) | 步态指令配置和采样范围结构 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/gait_command.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/gait_command.py) | 四维步态指令生成、采样、站立处理和相位积分 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/curriculums.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/curriculums.py) | 事件参数和终止条件的课程修改工具 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/events.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/events.py) | 共享随机化、外部扰动、初始化及动作异常检测函数 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/observations.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/observations.py) | 共享本体/特权观测提取、指令和步态相位读取 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py) | 共享速度跟踪、姿态、步态、接触和能耗等奖励实现 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/__init__.py) | 注册 SF/WF/DASF 的训练和 Play 共六个任务 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_dasf_tron2a_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_dasf_tron2a_env_cfg.py) | DASF 具体机器人装配、BlindFlat/Play 环境变体 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_solefoot_tron2a_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_solefoot_tron2a_env_cfg.py) | SF 具体机器人装配、BlindFlat/Play 环境变体 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_wheelfoot_tron2a_env_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_wheelfoot_tron2a_env_cfg.py) | WF 具体机器人装配、BlindFlat/Play 环境变体 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/ui_extension_example.py](../exts/bipedal_locomotion/bipedal_locomotion/ui_extension_example.py) | Omniverse UI 示例窗口与按钮逻辑 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/utils/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/utils/__init__.py) | 包初始化标记；当前为空 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/utils/math.py](../exts/bipedal_locomotion/bipedal_locomotion/utils/math.py) | 旋转、barrier、sigmoid、三次样条等数值工具 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/utils/wrappers/rsl_rl/__init__.py](../exts/bipedal_locomotion/bipedal_locomotion/utils/wrappers/rsl_rl/__init__.py) | 导出 Isaac Lab wrapper 与本地配置/导出函数 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/utils/wrappers/rsl_rl/rl_mlp_cfg.py](../exts/bipedal_locomotion/bipedal_locomotion/utils/wrappers/rsl_rl/rl_mlp_cfg.py) | 扩展 PPO/Encoder 配置，以及通用 ONNX/JIT 导出 | B |

### 学习库
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [rsl_rl/.gitignore](../rsl_rl/.gitignore) | 学习库局部忽略规则 | C |
| [rsl_rl/CHANGES_VS_UPSTREAM.md](../rsl_rl/CHANGES_VS_UPSTREAM.md) | 内嵌 fork 与上游的历史差异及同步约定；新增实现仍以代码为准 | B |
| [rsl_rl/__init__.py](../rsl_rl/__init__.py) | 外层包兼容转导出内层 rsl_rl | C |
| [rsl_rl/pyproject.toml](../rsl_rl/pyproject.toml) | 学习库构建/开发工具配置 | C |
| [rsl_rl/rsl_rl/__init__.py](../rsl_rl/rsl_rl/__init__.py) | 学习库版本与许可标记 | C |
| [rsl_rl/rsl_rl/algorithm/__init__.py](../rsl_rl/rsl_rl/algorithm/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [rsl_rl/rsl_rl/algorithm/normalized_ppo.py](../rsl_rl/rsl_rl/algorithm/normalized_ppo.py) | DASF 采样时更新 Actor/Critic normalizer 的 PPO 子类 | B |
| [rsl_rl/rsl_rl/algorithm/ppo.py](../rsl_rl/rsl_rl/algorithm/ppo.py) | PPO 动作采样、转移处理、损失与 Encoder 监督优化 | A |
| [rsl_rl/rsl_rl/env/__init__.py](../rsl_rl/rsl_rl/env/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [rsl_rl/rsl_rl/env/vec_env.py](../rsl_rl/rsl_rl/env/vec_env.py) | 学习库环境抽象接口；实际环境/wrapper 位于 Isaac Lab | B |
| [rsl_rl/rsl_rl/modules/__init__.py](../rsl_rl/rsl_rl/modules/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [rsl_rl/rsl_rl/modules/actor_critic.py](../rsl_rl/rsl_rl/modules/actor_critic.py) | Actor/Critic MLP、动作概率分布和价值预测 | A |
| [rsl_rl/rsl_rl/modules/mlp_encoder.py](../rsl_rl/rsl_rl/modules/mlp_encoder.py) | 10 步历史到三维线速度估计的 MLP | A |
| [rsl_rl/rsl_rl/modules/normalized_actor_critic.py](../rsl_rl/rsl_rl/modules/normalized_actor_critic.py) | DASF 观测 running normalizer、归一化网络与 JIT 导出 | B |
| [rsl_rl/rsl_rl/runner/__init__.py](../rsl_rl/rsl_rl/runner/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [rsl_rl/rsl_rl/runner/on_policy_runner.py](../rsl_rl/rsl_rl/runner/on_policy_runner.py) | 网络/算法构建、rollout/update 调度、日志、save/load 与推理接口 | A |
| [rsl_rl/rsl_rl/storage/__init__.py](../rsl_rl/rsl_rl/storage/__init__.py) | 子包初始化与符号再导出；查看 import 语句确认公开接口 | C |
| [rsl_rl/rsl_rl/storage/rollout_storage.py](../rsl_rl/rsl_rl/storage/rollout_storage.py) | 采样段 tensor、Transition、GAE/returns 和 mini-batch 生成 | B |
| [rsl_rl/setup.py](../rsl_rl/setup.py) | 安装本地定制 rsl_rl 包并声明依赖 | B |

### 模型资产逐文件索引
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/.asset_hash](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/.asset_hash) | 资产哈希标记文件；不参与 PPO 数学计算 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/ankle_pitch_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/ankle_pitch_L_Link.STL) | 左侧踝/足部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/ankle_pitch_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/ankle_pitch_R_Link.STL) | 右侧踝/足部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/base_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/base_Link.STL) | 基座；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/elbow_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/elbow_L_U_Link.STL) | 左侧上半身，肘部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/elbow_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/elbow_R_U_Link.STL) | 右侧上半身，肘部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/grasper_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/grasper_L_U_Link.STL) | 左侧上半身，夹爪/手部；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/grasper_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/grasper_R_U_Link.STL) | 右侧上半身，夹爪/手部；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_base_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_base_Link.STL) | 头部基座；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_pitch_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_pitch_Link.STL) | 头部 pitch 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_yaw_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/head_yaw_Link.STL) | 头部 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/knee_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/knee_L_Link.STL) | 左侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/knee_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/knee_R_Link.STL) | 右侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_L_Link.STL) | 左侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_L_U_Link.STL) | 左侧上半身，近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_R_Link.STL) | 右侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_pitch_R_U_Link.STL) | 右侧上半身，近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_L_Link.STL) | 左侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_L_U_Link.STL) | 左侧上半身，近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_R_Link.STL) | 右侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_roll_R_U_Link.STL) | 右侧上半身，近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_Link.STL) | 左侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_U_Link.STL) | 左侧上半身，近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_U_Link_collision.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_L_U_Link_collision.STL) | 左侧上半身，近端 yaw 连杆；碰撞专用网格 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_Link.STL) | 右侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_U_Link.STL) | 右侧上半身，近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_U_Link_collision.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/proximal_yaw_R_U_Link_collision.STL) | 右侧上半身，近端 yaw 连杆；碰撞专用网格 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/transition_upper_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/transition_upper_Link.STL) | 上下半身过渡连接件；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/upper_base_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/upper_base_Link.STL) | 上半身基座；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_pitch_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_pitch_L_U_Link.STL) | 左侧上半身，腕 pitch 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_pitch_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_pitch_R_U_Link.STL) | 右侧上半身，腕 pitch 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_L_U_Link.STL) | 左侧上半身，腕 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_L_U_Link_collision.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_L_U_Link_collision.STL) | 左侧上半身，腕 roll 连杆；碰撞专用网格 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_R_U_Link.STL) | 右侧上半身，腕 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_R_U_Link_collision.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_roll_R_U_Link_collision.STL) | 右侧上半身，腕 roll 连杆；碰撞专用网格 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_yaw_L_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_yaw_L_U_Link.STL) | 左侧上半身，腕 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_yaw_R_U_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/meshes/wrist_yaw_R_U_Link.STL) | 右侧上半身，腕 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/urdf/robot_rl.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/urdf/robot_rl.urdf) | 该形态的 robot_rl.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/urdf/robot_zeromass_graser.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/urdf/robot_zeromass_graser.urdf) | 该形态的 robot_zeromass_graser.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_base.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_base.usd) | USD 分层资产：基础层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_physics.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_physics.usd) | USD 分层资产：物理层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_robot.usd) | USD 分层资产：机器人配置层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_sensor.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/configuration/robot_sensor.usd) | USD 分层资产：传感器层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/usd/robot.usd) | 该形态 Isaac Sim USD 资产入口，由 assets/config 引用 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xacro/macros.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xacro/macros.xacro) | 该形态 Xacro 宏与结构/材料辅助定义 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xacro/robot.urdf.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xacro/robot.urdf.xacro) | 该形态参数化 URDF 主文件 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xml/robot.xml](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/DASF_TRON2A/xml/robot.xml) | 该形态的 MuJoCo MJCF 模型入口；不是 Isaac 训练入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/ankle_pitch_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/ankle_pitch_L_Link.STL) | 左侧踝/足部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/ankle_pitch_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/ankle_pitch_R_Link.STL) | 右侧踝/足部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/base_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/base_Link.STL) | 基座；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/knee_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/knee_L_Link.STL) | 左侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/knee_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/knee_R_Link.STL) | 右侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_pitch_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_pitch_L_Link.STL) | 左侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_pitch_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_pitch_R_Link.STL) | 右侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_roll_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_roll_L_Link.STL) | 左侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_roll_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_roll_R_Link.STL) | 右侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_yaw_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_yaw_L_Link.STL) | 左侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_yaw_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/meshes/proximal_yaw_R_Link.STL) | 右侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/urdf/robot.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/urdf/robot.urdf) | 该形态的 robot.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/urdf/robot_rl.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/urdf/robot_rl.urdf) | 该形态的 robot_rl.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_base.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_base.usd) | USD 分层资产：基础层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_physics.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_physics.usd) | USD 分层资产：物理层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_robot.usd) | USD 分层资产：机器人配置层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_sensor.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/configuration/robot_sensor.usd) | USD 分层资产：传感器层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/usd/robot.usd) | 该形态 Isaac Sim USD 资产入口，由 assets/config 引用 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xacro/macros.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xacro/macros.xacro) | 该形态 Xacro 宏与结构/材料辅助定义 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xacro/robot.urdf.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xacro/robot.urdf.xacro) | 该形态参数化 URDF 主文件 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xml/robot.xml](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/SF_TRON2A/xml/robot.xml) | 该形态的 MuJoCo MJCF 模型入口；不是 Isaac 训练入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/base_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/base_Link.STL) | 基座；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/knee_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/knee_L_Link.STL) | 左侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/knee_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/knee_R_Link.STL) | 右侧膝部连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_pitch_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_pitch_L_Link.STL) | 左侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_pitch_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_pitch_R_Link.STL) | 右侧近端 pitch 连杆（下半身为髋部，上半身为肩部）；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_roll_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_roll_L_Link.STL) | 左侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_roll_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_roll_R_Link.STL) | 右侧近端 roll 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_yaw_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_yaw_L_Link.STL) | 左侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_yaw_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/proximal_yaw_R_Link.STL) | 右侧近端 yaw 连杆；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/robot.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/robot.urdf) | 该形态的 robot.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/wheel_L_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/wheel_L_Link.STL) | 左侧轮子；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/wheel_R_Link.STL](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/meshes/wheel_R_Link.STL) | 右侧轮子；三角网格，具体 visual/collision 用途看模型引用 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot.urdf) | 该形态的 robot.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot_primitive.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot_primitive.urdf) | 该形态的 robot_primitive.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot_rl.urdf](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/urdf/robot_rl.urdf) | 该形态的 robot_rl.urdf 结构/惯性/几何描述变体；非 train.py 直接入口 | B |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_base.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_base.usd) | USD 分层资产：基础层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_physics.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_physics.usd) | USD 分层资产：物理层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_robot.usd) | USD 分层资产：机器人配置层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_sensor.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/configuration/robot_sensor.usd) | USD 分层资产：传感器层；二进制具体内容需 USD 工具确认 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/robot.usd](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/usd/robot.usd) | 该形态 Isaac Sim USD 资产入口，由 assets/config 引用 | A |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xacro/macros.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xacro/macros.xacro) | 该形态 Xacro 宏与结构/材料辅助定义 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xacro/robot.urdf.xacro](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xacro/robot.urdf.xacro) | 该形态参数化 URDF 主文件 | C |
| [exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xml/robot.xml](../exts/bipedal_locomotion/bipedal_locomotion/assets/usd/WF_TRON2A/xml/robot.xml) | 该形态的 MuJoCo MJCF 模型入口；不是 Isaac 训练入口 | B |

### 文档媒体
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [doc/banner.png](../doc/banner.png) | README 顶部横幅图片 | C |
| [doc/bringup_en.png](../doc/bringup_en.png) | 实机启动流程示意图 | C |
| [doc/bringup_zh.png](../doc/bringup_zh.png) | 实机启动流程示意图 | C |
| [doc/dasf_actions_en.png](../doc/dasf_actions_en.png) | DASF 动作布局示意图 | C |
| [doc/dasf_actions_zh.png](../doc/dasf_actions_zh.png) | DASF 动作布局示意图 | C |
| [doc/gazebo_sf.gif](../doc/gazebo_sf.gif) | 对应机器人在 gazebo 的效果演示媒体 | C |
| [doc/gazebo_wf.gif](../doc/gazebo_wf.gif) | 对应机器人在 gazebo 的效果演示媒体 | C |
| [doc/model_dasf.png](../doc/model_dasf.png) | 对应机器人形态展示图片 | C |
| [doc/model_sf.png](../doc/model_sf.png) | 对应机器人形态展示图片 | C |
| [doc/model_wf.png](../doc/model_wf.png) | 对应机器人形态展示图片 | C |
| [doc/mujoco_dasf.GIF](../doc/mujoco_dasf.GIF) | 对应机器人在 mujoco 的效果演示媒体 | C |
| [doc/mujoco_sf.gif](../doc/mujoco_sf.gif) | 对应机器人在 mujoco 的效果演示媒体 | C |
| [doc/mujoco_wf.gif](../doc/mujoco_wf.gif) | 对应机器人在 mujoco 的效果演示媒体 | C |
| [doc/pipeline_en.png](../doc/pipeline_en.png) | 训练/部署流程示意图 | C |
| [doc/pipeline_zh.png](../doc/pipeline_zh.png) | 训练/部署流程示意图 | C |
| [doc/policy_io_en.png](../doc/policy_io_en.png) | 策略输入/输出示意图 | C |
| [doc/policy_io_zh.png](../doc/policy_io_zh.png) | 策略输入/输出示意图 | C |
| [doc/real_dasf.GIF](../doc/real_dasf.GIF) | 对应机器人在 实机 的效果演示媒体 | C |
| [doc/real_sf.GIF](../doc/real_sf.GIF) | 对应机器人在 实机 的效果演示媒体 | C |
| [doc/real_wf.GIF](../doc/real_wf.GIF) | 对应机器人在 实机 的效果演示媒体 | C |
| [doc/social_preview.png](../doc/social_preview.png) | 项目展示/社交预览媒体 | C |

### 依赖许可
| 文件 | 作用 | 阅读优先级 |
|---|---|---|
| [rsl_rl/licenses/dependencies/README.md](../rsl_rl/licenses/dependencies/README.md) | 依赖许可索引与开发/运行依赖分类说明 | C |
| [rsl_rl/licenses/dependencies/black-license.txt](../rsl_rl/licenses/dependencies/black-license.txt) | 对应 black 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/codespell-license.txt](../rsl_rl/licenses/dependencies/codespell-license.txt) | 对应 codespell 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/flake8-license.txt](../rsl_rl/licenses/dependencies/flake8-license.txt) | 对应 flake8 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/isort-license.txt](../rsl_rl/licenses/dependencies/isort-license.txt) | 对应 isort 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/numpy_license.txt](../rsl_rl/licenses/dependencies/numpy_license.txt) | 对应 numpy 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/onnx-license.txt](../rsl_rl/licenses/dependencies/onnx-license.txt) | 对应 onnx 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/pre-commit-hooks-license.txt](../rsl_rl/licenses/dependencies/pre-commit-hooks-license.txt) | 对应 pre-commit-hooks 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/pre-commit-license.txt](../rsl_rl/licenses/dependencies/pre-commit-license.txt) | 对应 pre-commit 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/pyright-license.txt](../rsl_rl/licenses/dependencies/pyright-license.txt) | 对应 pyright 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/pyupgrade-license.txt](../rsl_rl/licenses/dependencies/pyupgrade-license.txt) | 对应 pyupgrade 依赖的许可文本 | C |
| [rsl_rl/licenses/dependencies/torch_license.txt](../rsl_rl/licenses/dependencies/torch_license.txt) | 对应 torch 依赖的许可文本 | C |
