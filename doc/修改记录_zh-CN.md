# 代码修改记录

本文档记录本仓库相对于初始基线的修改。后续修改继续按以下格式追加：

- 使用日期作为一级标题；
- 使用文件路径作为二级标题；
- 写明修改目的、关键内容、是否当前生效，以及是否需要重新训练；
- 已回退的实验保留在历史中，并明确标注“已回退”。

## 基线说明

- **基线提交**：`0d121c1`，时间为 2026-11-05 09:07（仓库当前工作区开始修改前的 baseline checkpoint）。
- **对比范围**：当前工作区中的源码、配置、任务注册和新增 RobotCup 文件。
- **训练日志**：`logs/rsl_rl/` 下的模型和视频属于实验产物，不作为源码基线的一部分；文档只记录它们对应的配置和用途。
- **资产核对说明**：`assets/usd/SF_TRON2A/` 下当前相对较早的 Git HEAD 显示为修改的 STL、URDF、Xacro、XML 和 USD 文件，与本基线内容一致，因此不计入本次基线差异。

# 2026-11-05～2026-11-15：原有代码注释与训练配置整理

## `exts/bipedal_locomotion/bipedal_locomotion/actuators/actuator_pd.py`

- 为 `DelayedImplicitActuator` 的延迟缓存、环境重置、PD 计算过程补充中文说明。
- 执行器的计算逻辑没有改变：位置、速度和力矩命令仍通过 `DelayBuffer` 延迟后交给隐式执行器。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/assets/config/dasf_tron2a_cfg.py`

- 为 USD 加载、刚体属性、初始姿态、关节匹配表达式、执行器参数和延迟范围补充中文说明。
- 保留 DASF_TRON2A 的原始模型参数，包括上肢 ±165° 初始滚转姿态、执行器力矩/速度限制和 0～4 步随机延迟。
- **当前状态：生效，主要是注释整理。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/SF_TRON2A/limx_base_env_cfg.py`

- 为场景、地面材质、光照、接触传感器、命令、动作、观测、事件、奖励、终止条件和课程配置补充中文说明。
- 保留四维步态命令：频率、相位偏移、接触持续时间和摆脚高度。
- **当前状态：生效，主要是注释整理。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_solefoot_tron2a_env_cfg.py`

- 为 SF_TRON2A 基础环境、Play 环境和平地盲走环境的继承关系与配置覆盖补充中文说明。
- 逻辑仍保持原有行为：Play 使用 32 个环境、关闭策略观测噪声和随机推力；Blind Flat 关闭高度扫描和地形课程。
- **当前状态：生效，主要是注释整理。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/commands_cfg.py`

- 为 `MISSING`、命令配置类、范围和重采样时间补充中文说明。
- **当前状态：生效，命令结构保持原样。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/gait_command.py`

- 为步态命令初始化、重采样、站立相位和调试接口补充中文说明。
- 当前步态命令为四维：

  ```text
  [frequency, phase_offset, contact_duration, swing_height]
  ```

- 摆脚高度仍由 `ranges.swing_height` 随机采样。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/curriculums.py`

- 为事件参数修改课程和终止项禁用课程补充中文说明。
- **当前状态：生效，函数行为未改变。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/events.py`

- 为外力、质量/惯量、质心、随机化和动作越界检查补充中文说明。
- **当前状态：生效，函数行为未改变。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/observations.py`

- 为关节力矩、关节加速度、接触力、质量、惯量、基座状态、步态相位和步态命令观测补充中文说明。
- `get_gait_phase()` 仍读取命令管理器中的累计步态相位；`get_gait_command()` 当前返回四维步态命令。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- 为原有奖励函数补充少量中文/英文说明。
- `joint_orientation_l1()` 的奖励计算逻辑保持原样，只对膝关节误差的正方向进行单侧约束。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/limx_rsl_rl_ppo_cfg.py`

- SF_TRON2A 的 `max_iterations` 从 `30000` 调整为 `20000`。
- WF_TRON2A 的 `max_iterations` 从 `15000` 调整为 `20000`。
- 其他 PPO 网络结构和超参数保持原样。
- **当前状态：生效；会影响后续训练总迭代次数。**

## `scripts/rsl_rl/train.py`

- 为 Isaac Sim 启动、环境配置解析、RSL-RL 配置解析、视频环境、向量环境和 PPO runner 补充中文说明。
- CUDA TF32、确定性和 benchmark 设置保持原值。
- **当前状态：生效，主要是注释整理。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/__init__.py`

- 为已有 SF/WF/DASF 环境注册代码补充中文说明。
- 后续 RobotCup 环境注册也加入了这个文件，详见 2026-11-16～17 记录。
- **当前状态：生效。**

# 2026-11-16～2026-11-17：接入 RobotCup Mini/Full

## `exts/bipedal_locomotion/bipedal_locomotion/assets/config/robotcup_cfg.py`

- 新增 RobotCup Mini 和 RobotCup Full 的 Isaac Lab 资产配置。
- 配置了 13 个关节：左右髋 pitch/roll/yaw、左右膝、左右踝 pitch/roll，以及 `waist_yaw_joint`。
- 设置了 RobotCup 默认关节姿态、初始基座高度 `0.558 m`、软关节限位、隐式执行器 PD 参数、力矩/速度限制和 0～4 步随机延迟。
- Mini 和 Full 共用 `_make_robotcup_cfg()`，仅替换 USD 文件路径。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/assets/usd/ROBOTCUP_MINI/`

- 新增 RobotCup Mini 的 USD、URDF、MJCF/XML、网格和材质资源。
- 该模型用于 `Isaac-RobotCupMini-*` 任务。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/assets/usd/ROBOTCUP_FULL/`

- 新增 RobotCup Full 的 USD、URDF、MJCF/XML、网格和材质资源。
- 该模型用于 `Isaac-RobotCupFull-*` 任务。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 新增 RobotCup 平地环境配置。
- 配置了平面地形、接触传感器、13 维动作、策略/历史/特权观测、速度命令、步态命令、随机化事件、步态奖励、脚间距奖励、脚部滑动奖励和终止条件。
- RobotCup 的脚部刚体使用 `left_ankle_roll_link` 与 `right_ankle_roll_link`。
- 当前仍使用四维步态命令，摆脚高度范围为 `0.10～0.20 m`。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/limx_robotcup_env_cfg.py`

- 新增 Mini/Full 的基础环境、Blind Flat 环境和 Play 环境。
- Play 配置使用 32 个环境，关闭观测扰动、质量/材质/增益/质心随机化、随机推力和 reset 扰动，并将前进速度设置为 `0.5～1.0 m/s`。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/agents/robotcup_rsl_rl_ppo_cfg.py`

- 新增 RobotCup Mini/Full 的 RSL-RL runner 配置。
- 两者继承 SF_TRON2A 的 PPO 网络和算法参数，实验名分别为 `robotcup_mini_flat` 和 `robotcup_full_flat`。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/robots/__init__.py`

- 新增四个 RobotCup Gym 任务：

  - `Isaac-RobotCupMini-Blind-Flat-v0`
  - `Isaac-RobotCupMini-Blind-Flat-Play-v0`
  - `Isaac-RobotCupFull-Blind-Flat-v0`
  - `Isaac-RobotCupFull-Blind-Flat-Play-v0`

- 每个任务分别关联环境配置和 RSL-RL runner 配置。
- **当前状态：生效。**

## `robocup_description/`

- 新增 RobotCup 模型说明、控制配置、Gazebo 启动文件、关节编号表、模型图片和验证脚本。
- `validation/robotcup_delivery_results.json` 记录了 URDF 可加载、13 个关节和默认姿态脚部接触检查结果。
- **当前状态：生效，作为模型交付和验证资料。**

## `logs/rsl_rl/robotcup_mini_flat/2026-11-16_16-18-22/`

- 记录 RobotCup Mini 的第一次训练、checkpoint、TensorBoard 日志和 Play 视频。
- 该目录是实验产物，不会自动改变环境配置。
- **当前状态：保留用于比较训练效果。**

## `README.md` 与 `README_zh-CN.md`

- 将项目支持的机器人形态从 SF、WF、DASF_TRON2A 扩展为包含 RobotCup Mini / Full。
- 增加 RobotCup 任务 ID、训练命令、目录说明和 13 自由度模型说明。
- **当前状态：生效。**

## `CHANGELOG.md`

- 在 Unreleased/Added 中记录 RobotCup Mini/Full 的 13 自由度任务、USD 资产、环境接线、PPO 配置和 Gym 任务 ID。
- **当前状态：生效。**

## `THIRD_PARTY_NOTICES.md`

- 增加 RobotCup 用户提供模型的来源、资产数量和再分发许可待确认说明。
- **当前状态：生效。**

## `.gitignore` 与 `.vscode/`

- 调整忽略规则，使工作区级 VS Code 配置可以保留在版本控制范围内。
- 当前工作区还存在 `.vscode/` 文件；这些文件属于开发环境配置，不参与机器人训练逻辑。
- **当前状态：规则生效，配置文件是否提交需单独决定。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/__init__.py`

- 为自动导入任务包和 `utils` 黑名单补充中文说明。
- **当前状态：生效，导入逻辑未改变。**

## `exts/bipedal_locomotion/bipedal_locomotion/ui_extension_example.py`

- 为示例扩展的窗口、布局、按钮和回调补充中文说明。
- **当前状态：生效，UI 行为未改变。**

## `doc/代码阅读指南_zh-CN.md`

- 文件内容与基线一致，本次没有修改其中的代码讲解内容。
- 本次新建的 `doc/修改记录_zh-CN.md` 用于记录版本变化；代码讲解资料和版本修改记录分开维护。
- **当前状态：基线内容保留。**

# 2026-11-17：RobotCup 初始姿态和奖励排查

## `exts/bipedal_locomotion/bipedal_locomotion/assets/config/robotcup_cfg.py`

- 根据 URDF 默认姿态和脚底最低点，将 RobotCup 初始基座高度设为 `0.558 m`，减少 reset 后明显下落碰地。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 将基座高度目标设为 `0.558 m`，与初始姿态保持一致。
- 将目标脚间距设为 `0.24 m`，接近 RobotCup Mini 默认姿态约 `0.239 m` 的脚间距，避免从其他机器人配置继承过宽的 `0.40 m`。
- 恢复膝关节单侧奖励的原始逻辑，并保留对 RobotCup 训练现象的分析记录。
- **当前状态：生效。**

## `logs/rsl_rl/robotcup_mini_flat/2026-11-17_18-14-56/`

- 记录第二轮 RobotCup Mini 训练、checkpoint、TensorBoard 日志和 Play 视频。
- 日志显示速度跟踪已基本形成，但脚部滑动、脚部角度滑动、力矩限制和膝关节运动仍需要进一步排查。
- **当前状态：保留用于回放和比较。**

# 2026-11-18：摆脚高度去命令实验（已回退）

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/commands_cfg.py`

- 实验中曾删除 `swing_height` 配置项，使步态命令从四维变为三维。
- **当前状态：已回退，当前仍为四维命令。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/gait_command.py`

- 实验中曾将命令缓冲区从 `[N,4]` 改为 `[N,3]`，并停止随机采样摆脚高度。
- **当前状态：已回退，当前恢复随机采样摆脚高度。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- 实验中曾将摆脚高度改为奖励内部固定值，并尝试按左右脚分别生成摆脚轨迹。
- 由于奖励张量维度与 Isaac Lab 的四元数/欧拉角接口先后出现运行错误，该方案没有保留。
- **当前状态：已回退，当前恢复原始 `CubicSpline` 和四维命令逻辑。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 实验中曾新增脚部偏航角一致性奖励、降低膝关节正则项、移除隐式执行器的 `applied_torque_limits` 奖励。
- **当前状态：已回退，当前恢复原始奖励项。**

## `exts/bipedal_locomotion/bipedal_locomotion/assets/config/robotcup_cfg.py`

- 实验中曾将 `max_delay` 暂时设为 `0` 以排查执行器延迟影响。
- **当前状态：已回退，当前恢复 `max_delay=4`。**

## `logs/rsl_rl/robotcup_mini_flat/2026-11-18_12-07-09/`

- 保存了该实验阶段生成的训练日志、模型和视频。
- 由于对应配置实验已回退，该目录只作为历史实验资料，不建议直接作为当前配置的续训 checkpoint。
- **当前状态：保留但不作为当前版本模型。**

# 2026-11-19：恢复到摆脚高度实验之前的版本

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/commands_cfg.py`

- 恢复四维步态命令配置，并恢复 `swing_height` 范围字段。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/commands/gait_command.py`

- 恢复 `[frequency, phase_offset, contact_duration, swing_height]` 四维命令缓冲区。
- 恢复每次重采样时的随机摆脚高度。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/observations.py`

- 将步态命令观测说明恢复为四维、包含摆脚高度。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- 恢复原始 `GaitReward.compute_desired_foot_height()`，使用命令中的随机摆脚高度和 `CubicSpline` 轨迹。
- 恢复一维全局摆脚高度/垂直速度目标的奖励计算。
- 删除临时的脚部偏航角奖励和 RobotCup 专用膝关节正则函数。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 删除临时脚部偏航角奖励。
- 恢复 `applied_torque_limits` 奖励和原始膝关节奖励配置。
- **当前状态：生效。**

## `exts/bipedal_locomotion/bipedal_locomotion/assets/config/robotcup_cfg.py`

- 将 RobotCup 执行器延迟恢复为每次 reset 在 `0～4` 步之间随机采样。
- **当前状态：生效。**

## `doc/修改记录_zh-CN.md`

- 新增本修改记录文档。
- 后续代码、配置、模型、训练流程和实验参数变更继续按日期和文件追加到本文档。
- **当前状态：生效。**

# 后续记录模板

## `相对路径/文件名`

- 修改目的：
- 关键内容：
- 是否影响观测/动作/奖励/模型结构：
- 是否需要重新训练：
- 验证方式和结果：
- 当前状态：生效 / 已回退 / 仅实验。

# 2026-11-19：RobotCup 长期步态训练修正

本次修改针对训练中左脚外八、左右脚步态不同步、膝关节屈曲不足等长期稳定性问题。修改保留了环境和执行器随机化，适合正式长时间训练；由于奖励函数和步态参考发生变化，不能直接续训旧 checkpoint，必须从头训练。

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- `GaitReward.compute_desired_foot_height()` 按左右脚分别计算相位，并为两只脚生成对应的摆脚高度和垂直速度参考，避免一只脚跟踪另一只脚的轨迹。
- 速度奖励和高度奖励按脚索引读取对应参考值，避免 `[N]` 与 `[N, 2]` 广播造成错误或左右脚奖励错配。
- 新增 `knee_bend_floor()`，只惩罚膝角低于 `0.30 rad` 的过直状态，允许 RobotCup 在摆动期进一步屈膝。
- 保留原有接触、速度、随机步频和随机摆脚高度逻辑。
- 当前状态：生效；需要从头训练。

# 2026-11-20：RobotCup 接触期脚底平整奖励

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- 新增 `feet_flat_orientation()`，使用脚部刚体四元数计算脚部局部 Z 轴相对世界竖直方向的倾斜误差。
- 只有接触力超过 `1.0 N` 的脚才参与惩罚，摆动脚不受平脚约束。
- 该函数只在环境配置显式引用时生效，不改变 SF、DASF 或其他任务。

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 在 `RewardsCfg` 中加入 `feet_flat_orientation`，权重为 `-0.05`。
- 接触传感器和脚部刚体均使用固定的左、右顺序，并以 `1.0 N` 作为接触阈值。
- 该奖励会改变 RobotCup 的奖励函数，重新训练时不要续接旧 checkpoint。

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 新增显式的 `ROBOTCUP_FOOT_BODIES = ["left_ankle_roll_link", "right_ankle_roll_link"]`，并在脚部观测、接触传感器及脚部奖励中使用 `preserve_order=True`，固定左右脚通道顺序。
- `ROBOTCUP_FOOT_PATTERN` 仅用于排除非脚部非法接触，避免正则表达式匹配顺序影响左右脚数据。
- 膝关节奖励由抑制正向偏差的旧项改为 `knee_bend_floor`，降低膝关节不自然僵直的风险。
- 脚踝姿态正则权重由 `-0.2` 降为 `-0.05`，动作平滑正则由 `-0.001` 降为 `-0.0004`，给脚踝和膝关节保留必要的动态空间。
- 删除 RobotCup 不适用且训练中几乎不起作用的 `orientation_exp_knee`。
- 保留质量、摩擦、质心、执行器增益、推扰和复位随机化，避免只针对单一短期轨迹过拟合。
- 当前状态：生效；需要从头训练。

## 训练方式

- 不使用 `--resume` 或旧实验目录中的 checkpoint。
- 建议从空白目录开始训练，例如：
  `python scripts/rsl_rl/train.py --task Isaac-RobotCupMini-Blind-Flat-v0 --num_envs 4096 --headless`
- 本次仅完成代码和配置修改，尚未运行完整 Isaac Sim 训练；配置导入检查因当前 Python 环境缺少 `pxr` 模块未能完成。

# 2026-11-20：回退不稳定的左右脚摆脚参考和膝关节约束

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/mdp/rewards.py`

- 根据训练中出现的腰部持续侧倾、左右脚交替异常现象，回退 11 月 19 日新增的左右脚分别生成摆脚高度/垂直速度参考逻辑。
- 恢复原始单条 `CubicSpline` 摆脚参考，并继续使用随机采样的摆脚高度。
- 恢复速度和高度奖励读取一维参考值，避免额外的左右脚相位偏移改变原任务的奖励平衡。
- 保留步态接触目标中的左右脚半周期偏移；该偏移只由接触目标使用。
- 当前状态：生效；奖励逻辑改变，需要从头训练。

## `exts/bipedal_locomotion/bipedal_locomotion/tasks/locomotion/cfg/ROBOTCUP/limx_base_env_cfg.py`

- 将膝关节奖励从只惩罚“过直”的 `knee_bend_floor` 恢复为原有 `joint_orientation_l1`，避免膝关节过度弯曲。
- 将脚踝姿态正则权重恢复为 `-0.2`，加强对踝关节偏转和内八/外八的约束。
- 保留显式左右脚顺序、`preserve_order=True`、随机化和降低后的动作平滑正则。
- 当前状态：生效；需要从头训练。
