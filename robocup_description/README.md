# RobotCup 机器人仿真模型（URDF / Mesh）交付说明

本文档说明 `robotcup_urdf` 工程中机器人机械模型导出、结构检查、关节参数确认与仿真加载验证的流程、交付物清单和验收记录。

> **重要前提**
> URDF 和 MJCF 的 Mesh 路径使用相对于模型文件的路径。USD 转换配置中的路径改为相对写法；使用 IsaacLab 转换时，请从对应 `robotcup/usd` 或 `robotcupmini/usd` 配置目录运行，并确认所用 UrdfConverter 版本按配置目录解析相对路径。

---

## 1. 交付物清单

| 编号 | 交付物 | 路径 | 说明 |
|---|---|---|---|
| 1 | 完整 URDF（网格碰撞版） | `robotcup/urdf/robotcup.urdf` | 13 关节，碰撞体为 STL 原始网格，精度最高、开销最大 |
| 2 | 完整 URDF（盒体碰撞版，**推荐**） | `robotcupmini/urdf/robotcupmini.urdf` | 13 关节，碰撞体为等效 Box，训练推荐 |
| 3 | Mesh 文件 | `robotcup/urdf/meshes/*.stl`<br>`robotcupmini/urdf/meshes/*.stl` | 每套 75 个 `part_XXX_solid_XXX.stl`，源单位 mm，URDF 内 `scale="0.001"` 转为 m |
| 4 | MuJoCo 模型 | `robotcup/mjcf/robotcup.xml`<br>`robotcupmini/mjcf/robotcupmini.xml` | 由 URDF 转换生成，供 MuJoCo 组使用 |
| 5 | USD 模型 | `robotcup/usd/robotcup.usd`<br>`robotcupmini/usd/robotcupmini.usd` | 由 `config.yaml` 经 UrdfConverter 生成，供 IsaacLab 组使用 |
| 6 | 关节名称与 ID 对照表 | 本文 **§5** + `joint_id_table.csv` | 关节名、URDF 顺序 ID、MJCF qpos/qvel 地址、父子 link |
| 7 | 关节方向说明 | 本文 **§6** | 轴向、正方向语义、左右镜像策略 |
| 8 | 关节零位说明 | 本文 **§7** | 全关节零位 = 机械 CAD 装配零位 |
| 9 | 关节限位说明 | 本文 **§8** | 上下限、力矩、速度 |
| 10 | 模型验证记录 | 本文 **§10** + `validation/robotcup_delivery_results.json` | 2026-10-23 质量更新后的加载、映射与有限步仿真检查 |
| 11 | 导出元数据 | `*/urdf/export_report.json`、`parts.json`、`user_model.json` | 坐标系约定、零件-连杆映射、质量属性来源 |

### 1.1 两套模型的区别

`robotcup` 与 `robotcupmini` 的**运动学参数（关节原点、轴向、零位、限位）完全一致**，两套模型的 link 质量均按 2026-10-23 用户提供的数值统一更新；惯量仍为旧 CAD 几何估算值，尚待复核，主要差异在碰撞体表达方式：

| 项目 | `robotcup` | `robotcupmini` |
|---|---|---|
| visual | STL 装配（相同） | STL 装配（相同） |
| collision | 75 个 STL 网格 | 10 个 Box + 2 个足部 STL |
| MuJoCo `ngeom` | 150 | 87 |
| 目录体积 | 37 MB | 58 MB |
| 碰撞开销 | 高（网格-网格） | 低（Box-网格） |
| 浮动基座 2000 步跌落（临时地面 z=−0.55，末步 `max abs(qvel)`） | 0.00665 | 0.95046 |

> **结论**：策略训练 / 批量仿真用 `robotcupmini`；足底接触形状校核用 `robotcup`。

---

## 2. 坐标系与建模约定

来自 `export_report.json` / `user_model.json`：

| 项 | 值 | 说明 |
|---|---|---|
| `coordinate_frame` | `z_up_x_forward` | **Z 轴向上，X 轴向前**，右手系 |
| `rotation_convention` | `Rz(yaw) * Ry(pitch) * Rx(roll)` | 固定轴 XYZ 分解，与 URDF `rpy` 规范一致 |
| `rpy_unit` | `radian` | 所有角度（rpy、axis、limit）统一为弧度 |
| `coordinate_schema_version` | 3 | 导出器版本 |
| 长度单位 | m | Mesh 源为 mm，通过 `scale="0.001 0.001 0.001"` 缩放 |
| root link | `pelvis` | 唯一根连杆，浮动基座（`fix_base: false`） |

- `z_up_x_forward` 与 MuJoCo 默认（Z up）一致，无需额外旋转。
- **导入 IsaacLab / IsaacSim 时请确认根节点朝向**，否则策略的 `lin_vel_x` 语义会与仿真前进方向不符。

---

## 3. 模型拓扑结构

```text
pelvis  (root, 6 DoF floating base)
├── left_hip_pitch_link
│   └── left_hip_roll_link
│       └── left_hip_yaw_link
│           └── left_knee_link
│               └── left_ankle_pitch_link
│                   └── left_ankle_roll_link
├── right_hip_pitch_link
│   └── right_hip_roll_link
│       └── right_hip_yaw_link
│           └── right_knee_link
│               └── right_ankle_pitch_link
│                   └── right_ankle_roll_link
└── torso_link            (由 waist_yaw_joint 驱动)
```

共 **14 个 link（含 `pelvis`）+ 13 个 revolute joint**；无 fixed joint、无 mimic joint、无闭环。

---

## 4. Link 质量（2026-10-23 用户提供）

用户表中的 `pelvis_` 对应模型 link 名 `pelvis`。以下质量已同步到两套 URDF、MJCF 和 `user_model.json`。

| Link | 质量 (kg) |
|---|---:|
| `pelvis` | 3.7005116 |
| `torso_link` | 14.16503 |
| `left_hip_pitch_link` | 1.891116 |
| `left_hip_roll_link` | 0.1904737 |
| `left_hip_yaw_link` | 2.0613637 |
| `left_knee_link` | 2.7418033 |
| `left_ankle_pitch_link` | 0.0360565 |
| `left_ankle_roll_link` | 0.3967452 |
| `right_hip_pitch_link` | 1.891116 |
| `right_hip_roll_link` | 0.1904737 |
| `right_hip_yaw_link` | 1.9951382 |
| `right_knee_link` | 2.9639211 |
| `right_ankle_pitch_link` | 0.0360565 |
| `right_ankle_roll_link` | 0.3967452 |

**整机总质量：32.6565507 kg**（两套模型均为 14 个 link 之和）。

> **惯量尚待复核：** 本次只收到逐 link 质量。URDF/MJCF 的 COM 与惯量保留旧 CAD 导出值；这些值不能据此视为与新质量匹配。用于可信动力学仿真前，应提供更新后的 COM 与完整惯量张量，或按真实质量分布重新计算。`parts.json` 保留原几何信息，`user_model.json` 中保留覆写前的几何质量供追溯。

---

## 5. 关节名称与 ID 对照表

13 个关节全部为 `revolute`，表中的顺序 ID 是 URDF 声明顺序；MJCF 中先有 `pelvis_freejoint`，因此 MuJoCo joint 索引为 1–13。完整对照见 [`joint_id_table.csv`](./joint_id_table.csv)，下表给出可直接用于控制的映射：

| 顺序 ID | 关节名 | 父 link | 子 link | MJCF qpos 地址 | MJCF qvel 地址 | 控制器名 |
|---|---|---|---|---|---|---|
| 0 | `left_hip_pitch_joint` | `pelvis` | `left_hip_pitch_link` | 7 | 6 | `left_hip_pitch_controller` |
| 1 | `left_hip_roll_joint` | `left_hip_pitch_link` | `left_hip_roll_link` | 8 | 7 | `left_hip_roll_controller` |
| 2 | `left_hip_yaw_joint` | `left_hip_roll_link` | `left_hip_yaw_link` | 9 | 8 | `left_hip_yaw_controller` |
| 3 | `left_knee_joint` | `left_hip_yaw_link` | `left_knee_link` | 10 | 9 | `left_knee_controller` |
| 4 | `left_ankle_pitch_joint` | `left_knee_link` | `left_ankle_pitch_link` | 11 | 10 | `left_ankle_pitch_controller` |
| 5 | `left_ankle_roll_joint` | `left_ankle_pitch_link` | `left_ankle_roll_link` | 12 | 11 | `left_ankle_roll_controller` |
| 6 | `right_hip_pitch_joint` | `pelvis` | `right_hip_pitch_link` | 13 | 12 | `right_hip_pitch_controller` |
| 7 | `right_hip_roll_joint` | `right_hip_pitch_link` | `right_hip_roll_link` | 14 | 13 | `right_hip_roll_controller` |
| 8 | `right_hip_yaw_joint` | `right_hip_roll_link` | `right_hip_yaw_link` | 15 | 14 | `right_hip_yaw_controller` |
| 9 | `right_knee_joint` | `right_hip_yaw_link` | `right_knee_link` | 16 | 15 | `right_knee_controller` |
| 10 | `right_ankle_pitch_joint` | `right_knee_link` | `right_ankle_pitch_link` | 17 | 16 | `right_ankle_pitch_controller` |
| 11 | `right_ankle_roll_joint` | `right_ankle_pitch_link` | `right_ankle_roll_link` | 18 | 17 | `right_ankle_roll_controller` |
| 12 | `waist_yaw_joint` | `pelvis` | `torso_link` | 19 | 18 | `waist_yaw_controller` |

与控制器配置的对应关系：`joint_names`、`joint_controller_names`、`joint_mapping = [0..12]` 均按上表顺序一一对应（恒等映射），即 `joint_mapping[i] == i`。

> **qpos / qvel 地址说明**：MJCF 已补回浮动基座 `pelvis_freejoint`（free joint），因此关节地址不再等于顺序 ID：free joint 占 qpos 0–6、qvel 0–5，13 个铰链关节从 qpos 7、qvel 6 开始依次 +1。`urdf_id` 仍是 URDF / 控制器侧的顺序 ID，两者不要混用。

---

## 6. 关节方向说明

所有关节 `<origin rpy="0 0 0">`，因此 URDF `axis` 即父连杆坐标系下的轴向量；正方向为绕该轴按右手定则旋转。下表“实测”列为用 MuJoCo 正运动学对 +0.3 rad 阶跃得到的方向（Z up、X 前、Y 左）。

| 关节 | 轴向（父系） | 正方向语义（实测） |
|---|---|---|
| `hip_pitch`（左/右） | `(+0.00152, +0.999999, 0)` ≈ +Y | 绕 +Y 右旋，足端向后（−X） |
| `hip_roll`（左/右） | `(+0.999999, −0.00152, 0)` ≈ +X | 绕 +X 右旋，足端向 +Y（左腿外展 / 右腿内收） |
| `hip_yaw`（左/右） | `(0, 0, 1)` = +Z | 绕 +Z 右旋，趾尖向 +Y |
| `knee`（左/右） | `(+0.00152, +0.999999, 0)` ≈ +Y | 屈膝，足端向后（−X） |
| `ankle_pitch`（左/右） | `(+0.00152, +0.999999, 0)` ≈ +Y | 跖屈，足尖向下（−Z） |
| `ankle_roll`（左/右） | `(+0.999999, −0.00152, 0)` ≈ +X | 绕 +X 右旋（足底外翻/内翻） |
| `waist_yaw` | `(0, 0, 1)` = +Z | 绕 +Z 右旋（躯干 +X → +Y） |

**左右镜像策略**：左右同名关节的轴向量在躯干系下**完全一致、不取负**。左右对称由两部分承担：

- 关节原点的 Y 坐标镜像（左侧为 +Y，右侧为 −Y）；
- `hip_roll` 的限位区间左右镜像：左 `[-30°, +170°]`、右 `[-170°, +30°]`，即右腿区间 = −(左腿区间)，`q_R = −q_L` 时两腿互为镜像。其余关节（pitch / yaw / knee / ankle）限位左右相同。

所有 pitch / roll 轴带有一个约 `0.00152211 rad ≈ 0.0872°` 的恒定小倾角，来自 CAD 装配而非理想 +X / +Y 轴，两套模型一致；仿真与控制器中应按模型实际轴向处理，不能假设轴完全正交。

---

## 7. 关节零位说明

**全关节零位 `q = 0` = 机械 CAD 装配零位**。导出时 `base_origin_mode = "cad_original"`，未对任何关节做重新归零，因此 `q = 0` 是 CAD 装配时的位形，**不是**直立/伸直的“站立零位”。

证据与使用注意：

- `hip_roll` 的限位区间中心不在 0（左腿中心 +1.2217 rad、右腿中心 −1.2217 rad），说明 0 是装配定义而不是行程中位。
- 控制 / 强化学习的初始位形用 `default_dof_pos` 给出，是一个微蹲站姿：`[-0.2, 0.0, 0.0, 0.42, -0.23, 0.0, -0.2, 0.0, 0.0, 0.42, -0.23, 0.0, 0.0]`，13/13 均落在限位内。
- 当前 MJCF 为浮动基座（`pelvis_freejoint`），基座 7 个 qpos（3 平移 + 4 四元数）/ 6 个 qvel（3 线速度 + 3 角速度）位于 §5 关节地址之前（qpos 0–6、qvel 0–5）。

---

## 8. 关节限位说明

角度单位为弧度（deg 列由弧度换算）。力矩限位 = URDF `limit effort` = MJCF `actuatorfrcrange` = 控制器 `torque_limits`。速度限位来自 URDF `limit velocity`，当前 MJCF 转换未写出 `maxvel` 属性，下游如需要请自行补上。

| 顺序 ID | 关节 | 下限 (rad) | 上限 (rad) | 范围（deg） | 力矩 (N·m) | 速度 (rad/s) |
|---|---|---|---|---|---|---|
| 0 | `left_hip_pitch_joint` | −2.5133 | +2.8798 | −144° ~ +165° | 60 | 5 |
| 1 | `left_hip_roll_joint` | −0.5236 | +2.9671 | −30° ~ +170° | 60 | 5 |
| 2 | `left_hip_yaw_joint` | −1.5700 | +1.5700 | −90° ~ +90° | 60 | 5 |
| 3 | `left_knee_joint` | −1.5700 | +1.5700 | −90° ~ +90° | 60 | 5 |
| 4 | `left_ankle_pitch_joint` | −0.8727 | +0.5236 | −50° ~ +30° | 36 | 5 |
| 5 | `left_ankle_roll_joint` | −0.2618 | +0.2618 | −15° ~ +15° | 36 | 5 |
| 6 | `right_hip_pitch_joint` | −2.5133 | +2.8798 | −144° ~ +165° | 60 | 5 |
| 7 | `right_hip_roll_joint` | −2.9671 | +0.5236 | −170° ~ +30° | 60 | 5 |
| 8 | `right_hip_yaw_joint` | −1.5700 | +1.5700 | −90° ~ +90° | 60 | 5 |
| 9 | `right_knee_joint` | −1.5700 | +1.5700 | −90° ~ +90° | 60 | 5 |
| 10 | `right_ankle_pitch_joint` | −0.8727 | +0.5236 | −50° ~ +30° | 36 | 5 |
| 11 | `right_ankle_roll_joint` | −0.2618 | +0.2618 | −15° ~ +15° | 36 | 5 |
| 12 | `waist_yaw_joint` | −2.6180 | +2.6180 | −150° ~ +150° | 60 | 5 |

力矩分布与控制器 `torque_limits` 一致：`[60,60,60,60,36,36, 60,60,60,60,36,36, 60]`（髋 pitch/roll/yaw、膝、腰为 60 N·m；踝 pitch/roll 为 36 N·m）。

---

## 9. 导出元数据

| 文件 | 内容 |
|---|---|
| `*/urdf/export_report.json` | 坐标系约定（`z_up_x_forward`、`Rz*Ry*Rx`、radian）、`coordinate_schema_version=3`、`warnings: []`、`errors: []` |
| `*/urdf/user_model.json` | 逐 link 的 part 列表、2026-10-23 人工覆写质量、旧 CAD 惯量/COM、逐 joint 的 origin/axis/limit/actuation、根位姿 |
| `*/urdf/parts.json` | 零件-连杆映射、质量属性来源（`source: geometry`，CAD 体积 × 密度） |

详细约定见 **§2**，新质量见 **§4**；`parts.json` 的几何体积不能作为新质量的来源。

---

## 10. 模型验证记录（2026-10-23 质量更新后）

检查环境：Python 3.10.12、MuJoCo 3.6.0。完整原始记录见 `validation/robotcup_delivery_results.json`；复现脚本为 `validation/check_robotcup_delivery.py`。`check_urdf`、STL、质量、关节映射、前向运动学和 2000 步跌落均已重新检查。

| 检查项 | `robotcup` | `robotcupmini` |
|---|---:|---:|
| URDF link / revolute joint | 14 / 13 | 14 / 13 |
| URDF、MJCF、`user_model.json` 的质量总和 | 32.6565507 kg | 32.6565507 kg |
| MuJoCo MJCF `nq / nv / nu` | 20 / 19 / 13 | 20 / 19 / 0 |
| MuJoCo Mesh 数量 | 75 | 75 |
| 13 个关节 CSV 映射 | 全部匹配 | 全部匹配 |
| 15 个位形的 URDF–MJCF 前向运动学最大位置差 | 1.097e−7 m 以下 | 1.097e−7 m 以下 |
| 临时地面 z=−0.55 m、2000 步，无非有限 qpos/qvel 或数值警告 | 通过 | 通过 |
| 跌落末步 `max abs(qvel)` | 0.00665 | 0.95046 |

两套原始 URDF/MJCF 文件均可直接加载，且 URDF 声明的逐 link 质量与 MJCF、元数据逐项一致。MuJoCo 单独导入 URDF 时使用固定根，不计入根 link 的 body mass；完整浮动基座与整机质量请按 MJCF 验证。full 版 MJCF 已补回 `waist_yaw_joint`、motor、传感器及 home keyframe；mini 版目前仍未定义 actuator。

**验证边界：** 跌落无 NaN 只证明该工况下未数值发散；新质量没有配套 COM 与惯量，动力学精度不能验收。模型方向、零位和限位仍需与实物/CAD 校核；二进制 USD 尚未重新生成。2026-10-21 的约 9 kg 版本检查结果不适用于当前版本。

---

## 11. 已知问题

（当前 MJCF 有浮动基座，且已按 §4 更新 `pelvis` 质量；当前加载结果见 §10。）

1. URDF / MJCF Mesh 路径及 USD 配置路径已改为相对写法；保持各模型目录结构。USD 配置的相对路径解析依赖 UrdfConverter 的调用方式。
2. **新质量尚无配套惯量/COM**：当前 URDF/MJCF 沿用旧 CAD 几何的惯量和 COM；需要按真实质量分布重新计算。MJCF 中 `diaginertia` 配合 `inertial quat` 可表达非对角惯量，不能据此认为非对角项丢失。
3. **mini 版 MJCF 未导出 actuator**（`nu=0`）：full 版有 13 个 motor；mini 版若需受控运动，控制端需建立 actuator。
4. **MJCF 无地面 geom**：浮动基座模型没有内置 ground plane，MuJoCo 场景 / 训练代码需自行添加地面，否则模型会自由落体。

---

## 12. 路径与加载

URDF 的 `meshdir` 相对于 URDF 文件，MJCF 的 `compiler meshdir` 相对于 MJCF 文件。USD 配置写为 `asset_path: ../urdf/<robot>.urdf` 和 `usd_dir: .`；相对路径的解析基准受 UrdfConverter 调用方式影响，本次未运行 Isaac Sim 验证。保持模型内部目录结构，并从 `robotcup/usd` 或 `robotcupmini/usd` 配置目录启动转换。

在工程根目录验证 MuJoCo 模型：

```bash
python3 -c "import mujoco; [mujoco.MjModel.from_xml_path(p) for p in ('robotcup/mjcf/robotcup.xml', 'robotcupmini/mjcf/robotcupmini.xml')]"
```
