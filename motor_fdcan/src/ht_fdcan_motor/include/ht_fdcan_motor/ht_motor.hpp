// 高擎电机单电机控制接口（对应 doc/1.2 第三章「普通模式」的封装函数）。
//
// 单位约定（与文档一致）：位置 圈(r)，速度 圈/秒(r/s)，加速度 圈/秒²，力矩 Nm，电压 V，电流 A。
// 每个控制函数都会在同一帧里附带状态查询，所以返回值就是电机执行该指令后的最新状态。
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "ht_fdcan_motor/fdcanusb_port.hpp"
#include "ht_fdcan_motor/protocol.hpp"

namespace ht_fdcan_motor {

/// “无限制”/“不设置”，用于位置、最大力矩等参数。
constexpr double kNoLimit = std::numeric_limits<double>::quiet_NaN();

/**
 * @brief 由电机型号得到扭矩系数 k（真实扭矩 = k × 寄存器力矩），数值来自 doc 扭矩系数表。
 * @param model 型号字符串，如 "M4538_19"（可省略开头的 M）；"NONE" 表示不修正（k = 1）
 * @return 找到返回 k，未知型号返回空
 */
std::optional<double> torque_factor(const std::string& model);

/// 已支持的型号列表（用于报错提示）。
std::vector<std::string> supported_models();

/// 固件版本号。
struct FirmwareVersion {
  int major = 0;
  int minor = 0;
  int patch = 0;
  std::string str() const;                      // 例如 "4.7.3"
  bool at_least(int ma, int mi, int pa) const;  // 是否不低于指定版本
};

/// 电机状态。帧里没带的量为 NaN。
struct MotorState {
  uint8_t id = 0;              // 电机 ID
  bool valid = false;          // 是否收到过回复
  uint8_t mode = 0;            // 运行模式，见 protocol.hpp 的 mode 命名空间
  uint8_t fault = 0;           // 错误码，0 为正常
  double position = NAN;       // 位置（圈）
  double velocity = NAN;       // 速度（圈/s）
  double torque = NAN;         // 力矩（Nm，已乘扭矩系数）
  double voltage = NAN;        // 母线电压（V），仅 read_state() 会读
  double temperature = NAN;    // 温度（℃），仅 read_state() 会读
  std::vector<RegisterError> errors;  // 电机拒绝的寄存器写/读（例如固件不支持的模式）
  std::chrono::steady_clock::time_point stamp;  // 收到回复的时间

  /// 单行文字描述，用于打印。
  std::string to_string() const;
};

/**
 * @brief 单个电机的软件限值（在主机端检查，不写入电机 flash）。
 *
 * 单位与库的其他接口一致：位置 **圈**，力矩 **Nm**（真实力矩，已乘扭矩系数）。
 * 注意：高擎 hightorque_robot SDK 的 pos_upper/pos_lower 单位是弧度，从那里搬数值要除以 2π。
 *
 * 生效方式：
 *   * 位置限值：位置目标（set_pos、梯形控制、位置速度最大力矩、运控、一拖多）会被限制在 [pos_lower, pos_upper]；
 *     速度类指令会在到达限值时停住（固件 stop_position 或改成梯形运动到限值）；
 *     已经超出限值时，禁止继续往外运动，并以限值为目标拉回。
 *   * 力矩限值：力矩/前馈力矩指令限制在 [tor_lower, tor_upper]；
 *     位置/速度类指令通过电机的最大力矩寄存器限制输出（固件只支持对称限幅，取 min(tor_upper, -tor_lower)）；
 *     运控模式按上一次反馈估算总力矩，超出时减小前馈力矩。
 *   * 收到电机回复时，若实际位置或力矩到达限值，用 RCLCPP_ERROR 输出报错（同一电机同类报错每秒最多一次）。
 */
struct MotorLimits {
  bool pos_limit_enable = false;
  double pos_upper = NAN;   // 圈
  double pos_lower = NAN;   // 圈
  bool tor_limit_enable = false;
  double tor_upper = NAN;   // Nm，需 >= 0
  double tor_lower = NAN;   // Nm，需 <= 0
};

/// 单个电机的配置（通常从 ROS 参数文件读入）。
struct MotorConfig {
  int board = 1;                          // 所在的板号（board1 = 1）
  uint8_t id = 1;                         // 电机 ID（1~126）
  std::string name;                       // 名字，例如 "left_hip"，为空时用 "board<板号>_motor<id>"
  std::string model = "NONE";             // 电机型号，决定扭矩系数
  DataType data_type = DataType::Int32;   // 通信数据类型，int32 精度和量程都够用
  bool brs = true;                        // 是否开启数据段比特率切换
  std::chrono::microseconds timeout{30000};  // 等待回复的超时时间（6 个电机 64 字节帧最慢约 13ms 回齐）
  MotorLimits limits;                     // 软件位置/力矩限值，默认不启用
};

/// 单个电机。通过 MotorManager 创建；也可以自己构造（需要传入已打开的端口）。
class HtMotor {
 public:
  /**
   * @brief 构造电机对象（不会和电机通信）。
   * @param port   已打开的调试器端口，必须比本对象活得久
   * @param config 电机配置；型号未知时抛出 std::invalid_argument
   */
  HtMotor(FdcanusbPort& port, const MotorConfig& config);

  // ---------------- 基础功能 ----------------

  /**
   * @brief 初始化：读取固件版本确认电机在线，并读一次完整状态。
   * @return 电机有回复返回 true
   */
  bool init();

  /// 电机 ID。
  uint8_t id() const { return cfg_.id; }
  /// 电机名字。
  const std::string& name() const { return cfg_.name; }
  /// 电机配置。
  const MotorConfig& config() const { return cfg_; }
  /// 扭矩系数 k。
  double torque_factor() const { return k_; }
  /// init() 读到的固件版本（未读到为空）。
  const std::optional<FirmwareVersion>& version() const { return version_; }
  /// 最近一次收到的状态。
  const MotorState& state() const { return state_; }
  /// 软件限值配置。
  const MotorLimits& limits() const { return cfg_.limits; }

  // ---------------- 软件限值（所有控制函数内部都会调用，也供一拖多等外部组帧使用） ----------------

  /**
   * @brief 把位置目标限制在 [pos_lower, pos_upper] 内（位置限值未启用或 pos 为 NaN 时原样返回）。
   * @param pos  位置目标（圈）
   * @param what 指令名，用于报错信息
   */
  double limit_position_target(double pos, const char* what);
  /**
   * @brief 速度指令方向检查：已到达/超出位置限值且速度还往外时返回 0，否则原样返回。
   */
  double limit_velocity_command(double vel, const char* what);
  /**
   * @brief 把力矩指令（真实 Nm）限制在 [tor_lower, tor_upper]；已到达位置限值且力矩往外推时返回 0。
   */
  double limit_torque_command(double torque, const char* what);
  /**
   * @brief 位置/速度类指令可用的对称最大力矩（Nm）：min(tor_upper, -tor_lower)，与 user_max 取较小值。
   *        力矩限值未启用时返回 user_max。
   */
  double limit_max_torque(double user_max) const;

  // ---------------- 普通模式控制函数（doc 第三章） ----------------
  // 返回值：收到回复时返回最新状态，超时返回空。

  /**
   * @brief DQ 电压模式：给定 Q 相电压（D 相为 0）。
   * @param volt Q 相电压（V）
   */
  std::optional<MotorState> set_dq_volt(double volt);

  /**
   * @brief DQ 电流模式：给定 Q 相电流（D 相为 0）。
   * @param current Q 相电流（A）
   */
  std::optional<MotorState> set_dq_current(double current);

  /**
   * @brief 位置模式：以最大速度和最大加速度运动到目标位置。
   * @note 运动激烈，瞬时电流可达 5~10A，一般建议改用 set_pos_velmax_acc（梯形控制）。
   * @param pos 目标位置（圈）
   */
  std::optional<MotorState> set_pos(double pos);

  /**
   * @brief 速度模式：以最大加速度加速到目标速度并保持。
   * @param vel 目标速度（圈/s），正负表示方向
   */
  std::optional<MotorState> set_vel(double vel);

  /**
   * @brief 力矩模式：持续输出给定力矩。
   * @param torque 目标力矩（Nm，真实力矩，内部会除以扭矩系数）
   */
  std::optional<MotorState> set_torque(double torque);

  /**
   * @brief 位置、速度模式：以给定速度运动到目标位置后停住。
   * @note 速度的正负号要指向目标位置，否则电机会停在原地。
   * @param pos 目标位置（圈）
   * @param vel 运动速度（圈/s）
   */
  std::optional<MotorState> set_pos_vel(double pos, double vel);

  /**
   * @brief 位置、速度、最大力矩模式：以给定速度运动到目标位置，同时限制最大输出力矩。
   * @note 力矩上限过小时电机可能达不到目标速度。pos 传 kNoLimit 时为匀速转动（与 ht_can_test 的 07 35 相同）。
   * @param pos        目标位置（圈），kNoLimit 表示不限位置
   * @param vel        运动速度（圈/s），正负号要指向目标位置
   * @param max_torque 最大力矩（Nm）
   */
  std::optional<MotorState> set_pos_vel_max_tqe(double pos, double vel, double max_torque);

  /**
   * @brief 位置、速度、加速度模式（梯形控制）：加速 -> 匀速 -> 减速 到达目标位置。推荐的位置控制方式。
   * @param pos     目标位置（圈）
   * @param vel_max 最大速度（圈/s，取正值）
   * @param acc     加速度（圈/s²，取正值）
   */
  std::optional<MotorState> set_pos_velmax_acc(double pos, double vel_max, double acc);

  /**
   * @brief 速度、加速度模式：以给定加速度加速到目标速度。
   * @param vel 目标速度（圈/s）
   * @param acc 加速度（圈/s²，取正值）
   */
  std::optional<MotorState> set_vel_acc(double vel, double acc);

  /**
   * @brief 运控模式（MIT）：输出力矩 = kp × 位置偏差 + kd × 速度偏差 + torque。
   * @note 实测固件 4.5.3 / 4.7.3 在 FDCAN 下都支持。固件不支持时回复的 errors 里会有“拒绝写寄存器 0x000”。
   *       kp ≠ 0 时 kd 不能为 0，否则会震荡。
   *       该模式会改写位置环 Kp/Kd 寄存器，本类会在第一次调用前保存原值，并在切回其他位置类模式时自动恢复。
   * @param pos    目标位置（圈）
   * @param vel    目标速度（圈/s）
   * @param torque 前馈力矩（Nm）
   * @param kp     位置比例系数
   * @param kd     速度比例系数
   */
  std::optional<MotorState> set_pos_vel_tqe_kp_kd(double pos, double vel, double torque, double kp, double kd);

  /**
   * @brief 查询电机状态：模式、错误码、位置、速度、力矩、电压、温度。
   */
  std::optional<MotorState> read_state();

  /**
   * @brief 查询电机固件版本。
   */
  std::optional<FirmwareVersion> read_version();

  /**
   * @brief 停止模式：三相悬空，电机可自由转动；也用于清除错误。
   */
  std::optional<MotorState> stop();

  /**
   * @brief 刹车模式：三相短接，转得越快阻力越大。
   */
  std::optional<MotorState> brake();

  /**
   * @brief 电机软重启，重启后进入停止模式。没有任何回复。
   * @return 指令发送成功返回 true
   */
  bool reset();

  // ---------------- 进阶接口（多电机同步收发用） ----------------

  /// 以下 build_xxx 只组帧不发送，配合 MotorManager::exchange() 一次发给多个电机。
  FrameBuilder build_dq_volt(double volt);
  FrameBuilder build_dq_current(double current);
  FrameBuilder build_pos(double pos);
  FrameBuilder build_vel(double vel);
  FrameBuilder build_torque(double torque);
  FrameBuilder build_pos_vel_max_tqe(double pos, double vel, double max_torque);
  FrameBuilder build_pos_velmax_acc(double pos, double vel_max, double acc);
  FrameBuilder build_vel_acc(double vel, double acc);
  FrameBuilder build_query() const;
  FrameBuilder build_mode(uint8_t m) const;

  /// 把组好的帧包装成发给本电机的 CAN 帧（ID = 0x8000 | id）。
  CanFrame make_frame(const FrameBuilder& fb) const;

  /// 解析一帧回复并更新 state()。
  MotorState decode(const CanFrame& reply);

  /**
   * @brief 发送原始数据并等待回复（调试用，相当于 ht_fdcan_test.py send）。
   * @param data 子帧数据，会自动用 0x50 填充
   */
  std::optional<CanFrame> send_raw(const std::vector<uint8_t>& data);

 private:
  // 位置模式下相关寄存器（0x20~0x22, 0x25~0x26, 0x28~0x29）一次写全，避免上一条指令残留的限幅影响本条指令。
  struct PositionCommand {
    double pos = kNoLimit;
    double vel = 0.0;
    double ff_torque = 0.0;          // 前馈力矩（真实 Nm）
    bool zero_kp_kd_scale = false;   // true：kp/kd 比例写 0（仅力矩模式）
    double max_torque = kNoLimit;  // 真实 Nm
    double stop_pos = kNoLimit;
    double vel_limit = kNoLimit;
    double acc_limit = kNoLimit;
  };
  FrameBuilder build_position(PositionCommand c, const char* what);
  void apply_limits(PositionCommand& c, const char* what);  // 位置模式指令统一过一遍软件限值
  void check_feedback_limits(const MotorState& s);          // 收到回复时检查实际位置/力矩是否到达限值
  // 报错节流：同一类报错每秒最多输出一次，避免 50Hz 控制时刷屏
  enum LimitLog { kLogPosCmd, kLogPosReached, kLogTorCmd, kLogTorReached, kLogCount };
  void limit_error(LimitLog kind, const std::string& msg);
  void restore_kp_kd(FrameBuilder& fb);     // 若之前用过运控模式，恢复位置环 Kp/Kd
  std::optional<MotorState> transact(const FrameBuilder& fb);
  double tqe_to_reg(double torque) const;   // 真实力矩 -> 寄存器力矩

  FdcanusbPort& port_;
  MotorConfig cfg_;
  double k_ = 1.0;
  MotorState state_;
  std::optional<FirmwareVersion> version_;
  std::optional<std::pair<float, float>> saved_kp_kd_;  // 运控模式前的位置环 Kp/Kd
  bool kp_kd_dirty_ = false;                            // Kp/Kd 是否已被运控模式改写
  std::chrono::steady_clock::time_point last_limit_log_[kLogCount]{};  // 各类限值报错上次输出的时间
};

}  // namespace ht_fdcan_motor
