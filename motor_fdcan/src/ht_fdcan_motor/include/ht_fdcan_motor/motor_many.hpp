// 一拖多控制模式（对应 doc/1.2 第三章「一拖多控制模式 motor_many.c」）。
//
// 原理：一帧 FD 数据里按电机 ID 顺序依次放每个电机的 int16 数据，最后 2 字节为状态查询指令（17 01）；
// CAN ID 的低 8 位（>= 0x80）决定控制模式，所以同一次发送里所有电机的模式相同。
// 用法：先调用若干个 xxx(id, ...) 写入缓存，再调用 send() 一次发出。
// 注意：数据类型固定为 int16，位置量程只有 ±3.2 圈。
#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "ht_fdcan_motor/fdcanusb_port.hpp"
#include "ht_fdcan_motor/ht_motor.hpp"

namespace ht_fdcan_motor {

class MotorMany {
 public:
  /**
   * @brief 构造一拖多控制器。
   * @param port   已打开的调试器端口
   * @param motors 参与一拖多的电机（用于确定 ID 范围、扭矩系数、BRS 设置和更新状态），按 ID 排列
   * @param timeout 等待所有回复的超时时间
   */
  MotorMany(FdcanusbPort& port, std::vector<HtMotor*> motors,
            std::chrono::microseconds timeout = std::chrono::microseconds(30000));

  /// DQ 电压模式：Q 相电压（V）。
  void dq_volt(uint8_t id, double volt);
  /// DQ 电流模式：Q 相电流（A）。
  void dq_current(uint8_t id, double current);
  /// 位置模式：目标位置（圈），运动激烈，一般不建议使用。
  void pos(uint8_t id, double pos);
  /// 速度模式：目标速度（圈/s）。
  void vel(uint8_t id, double vel);
  /// 力矩模式：目标力矩（Nm）。
  void tqe(uint8_t id, double torque);
  /// 位置、速度模式：目标位置（圈）、速度（圈/s）。
  void pos_vel(uint8_t id, double pos, double vel);
  /// 位置、速度、最大力矩模式：目标位置（圈）、速度（圈/s）、最大力矩（Nm）。
  void pos_vel_max_tqe(uint8_t id, double pos, double vel, double max_torque);
  /// 位置、速度、加速度模式（梯形控制）：目标位置（圈）、最大速度（圈/s）、加速度（圈/s²）。
  void pos_vel_acc(uint8_t id, double pos, double vel, double acc);
  /// 运控模式（MIT，推荐的 _2 版本）：位置（圈）、速度（圈/s）、前馈力矩（Nm）、kp、kd。
  void pos_vel_tqe_kp_kd_2(uint8_t id, double pos, double vel, double torque, double kp, double kd);

  /**
   * @brief 把缓存里的指令一次发出，并收集各电机的状态回复（同时更新各 HtMotor::state()）。
   * @return key 为电机 ID，只包含有回复的电机
   */
  std::map<uint8_t, MotorState> send();

  /**
   * @brief send() 的前半段：只发出，不等回复。多块板并行时先对每块板的 MotorMany 调 send_begin()，
   *        再逐个调 send_finish()，总耗时约等于最慢的一块板。
   * @return 写入串口成功返回 true
   */
  bool send_begin();
  /// send() 的后半段：收集回复（同时更新各 HtMotor::state()）。
  std::map<uint8_t, MotorState> send_finish();

  /// 组好的 CAN 帧（调试用，不发送）。
  std::vector<CanFrame> frames() const;

 private:
  void select_mode(uint8_t many_mode);
  void put(uint8_t id, const std::vector<int16_t>& values);
  HtMotor* find(uint8_t id) const;  // 按 ID 找参与一拖多的电机（用于软件限值）
  double k(uint8_t id) const;
  size_t slot_words() const;  // 每个电机占用的 int16 个数

  FdcanusbPort& port_;
  std::vector<HtMotor*> motors_;
  int max_id_ = 0;
  std::chrono::microseconds timeout_;
  uint8_t mode_ = 0;            // 当前一拖多模式（CAN ID 低 8 位），0 = 未设置
  std::vector<int16_t> slots_;  // 按 ID 顺序排列的电机数据
};

}  // namespace ht_fdcan_motor
