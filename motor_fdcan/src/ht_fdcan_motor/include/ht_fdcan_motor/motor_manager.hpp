// 电机管理器：打开调试器、按配置创建并初始化所有电机，提供多电机同步收发。
//
// 典型用法：
//   ht_fdcan_motor::MotorManager mgr;
//   mgr.init(ht_fdcan_motor::MotorManager::load_config(node));  // 从 ROS 参数读配置
//   mgr.motor(1).set_vel(0.1);                                  // 单个电机
//   mgr.set_vel_all(0.1);                                       // 所有电机一起
//   mgr.stop_all();
#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ht_fdcan_motor/fdcanusb_port.hpp"
#include "ht_fdcan_motor/ht_motor.hpp"
#include "ht_fdcan_motor/motor_many.hpp"

namespace rclcpp {
class Node;
}

namespace ht_fdcan_motor {

/// 管理器配置。
struct ManagerConfig {
  std::string device;               // 串口路径，空 = 自动查找 fdcanusb
  std::vector<MotorConfig> motors;  // 所有电机
  bool require_all_online = false;  // true：有电机不在线时 init() 失败
};

class MotorManager {
 public:
  MotorManager() = default;
  ~MotorManager() = default;
  MotorManager(const MotorManager&) = delete;
  MotorManager& operator=(const MotorManager&) = delete;

  /**
   * @brief 从 ROS 节点参数读取配置（参数含义见 config/motors.yaml）。会在节点上声明这些参数。
   * @throws std::invalid_argument 参数不合法（例如 motor_ids 为空、型号未知、数组长度不一致）
   */
  static ManagerConfig load_config(rclcpp::Node& node);

  /**
   * @brief 初始化：打开串口，创建电机对象，读取每个电机的固件版本和状态。
   * @return 串口打开成功且（require_all_online 时）所有电机在线返回 true；失败原因见 last_error()
   */
  bool init(const ManagerConfig& config);

  /// 最近一次错误说明。
  const std::string& last_error() const { return last_error_; }

  /// 调试器端口（进阶用法）。
  FdcanusbPort& port() { return port_; }

  /// 所有电机 ID（按配置顺序）。
  std::vector<uint8_t> ids() const;

  /// init() 时有回复的电机 ID。
  const std::vector<uint8_t>& online_ids() const { return online_; }

  /// 是否有这个 ID 的电机。
  bool has_motor(uint8_t id) const;

  /// 按 ID 取电机；不存在时抛出 std::out_of_range。
  HtMotor& motor(uint8_t id);

  /// 按名字取电机；不存在时抛出 std::out_of_range。
  HtMotor& motor(const std::string& name);

  /// 所有电机（按配置顺序）。
  std::vector<HtMotor*> motors();

  /**
   * @brief 多电机同步收发：把每个电机的指令连续发出，再一次性收回复（6 个电机约 3ms）。
   * @param commands (电机 ID, 用 HtMotor::build_xxx() 组好的帧)
   * @return key 为电机 ID，只包含有回复的电机
   */
  std::map<uint8_t, MotorState> exchange(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands);

  /// 读取所有电机的位置/速度/力矩/模式/错误码。
  std::map<uint8_t, MotorState> read_all();

  /// 所有电机以同一速度转动（圈/s）。
  std::map<uint8_t, MotorState> set_vel_all(double vel);

  /// 每个电机各自的速度（key 为电机 ID，单位 圈/s）。
  std::map<uint8_t, MotorState> set_vel_all(const std::map<uint8_t, double>& vels);

  /// 所有电机进入停止模式（三相悬空）。
  std::map<uint8_t, MotorState> stop_all();

  /// 所有电机进入刹车模式。
  std::map<uint8_t, MotorState> brake_all();

  /// 创建一个包含所有电机的一拖多控制器。
  MotorMany make_many();

 private:
  FdcanusbPort port_;
  std::vector<std::unique_ptr<HtMotor>> motors_;
  std::vector<uint8_t> online_;
  std::chrono::microseconds timeout_{30000};
  std::string last_error_;
};

}  // namespace ht_fdcan_motor
