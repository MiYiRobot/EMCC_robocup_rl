// 电机管理器：按参数文件打开一个或多个调试器（CAN 板），创建并初始化每块板上的电机，提供多电机同步收发。
//
// 参数文件结构（详见 config/motors.yaml）：
//   CANboard_num: 1
//   board1:
//     device: ""          # 不写/空 = 自动分配检测到的调试器
//     motor_num: 6        # 不写 = 以下面配置的电机数为准；电机也没配置时自动扫描
//     motor:
//       motor1: {id: 1, type: "M4538_19"}
//
// 典型用法：
//   ht_fdcan_motor::MotorManager mgr;
//   mgr.init(ht_fdcan_motor::MotorManager::load_config(node));
//   mgr.motor("board1_motor1").set_vel(0.1);   // 按名字取电机
//   mgr.motor(1, 2).set_vel(0.1);              // 按（板号, 电机 ID）取电机
//   mgr.board(1).set_vel_all(0.1);             // 1 号板上所有电机
//   mgr.stop_all();                            // 所有板的所有电机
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

/// 一块 CAN 板（一个调试器）的配置。
struct BoardConfig {
  int index = 1;                    // 板号，对应参数里的 board<index>
  std::string device;               // 串口路径，空 = 自动分配
  std::optional<int> motor_num;     // 期望的电机数量，空 = 不检查
  std::vector<MotorConfig> motors;  // 电机配置，空 = 上电后自动扫描
  // 自动扫描到的电机使用以下默认值
  std::string default_type = "NONE";
  DataType data_type = DataType::Int32;
  bool brs = true;
  std::chrono::microseconds timeout{30000};
};

/// 管理器配置。
struct ManagerConfig {
  std::optional<int> board_num;     // CANboard_num，空 = 由 board 配置或检测到的调试器数量决定
  std::vector<BoardConfig> boards;  // 空 = 按检测到的调试器自动创建
  BoardConfig board_defaults;       // 自动创建的板使用的默认值
  bool require_all_online = false;  // true：配置的电机有不在线的就 init() 失败
  int scan_max_id = 32;             // 自动扫描电机时扫描的 ID 范围 1~scan_max_id
};

/// 一块 CAN 板：一个调试器 + 挂在它上面的电机。同一块板上的电机 ID 不能重复，不同板之间可以重复。
class CanBoard {
 public:
  CanBoard(int index, std::chrono::microseconds timeout) : index_(index), timeout_(timeout) {}
  CanBoard(const CanBoard&) = delete;
  CanBoard& operator=(const CanBoard&) = delete;

  /// 板号（参数里 board<index> 的 index）。
  int index() const { return index_; }
  /// 实际使用的串口路径。
  const std::string& device() const { return port_.device(); }
  /// 调试器端口（进阶用法）。
  FdcanusbPort& port() { return port_; }

  /// 本板所有电机（按配置顺序）。
  std::vector<HtMotor*> motors();
  /// 本板所有电机 ID。
  std::vector<uint8_t> ids() const;
  /// 初始化时有回复的电机 ID。
  const std::vector<uint8_t>& online_ids() const { return online_; }
  /// 本板是否有这个 ID 的电机。
  bool has_motor(uint8_t id) const;
  /// 按 ID 取本板电机；不存在时抛出 std::out_of_range。
  HtMotor& motor(uint8_t id);

  /**
   * @brief 同步收发：把每个电机的指令连续发出，再一次性收回复（6 个电机约 3~13ms）。
   * @param commands (电机 ID, 用 HtMotor::build_xxx() 组好的帧)
   * @return key 为电机 ID，只包含有回复的电机
   */
  std::map<uint8_t, MotorState> exchange(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands);
  /// exchange 的前半段：只发出，返回期望回复的电机 ID（多块板并行收发用，见 FdcanusbPort::begin）。
  std::vector<uint8_t> exchange_begin(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands);
  /// exchange 的后半段：收集 ids 的回复。
  std::map<uint8_t, MotorState> exchange_finish(const std::vector<uint8_t>& ids);
  /// 读取本板所有电机状态。
  std::map<uint8_t, MotorState> read_all();
  /// 本板所有电机以同一速度转动（圈/s）。
  std::map<uint8_t, MotorState> set_vel_all(double vel);
  /// 本板每个电机各自的速度（key 为电机 ID，圈/s）。
  std::map<uint8_t, MotorState> set_vel_all(const std::map<uint8_t, double>& vels);
  /// 本板所有电机停止。
  std::map<uint8_t, MotorState> stop_all();
  /// 本板所有电机刹车。
  std::map<uint8_t, MotorState> brake_all();
  /// 创建包含本板所有电机的一拖多控制器。
  MotorMany make_many();

  /**
   * @brief 扫描 ID 1~max_id，返回有回复的电机 ID（只读，不会让电机动）。
   * @param max_id 最大 ID（<= 126）
   */
  std::vector<uint8_t> scan(int max_id);

 private:
  friend class MotorManager;
  int index_;
  std::chrono::microseconds timeout_;
  FdcanusbPort port_;
  std::vector<std::unique_ptr<HtMotor>> motors_;
  std::vector<uint8_t> online_;
};

class MotorManager {
 public:
  MotorManager() = default;
  MotorManager(const MotorManager&) = delete;
  MotorManager& operator=(const MotorManager&) = delete;

  /**
   * @brief 从 ROS 节点参数读取配置（参数结构见 config/motors.yaml），只解析参数，不访问硬件。
   * @throws std::invalid_argument 参数不合法，例如板/电机数量与配置不符、ID 重复、型号未知、参数名拼错
   */
  static ManagerConfig load_config(rclcpp::Node& node);

  /**
   * @brief 初始化：检测调试器并分配串口，打开每块板，配置或自动扫描电机，读取固件版本和状态。
   * @return 成功返回 true；失败原因见 last_error()。不影响运行的问题（如部分电机离线）见 warnings()
   */
  bool init(const ManagerConfig& config);

  /// 最近一次错误说明。
  const std::string& last_error() const { return last_error_; }
  /// init() 过程中产生的警告（例如自动分配了串口、电机离线）。
  const std::vector<std::string>& warnings() const { return warnings_; }

  /// 板的数量。
  size_t board_num() const { return boards_.size(); }
  /// 按板号（从 1 开始，对应 board1、board2...）取板；不存在时抛出 std::out_of_range。
  CanBoard& board(int index);
  /// 所有板。
  std::vector<CanBoard*> boards();

  /// 按名字取电机；不存在时抛出 std::out_of_range。
  HtMotor& motor(const std::string& name);
  /// 按（板号, 电机 ID）取电机；不存在时抛出 std::out_of_range。
  HtMotor& motor(int board, uint8_t id);
  /// 按电机 ID 取电机，只在该 ID 在所有板中唯一时可用，否则抛出 std::out_of_range。
  HtMotor& motor(uint8_t id);
  /// 是否有这个名字的电机。
  bool has_motor(const std::string& name) const;
  /// 所有电机（按板号、配置顺序）。
  std::vector<HtMotor*> motors();
  /// 初始化时有回复的电机名字。
  std::vector<std::string> online_names() const;

  /**
   * @brief 多电机同步收发，可以跨板；各板依次收发。
   * @param commands (电机名字, 用 HtMotor::build_xxx() 组好的帧)
   * @return key 为电机名字，只包含有回复的电机
   */
  std::map<std::string, MotorState> exchange(const std::vector<std::pair<std::string, FrameBuilder>>& commands);
  /// 读取所有电机状态（key 为电机名字）。
  std::map<std::string, MotorState> read_all();
  /// 所有电机以同一速度转动（圈/s）。
  std::map<std::string, MotorState> set_vel_all(double vel);
  /// 每个电机各自的速度（key 为电机名字，圈/s）。
  std::map<std::string, MotorState> set_vel_all(const std::map<std::string, double>& vels);
  /// 所有电机停止。
  std::map<std::string, MotorState> stop_all();
  /// 所有电机刹车。
  std::map<std::string, MotorState> brake_all();

 private:
  bool fail(const std::string& msg);
  std::map<std::string, MotorState> by_name(int board, const std::map<uint8_t, MotorState>& states);

  std::vector<std::unique_ptr<CanBoard>> boards_;
  std::string last_error_;
  std::vector<std::string> warnings_;
};

}  // namespace ht_fdcan_motor
