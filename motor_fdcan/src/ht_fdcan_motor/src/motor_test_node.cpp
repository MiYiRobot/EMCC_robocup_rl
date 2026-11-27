// 电机测试节点：演示如何用 MotorManager 初始化电机并做状态读取、速度控制。
//
//   ros2 run ht_fdcan_motor motor_test_node --ros-args --params-file <motors.yaml>
//   test_mode = status：持续读取所有电机状态并打印
//   test_mode = vel   ：所有测试电机以 speed 圈/s 转动 duration 秒，结束（或 Ctrl+C）后自动停止
//   test_mode = stop  ：停止所有电机后退出
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "ht_fdcan_motor/motor_manager.hpp"

using namespace std::chrono_literals;
using ht_fdcan_motor::MotorManager;
using ht_fdcan_motor::MotorState;

class MotorTestNode : public rclcpp::Node {
 public:
  MotorTestNode() : Node("ht_fdcan_motor") {
    // 1. 从参数文件读取电机配置并初始化
    const auto cfg = MotorManager::load_config(*this);
    if (!mgr_.init(cfg)) {
      throw std::runtime_error("电机初始化失败: " + mgr_.last_error());
    }
    RCLCPP_INFO(get_logger(), "已打开调试器 %s", mgr_.port().device().c_str());
    for (auto* m : mgr_.motors()) {
      RCLCPP_INFO(get_logger(), "  %s (ID %d, 型号 %s, k=%.4f): %s", m->name().c_str(), m->id(),
                  m->config().model.c_str(), m->torque_factor(),
                  m->version() ? ("在线，固件 " + m->version()->str()).c_str() : "无回复");
    }
    if (!mgr_.last_error().empty()) RCLCPP_WARN(get_logger(), "%s", mgr_.last_error().c_str());

    // 2. 测试参数
    mode_ = declare_parameter<std::string>("test_mode", "status");
    speed_ = declare_parameter<double>("speed", 0.05);
    duration_ = declare_parameter<double>("duration", 3.0);
    max_speed_ = declare_parameter<double>("max_speed", 0.2);
    print_period_ = declare_parameter<double>("print_period", 0.5);
    const double rate = declare_parameter<double>("rate_hz", 50.0);
    const auto test_ids = declare_parameter<std::vector<int64_t>>("test_ids", std::vector<int64_t>{});
    for (auto id : test_ids) {
      if (!mgr_.has_motor(static_cast<uint8_t>(id)))
        throw std::invalid_argument("test_ids 里的 " + std::to_string(id) + " 不在 motor_ids 中");
      test_ids_.push_back(static_cast<uint8_t>(id));
    }
    if (test_ids_.empty()) test_ids_ = mgr_.online_ids();

    if (mode_ == "stop") {
      stop_motors();
      rclcpp::shutdown();
      return;
    }
    if (mode_ == "vel") {
      if (std::fabs(speed_) > max_speed_) {
        throw std::invalid_argument("speed " + std::to_string(speed_) + " 超过软件限速 max_speed " +
                                    std::to_string(max_speed_) + " 圈/s");
      }
      RCLCPP_INFO(get_logger(), "%zu 个电机以 %.3f 圈/s 转动 %.1f s，Ctrl+C 立即停止", test_ids_.size(), speed_,
                  duration_);
      moving_ = true;
    } else if (mode_ != "status") {
      throw std::invalid_argument("test_mode 只能是 status / vel / stop，当前为 " + mode_);
    }
    start_ = now();
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { on_timer(); });
  }

  /// 停止所有测试电机：先给速度 0 再进入停止模式。节点退出（含 Ctrl+C）时调用。
  void stop_motors() {
    if (moving_) {
      std::map<uint8_t, double> zero;
      for (auto id : test_ids_) zero[id] = 0.0;
      for (int i = 0; i < 5; i++) {
        mgr_.set_vel_all(zero);
        std::this_thread::sleep_for(20ms);  // rclcpp::sleep_for 在 shutdown 后会立即返回
      }
      moving_ = false;
    }
    for (auto id : test_ids_) mgr_.motor(id).stop();
    RCLCPP_INFO(get_logger(), "已停止电机");
  }

  bool moving() const { return moving_; }

 private:
  void on_timer() {
    std::map<uint8_t, MotorState> states;
    if (mode_ == "vel") {
      if ((now() - start_).seconds() >= duration_) {
        timer_->cancel();
        stop_motors();
        rclcpp::shutdown();
        return;
      }
      std::map<uint8_t, double> vels;
      for (auto id : test_ids_) vels[id] = speed_;
      states = mgr_.set_vel_all(vels);  // 指令帧里带了状态查询，回复就是最新状态
    } else {
      states = mgr_.read_all();
    }
    if ((now() - last_print_).seconds() < print_period_) return;
    last_print_ = now();
    for (auto id : test_ids_) {
      auto it = states.find(id);
      if (it == states.end()) {
        RCLCPP_WARN(get_logger(), "电机%d: 本周期无回复", id);
      } else {
        RCLCPP_INFO(get_logger(), "%s", it->second.to_string().c_str());
      }
    }
  }

  MotorManager mgr_;
  std::vector<uint8_t> test_ids_;
  std::string mode_;
  double speed_ = 0, duration_ = 0, max_speed_ = 0, print_period_ = 0.5;
  bool moving_ = false;
  rclcpp::Time start_, last_print_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<MotorTestNode> node;
  try {
    node = std::make_shared<MotorTestNode>();
    if (rclcpp::ok()) rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("ht_fdcan_motor"), "%s", e.what());
    if (node && node->moving()) node->stop_motors();
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  // Ctrl+C 退出 spin 后，电机可能还在转，这里补发停止
  if (node && node->moving()) node->stop_motors();
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
