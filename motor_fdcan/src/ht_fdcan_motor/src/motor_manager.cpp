#include "ht_fdcan_motor/motor_manager.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace ht_fdcan_motor {

ManagerConfig MotorManager::load_config(rclcpp::Node& node) {
  ManagerConfig cfg;
  cfg.device = node.declare_parameter<std::string>("device", "");
  cfg.require_all_online = node.declare_parameter<bool>("require_all_online", false);
  const bool brs = node.declare_parameter<bool>("brs", true);
  const int timeout_us = node.declare_parameter<int>("timeout_us", 30000);
  const std::string type_name = node.declare_parameter<std::string>("data_type", "int32");
  const std::string default_model = node.declare_parameter<std::string>("default_model", "NONE");
  const auto ids = node.declare_parameter<std::vector<int64_t>>("motor_ids", std::vector<int64_t>{1});
  const auto names = node.declare_parameter<std::vector<std::string>>("motor_names", std::vector<std::string>{});
  const auto models = node.declare_parameter<std::vector<std::string>>("motor_models", std::vector<std::string>{});

  const auto type = parse_data_type(type_name);
  if (!type) throw std::invalid_argument("data_type 只能是 int8/int16/int32/float，当前为 " + type_name);
  if (ids.empty()) throw std::invalid_argument("motor_ids 不能为空");
  if (!names.empty() && names.size() != ids.size())
    throw std::invalid_argument("motor_names 的长度必须与 motor_ids 相同（或留空）");
  if (!models.empty() && models.size() != ids.size())
    throw std::invalid_argument("motor_models 的长度必须与 motor_ids 相同（或留空，全部使用 default_model）");
  if (timeout_us <= 0) throw std::invalid_argument("timeout_us 必须大于 0");

  std::set<int64_t> seen;
  for (size_t i = 0; i < ids.size(); i++) {
    if (ids[i] < 1 || ids[i] > 126) throw std::invalid_argument("电机 ID 必须在 1~126: " + std::to_string(ids[i]));
    if (!seen.insert(ids[i]).second) throw std::invalid_argument("电机 ID 重复: " + std::to_string(ids[i]));
    MotorConfig m;
    m.id = static_cast<uint8_t>(ids[i]);
    m.name = names.empty() ? "" : names[i];
    m.model = models.empty() ? default_model : models[i];
    m.data_type = *type;
    m.brs = brs;
    m.timeout = std::chrono::microseconds(timeout_us);
    if (!torque_factor(m.model)) {
      std::string list;
      for (const auto& s : supported_models()) list += " " + s;
      throw std::invalid_argument("未知电机型号 " + m.model + "，可选:" + list);
    }
    cfg.motors.push_back(m);
  }
  return cfg;
}

bool MotorManager::init(const ManagerConfig& config) {
  motors_.clear();
  online_.clear();
  if (config.motors.empty()) {
    last_error_ = "没有配置电机";
    return false;
  }
  if (!port_.open(config.device)) {
    last_error_ = port_.last_error();
    return false;
  }
  timeout_ = std::chrono::microseconds(0);
  for (const auto& mc : config.motors) {
    motors_.push_back(std::make_unique<HtMotor>(port_, mc));
    timeout_ = std::max(timeout_, mc.timeout);
  }
  std::vector<uint8_t> offline;
  for (auto& m : motors_) {
    if (m->init()) {
      online_.push_back(m->id());
    } else {
      offline.push_back(m->id());
    }
  }
  if (!offline.empty()) {
    last_error_ = "以下电机没有回复:";
    for (auto id : offline) last_error_ += " " + std::to_string(id);
    if (config.require_all_online) return false;
  } else {
    last_error_.clear();
  }
  return true;
}

std::vector<uint8_t> MotorManager::ids() const {
  std::vector<uint8_t> out;
  for (const auto& m : motors_) out.push_back(m->id());
  return out;
}

bool MotorManager::has_motor(uint8_t id) const {
  return std::any_of(motors_.begin(), motors_.end(), [id](const auto& m) { return m->id() == id; });
}

HtMotor& MotorManager::motor(uint8_t id) {
  for (auto& m : motors_) {
    if (m->id() == id) return *m;
  }
  throw std::out_of_range("没有 ID 为 " + std::to_string(id) + " 的电机");
}

HtMotor& MotorManager::motor(const std::string& name) {
  for (auto& m : motors_) {
    if (m->name() == name) return *m;
  }
  throw std::out_of_range("没有名为 " + name + " 的电机");
}

std::vector<HtMotor*> MotorManager::motors() {
  std::vector<HtMotor*> out;
  for (auto& m : motors_) out.push_back(m.get());
  return out;
}

std::map<uint8_t, MotorState> MotorManager::exchange(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands) {
  std::vector<CanFrame> tx;
  std::vector<uint8_t> ids;
  for (const auto& [id, fb] : commands) {
    tx.push_back(motor(id).make_frame(fb));
    ids.push_back(id);
  }
  std::map<uint8_t, MotorState> result;
  for (const auto& r : port_.transact(tx, ids, timeout_)) {
    const uint8_t source = (r.id >> 8) & 0x7F;
    if (has_motor(source)) result[source] = motor(source).decode(r);
  }
  return result;
}

std::map<uint8_t, MotorState> MotorManager::read_all() {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (auto& m : motors_) cmds.emplace_back(m->id(), m->build_query());
  return exchange(cmds);
}

std::map<uint8_t, MotorState> MotorManager::set_vel_all(double vel) {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (auto& m : motors_) cmds.emplace_back(m->id(), m->build_vel(vel));
  return exchange(cmds);
}

std::map<uint8_t, MotorState> MotorManager::set_vel_all(const std::map<uint8_t, double>& vels) {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (const auto& [id, v] : vels) cmds.emplace_back(id, motor(id).build_vel(v));
  return exchange(cmds);
}

std::map<uint8_t, MotorState> MotorManager::stop_all() {
  std::map<uint8_t, MotorState> result;
  for (auto& m : motors_) {
    if (auto s = m->stop()) result[m->id()] = *s;
  }
  return result;
}

std::map<uint8_t, MotorState> MotorManager::brake_all() {
  std::map<uint8_t, MotorState> result;
  for (auto& m : motors_) {
    if (auto s = m->brake()) result[m->id()] = *s;
  }
  return result;
}

MotorMany MotorManager::make_many() { return MotorMany(port_, motors(), timeout_); }

}  // namespace ht_fdcan_motor
