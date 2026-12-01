#include "ht_fdcan_motor/motor_many.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ht_fdcan_motor {

namespace {

// 一拖多模式编号（CAN ID 低 8 位），来自高擎例程 motor_many.c。
namespace many {
constexpr uint8_t kPosition = 0x80;
constexpr uint8_t kVelocity = 0x81;
constexpr uint8_t kTorque = 0x82;
constexpr uint8_t kVoltage = 0x83;
constexpr uint8_t kCurrent = 0x84;
constexpr uint8_t kPosVelTqe = 0x90;
constexpr uint8_t kPosVelAcc = 0xAD;
constexpr uint8_t kPosVelTqeKpKd2 = 0xB0;
}  // namespace many

constexpr int16_t kI16NoLimit = std::numeric_limits<int16_t>::min();  // 0x8000

// 物理量 -> int16 计数，NaN 编码为 0x8000，并限幅避免溢出。
int16_t to_i16(double value, Quantity q) {
  if (std::isnan(value)) return kI16NoLimit;
  const double scaled = std::round(value * counts_per_unit(q, DataType::Int16));
  return static_cast<int16_t>(std::clamp(scaled, -32767.0, 32767.0));
}

}  // namespace

MotorMany::MotorMany(FdcanusbPort& port, std::vector<HtMotor*> motors, std::chrono::microseconds timeout)
    : port_(port), motors_(std::move(motors)), timeout_(timeout) {
  for (auto* m : motors_) max_id_ = std::max<int>(max_id_, m->id());
}

HtMotor* MotorMany::find(uint8_t id) const {
  for (auto* m : motors_) {
    if (m->id() == id) return m;
  }
  return nullptr;
}

double MotorMany::k(uint8_t id) const {
  for (auto* m : motors_) {
    if (m->id() == id) return m->torque_factor();
  }
  return 1.0;
}

size_t MotorMany::slot_words() const {
  switch (mode_) {
    case many::kPosVelTqe:
    case many::kPosVelAcc: return 3;
    case many::kPosVelTqeKpKd2: return 5;
    case 0: return 0;
    default: return 1;
  }
}

void MotorMany::select_mode(uint8_t m) {
  if (mode_ == m) return;
  // 切换模式时清空缓存：位置默认“无限制”，其余为 0（与例程一致）
  mode_ = m;
  const size_t per = slot_words();
  slots_.assign(per * static_cast<size_t>(max_id_), 0);
  const bool first_is_pos =
      m == many::kPosition || m == many::kPosVelTqe || m == many::kPosVelAcc || m == many::kPosVelTqeKpKd2;
  if (first_is_pos) {
    for (size_t i = 0; i < slots_.size(); i += per) slots_[i] = kI16NoLimit;
  }
}

void MotorMany::put(uint8_t id, const std::vector<int16_t>& values) {
  if (id < 1 || id > max_id_) return;
  size_t i = (id - 1) * slot_words();
  for (int16_t v : values) slots_[i++] = v;
}

void MotorMany::dq_volt(uint8_t id, double volt) {
  select_mode(many::kVoltage);
  put(id, {to_i16(volt, Quantity::Voltage)});
}

void MotorMany::dq_current(uint8_t id, double current) {
  select_mode(many::kCurrent);
  put(id, {to_i16(current, Quantity::Current)});
}

// 以下各函数先经过对应电机的软件限值（HtMotor::limit_xxx），再写入缓存
void MotorMany::pos(uint8_t id, double p) {
  if (auto* m = find(id)) p = m->limit_position_target(p, "一拖多位置");
  select_mode(many::kPosition);
  put(id, {to_i16(p, Quantity::Position)});
}

void MotorMany::vel(uint8_t id, double v) {
  if (auto* m = find(id)) v = m->limit_velocity_command(v, "一拖多速度");
  select_mode(many::kVelocity);
  put(id, {to_i16(v, Quantity::Velocity)});
}

void MotorMany::tqe(uint8_t id, double torque) {
  if (auto* m = find(id)) torque = m->limit_torque_command(torque, "一拖多力矩");
  select_mode(many::kTorque);
  put(id, {to_i16(torque / k(id), Quantity::Torque)});
}

void MotorMany::pos_vel(uint8_t id, double p, double v) {
  pos_vel_max_tqe(id, p, v, std::nan(""));
}

void MotorMany::pos_vel_max_tqe(uint8_t id, double p, double v, double max_torque) {
  if (auto* m = find(id)) {
    p = m->limit_position_target(p, "一拖多位置速度");
    max_torque = m->limit_max_torque(max_torque);
  }
  select_mode(many::kPosVelTqe);
  put(id, {to_i16(p, Quantity::Position), to_i16(v, Quantity::Velocity), to_i16(max_torque / k(id), Quantity::Torque)});
}

void MotorMany::pos_vel_acc(uint8_t id, double p, double v, double acc) {
  if (auto* m = find(id)) p = m->limit_position_target(p, "一拖多梯形");
  select_mode(many::kPosVelAcc);
  put(id, {to_i16(p, Quantity::Position), to_i16(v, Quantity::Velocity), to_i16(acc, Quantity::Accel)});
}

void MotorMany::pos_vel_tqe_kp_kd_2(uint8_t id, double p, double v, double torque, double kp, double kd) {
  if (auto* m = find(id)) {
    p = m->limit_position_target(p, "一拖多运控");
    v = m->limit_velocity_command(v, "一拖多运控");
    torque = m->limit_torque_command(torque, "一拖多运控");
  }
  select_mode(many::kPosVelTqeKpKd2);
  const double kk = k(id);
  put(id, {to_i16(p, Quantity::Position), to_i16(v, Quantity::Velocity), to_i16(torque / kk, Quantity::Torque),
           to_i16(kp / kk, Quantity::Pid), to_i16(kd / kk, Quantity::Pid)});
}

std::vector<CanFrame> MotorMany::frames() const {
  std::vector<CanFrame> out;
  if (mode_ == 0) return out;
  std::vector<uint8_t> bytes;
  for (int16_t v : slots_) {
    bytes.push_back(static_cast<uint8_t>(v & 0xFF));
    bytes.push_back(static_cast<uint8_t>((static_cast<uint16_t>(v) >> 8) & 0xFF));
  }
  const bool brs = motors_.empty() || motors_.front()->config().brs;
  // 一帧最多 64 字节，留 2 字节给查询指令；放不下时拆成多帧，后续帧的模式号 +1（与例程一致）。
  // 60 字节正好是每台电机数据长度（2/6/10 字节）的整数倍，所以每帧都对应一段完整的 ID 区间。
  constexpr size_t kMaxChunk = 60;
  const size_t slot_bytes = slot_words() * 2;
  size_t offset = 0;
  uint8_t id_low = mode_;
  while (offset < bytes.size()) {
    const size_t chunk = std::min(kMaxChunk, bytes.size() - offset);
    // 这一帧覆盖 ID [first, last]；里面没有本控制器的电机就不发（例如第二块板 ID 从 7 开始，
    // 0x80B0 那一帧只是 ID 1~6 的占位）。模式号照样 +1，保证后面的帧位置不变。
    const int first = static_cast<int>(offset / slot_bytes) + 1;
    const int last = static_cast<int>((offset + chunk) / slot_bytes);
    const bool used = std::any_of(motors_.begin(), motors_.end(),
                                  [&](const HtMotor* m) { return m->id() >= first && m->id() <= last; });
    if (!used) {
      offset += chunk;
      id_low++;
      continue;
    }
    const size_t len = round_up_fd_len(chunk + 2);
    CanFrame f;
    f.id = kReplyFlag | id_low;
    f.extended = true;
    f.fd = true;
    f.brs = brs;
    f.data.assign(len, 0x00);  // 中间的占位字节为 0
    std::copy(bytes.begin() + offset, bytes.begin() + offset + chunk, f.data.begin());
    f.data[len - 2] = 0x17;    // 最后 2 字节：查询位置/速度/力矩
    f.data[len - 1] = 0x01;
    out.push_back(std::move(f));
    offset += chunk;
    id_low++;
  }
  return out;
}

std::map<uint8_t, MotorState> MotorMany::send() {
  if (!send_begin()) return {};
  return send_finish();
}

bool MotorMany::send_begin() {
  const auto tx = frames();
  if (tx.empty()) return false;
  return port_.begin(tx);
}

std::map<uint8_t, MotorState> MotorMany::send_finish() {
  std::map<uint8_t, MotorState> result;
  std::vector<uint8_t> ids;
  for (auto* m : motors_) ids.push_back(m->id());
  for (const auto& r : port_.finish(ids, timeout_)) {
    const uint8_t source = (r.id >> 8) & 0x7F;
    for (auto* m : motors_) {
      if (m->id() == source) {
        result[source] = m->decode(r);
        break;
      }
    }
  }
  return result;
}

}  // namespace ht_fdcan_motor
