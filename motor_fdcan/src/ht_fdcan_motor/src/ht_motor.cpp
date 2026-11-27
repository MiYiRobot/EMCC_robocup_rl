#include "ht_fdcan_motor/ht_motor.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace ht_fdcan_motor {

namespace {

struct ModelEntry {
  const char* name;
  double k;
};

// doc「扭矩（Nm）」扭矩系数表；NONE 表示不修正。
constexpr ModelEntry kModels[] = {
    {"M3536_32", 0.458105}, {"M4438_30", 0.5256},   {"M4438_32", 0.485565}, {"M4538_19", 0.493835},
    {"M5043_20", 0.966},    {"M5046_20", 0.533654}, {"M5047_09", 0.547474}, {"M5047_36", 0.803},
    {"M6056_36", 0.677},    {"M7256_35", 0.676524}, {"M60SG_35", 0.7942},   {"M60BM_35", 0.7942},
    {"NONE", 1.0},
};

std::string upper(const std::string& s) {
  std::string out;
  for (unsigned char c : s) out += static_cast<char>(std::toupper(c));
  return out;
}

FirmwareVersion decode_version(uint16_t v) {
  return FirmwareVersion{(v >> 12) & 0xF, (v >> 4) & 0xFF, v & 0xF};
}

}  // namespace

std::optional<double> torque_factor(const std::string& model) {
  const std::string m = upper(model);
  for (const auto& e : kModels) {
    const std::string name = e.name;
    if (m == name || (name[0] == 'M' && m == name.substr(1))) return e.k;
  }
  return std::nullopt;
}

std::vector<std::string> supported_models() {
  std::vector<std::string> out;
  for (const auto& e : kModels) out.emplace_back(e.name);
  return out;
}

std::string FirmwareVersion::str() const {
  return std::to_string(major) + "." + std::to_string(minor) + "." + std::to_string(patch);
}

bool FirmwareVersion::at_least(int ma, int mi, int pa) const {
  if (major != ma) return major > ma;
  if (minor != mi) return minor > mi;
  return patch >= pa;
}

std::string MotorState::to_string() const {
  if (!valid) return "电机" + std::to_string(id) + ": 无回复";
  char buf[256];
  int n = std::snprintf(buf, sizeof(buf), "电机%2d: 模式 %2d(%s) 位置 %+9.5f 圈 速度 %+8.4f 圈/s 力矩 %+7.4f Nm", id,
                        mode, mode_name(mode), position, velocity, torque);
  if (!std::isnan(voltage) && n > 0 && n < static_cast<int>(sizeof(buf))) {
    n += std::snprintf(buf + n, sizeof(buf) - n, " 电压 %.1fV 温度 %.1f℃", voltage, temperature);
  }
  std::string out = buf;
  if (fault != 0) out += "  错误码 " + std::to_string(fault) + ": " + fault_name(fault);
  for (const auto& e : errors) {
    char err[96];
    std::snprintf(err, sizeof(err), "  电机拒绝%s寄存器 0x%03X（错误码 %u）", e.write ? "写" : "读", e.reg, e.code);
    out += err;
  }
  return out;
}

// ============================================================================
// 构造与基础功能
// ============================================================================

HtMotor::HtMotor(FdcanusbPort& port, const MotorConfig& config) : port_(port), cfg_(config) {
  if (cfg_.id < 1 || cfg_.id > 0x7E) {
    throw std::invalid_argument("电机 ID 必须在 1~126 之间: " + std::to_string(cfg_.id));
  }
  const auto k = ht_fdcan_motor::torque_factor(cfg_.model);
  if (!k) throw std::invalid_argument("未知电机型号: " + cfg_.model);
  k_ = *k;
  if (cfg_.name.empty()) cfg_.name = "motor_" + std::to_string(cfg_.id);
  state_.id = cfg_.id;
}

bool HtMotor::init() {
  version_ = read_version();
  if (!version_) return false;
  return read_state().has_value();
}

double HtMotor::tqe_to_reg(double torque) const { return std::isnan(torque) ? torque : torque / k_; }

CanFrame HtMotor::make_frame(const FrameBuilder& fb) const {
  CanFrame f;
  f.id = kReplyFlag | cfg_.id;  // 源地址 0，目的地址 = 电机 ID，要求回复
  f.data = fb.build();
  f.extended = true;            // 读状态必须用扩展帧
  f.fd = true;
  f.brs = cfg_.brs;
  return f;
}

MotorState HtMotor::decode(const CanFrame& reply) {
  ReplyData r;
  parse_reply(reply.id, reply.data.data(), reply.data.size(), r);
  MotorState s;
  s.id = cfg_.id;
  s.valid = true;
  s.stamp = std::chrono::steady_clock::now();
  // 控制指令的回复不带电压/温度时，沿用上一次读到的值
  s.voltage = state_.voltage;
  s.temperature = state_.temperature;
  s.mode = r.mode.value_or(state_.mode);
  s.fault = r.fault.value_or(state_.fault);
  s.position = r.position.value_or(NAN);
  s.velocity = r.velocity.value_or(NAN);
  s.torque = r.torque ? *r.torque * k_ : NAN;
  if (r.voltage) s.voltage = *r.voltage;
  if (r.temperature) s.temperature = *r.temperature;
  s.errors = r.errors;
  state_ = s;
  return s;
}

std::optional<MotorState> HtMotor::transact(const FrameBuilder& fb) {
  const auto replies = port_.transact({make_frame(fb)}, {cfg_.id}, cfg_.timeout);
  if (replies.empty()) return std::nullopt;
  return decode(replies.front());
}

std::optional<CanFrame> HtMotor::send_raw(const std::vector<uint8_t>& data) {
  FrameBuilder fb;
  fb.append(data);
  const auto replies = port_.transact({make_frame(fb)}, {cfg_.id}, cfg_.timeout);
  if (replies.empty()) return std::nullopt;
  decode(replies.front());
  return replies.front();
}

// ============================================================================
// 组帧
// ============================================================================

FrameBuilder HtMotor::build_query() const {
  FrameBuilder fb;
  fb.query_state(cfg_.data_type);
  return fb;
}

FrameBuilder HtMotor::build_mode(uint8_t m) const {
  FrameBuilder fb;
  fb.set_mode(m);
  fb.query_state(cfg_.data_type);
  return fb;
}

void HtMotor::restore_kp_kd(FrameBuilder& fb) {
  if (!kp_kd_dirty_ || !saved_kp_kd_) return;
  fb.write(DataType::Float, reg::kKp, Quantity::Raw, {saved_kp_kd_->first, saved_kp_kd_->second});
  kp_kd_dirty_ = false;
}

FrameBuilder HtMotor::build_position(const PositionCommand& c) {
  const DataType t = cfg_.data_type;
  FrameBuilder fb;
  restore_kp_kd(fb);
  fb.set_mode(mode::kPosition);
  fb.write(t, reg::kPositionCmd, {c.pos, c.vel, tqe_to_reg(c.ff_torque)},
           {Quantity::Position, Quantity::Velocity, Quantity::Torque});
  // 0x23/0x24（kp/kd 比例）只在力矩模式写。真机实测：在速度/位置指令里写这两个寄存器（哪怕写默认值 1.0）
  // 电机就不再转动；不写时固件每收到一条位置模式指令都会自动恢复为 1.0。
  if (c.zero_kp_kd_scale) fb.write(t, reg::kKpScale, Quantity::Scale, {0.0, 0.0});
  fb.write(t, reg::kMaxTorque, {tqe_to_reg(c.max_torque), c.stop_pos}, {Quantity::Torque, Quantity::Position});
  fb.write(t, reg::kVelocityLimit, {c.vel_limit, c.acc_limit}, {Quantity::Velocity, Quantity::Accel});
  fb.query_state(t);
  return fb;
}

FrameBuilder HtMotor::build_dq_volt(double volt) const {
  FrameBuilder fb;
  fb.set_mode(mode::kVoltageDq);
  fb.write(cfg_.data_type, reg::kDVoltageCmd, Quantity::Voltage, {0.0, volt});  // D = 0, Q = volt
  fb.query_state(cfg_.data_type);
  return fb;
}

FrameBuilder HtMotor::build_dq_current(double current) const {
  FrameBuilder fb;
  fb.set_mode(mode::kCurrentDq);
  fb.write(cfg_.data_type, reg::kQCurrentCmd, Quantity::Current, {current, 0.0});  // Q = current, D = 0
  fb.query_state(cfg_.data_type);
  return fb;
}

FrameBuilder HtMotor::build_pos(double pos) {
  PositionCommand c;
  c.pos = pos;
  return build_position(c);
}

FrameBuilder HtMotor::build_vel(double vel) {
  PositionCommand c;
  c.vel = vel;  // 位置不限 + 目标速度 = 匀速转动
  return build_position(c);
}

FrameBuilder HtMotor::build_torque(double torque) {
  PositionCommand c;
  c.ff_torque = torque;
  c.zero_kp_kd_scale = true;  // 关掉位置环和速度环，只剩前馈力矩
  return build_position(c);
}

FrameBuilder HtMotor::build_pos_vel_max_tqe(double pos, double vel, double max_torque) {
  PositionCommand c;
  c.vel = vel;
  c.max_torque = max_torque;
  c.stop_pos = pos;  // 以 vel 匀速运动，到 stop_pos 停住；pos 为 NaN 时一直转
  return build_position(c);
}

FrameBuilder HtMotor::build_pos_velmax_acc(double pos, double vel_max, double acc) {
  PositionCommand c;
  c.pos = pos;
  c.vel_limit = std::fabs(vel_max);
  c.acc_limit = std::fabs(acc);
  return build_position(c);
}

FrameBuilder HtMotor::build_vel_acc(double vel, double acc) {
  PositionCommand c;
  c.vel = vel;
  c.acc_limit = std::fabs(acc);
  return build_position(c);
}

// ============================================================================
// 普通模式控制函数
// ============================================================================

std::optional<MotorState> HtMotor::set_dq_volt(double volt) { return transact(build_dq_volt(volt)); }

std::optional<MotorState> HtMotor::set_dq_current(double current) { return transact(build_dq_current(current)); }

std::optional<MotorState> HtMotor::set_pos(double pos) { return transact(build_pos(pos)); }

std::optional<MotorState> HtMotor::set_vel(double vel) { return transact(build_vel(vel)); }

std::optional<MotorState> HtMotor::set_torque(double torque) { return transact(build_torque(torque)); }

std::optional<MotorState> HtMotor::set_pos_vel(double pos, double vel) {
  return transact(build_pos_vel_max_tqe(pos, vel, kNoLimit));
}

std::optional<MotorState> HtMotor::set_pos_vel_max_tqe(double pos, double vel, double max_torque) {
  return transact(build_pos_vel_max_tqe(pos, vel, max_torque));
}

std::optional<MotorState> HtMotor::set_pos_velmax_acc(double pos, double vel_max, double acc) {
  return transact(build_pos_velmax_acc(pos, vel_max, acc));
}

std::optional<MotorState> HtMotor::set_vel_acc(double vel, double acc) { return transact(build_vel_acc(vel, acc)); }

std::optional<MotorState> HtMotor::set_pos_vel_tqe_kp_kd(double pos, double vel, double torque, double kp, double kd) {
  if (!version_) version_ = read_version();
  if (!version_ || !version_->at_least(4, 6, 0)) {
    std::fprintf(stderr, "[ht_fdcan_motor] 电机%d 固件 %s 不支持运控模式（需要 >= 4.6.0）\n", cfg_.id,
                 version_ ? version_->str().c_str() : "未知");
    return std::nullopt;
  }
  // 第一次进入运控模式前保存位置环 Kp/Kd（float 读 0x2B 起 2 个）
  if (!saved_kp_kd_) {
    FrameBuilder rd;
    rd.read(DataType::Float, reg::kKp, 2);
    const auto replies = port_.transact({make_frame(rd)}, {cfg_.id}, cfg_.timeout);
    ReplyData r;
    if (replies.empty() || !parse_reply(replies[0].id, replies[0].data.data(), replies[0].data.size(), r) || !r.kp ||
        !r.kd) {
      std::fprintf(stderr, "[ht_fdcan_motor] 电机%d 读取 Kp/Kd 失败，未进入运控模式\n", cfg_.id);
      return std::nullopt;
    }
    saved_kp_kd_ = std::make_pair(static_cast<float>(*r.kp), static_cast<float>(*r.kd));
  }
  const DataType t = cfg_.data_type;
  FrameBuilder fb;
  fb.set_mode(mode::kMit);
  fb.write(t, reg::kPositionCmd, {pos, vel, tqe_to_reg(torque)},
           {Quantity::Position, Quantity::Velocity, Quantity::Torque});
  fb.write(t, reg::kKp, Quantity::Pid, {kp / k_, kd / k_});
  fb.query_state(t);
  kp_kd_dirty_ = true;
  auto s = transact(fb);
  // 模式被拒绝时立刻恢复 Kp/Kd，避免影响之后的位置模式
  if (s && std::any_of(s->errors.begin(), s->errors.end(),
                       [](const RegisterError& e) { return e.write && e.reg == reg::kMode; })) {
    FrameBuilder restore;
    restore_kp_kd(restore);
    restore.query_state(t);
    transact(restore);
  }
  return s;
}

std::optional<MotorState> HtMotor::read_state() {
  FrameBuilder fb;
  fb.query_state_full(cfg_.data_type);
  return transact(fb);
}

std::optional<FirmwareVersion> HtMotor::read_version() {
  FrameBuilder fb;
  fb.read(DataType::Int16, reg::kVersion, 1);  // 15 B5 02
  const auto replies = port_.transact({make_frame(fb)}, {cfg_.id}, cfg_.timeout);
  if (replies.empty()) return std::nullopt;
  ReplyData r;
  parse_reply(replies[0].id, replies[0].data.data(), replies[0].data.size(), r);
  if (!r.version) return FirmwareVersion{3, 9, 1};  // 老固件不支持版本寄存器，按例程当作 3.9.1
  version_ = decode_version(*r.version);
  return version_;
}

std::optional<MotorState> HtMotor::stop() {
  FrameBuilder fb;
  restore_kp_kd(fb);
  fb.set_mode(mode::kStop);
  fb.query_state(cfg_.data_type);
  return transact(fb);
}

std::optional<MotorState> HtMotor::brake() {
  FrameBuilder fb;
  restore_kp_kd(fb);
  fb.set_mode(mode::kBrake);
  fb.query_state(cfg_.data_type);
  return transact(fb);
}

bool HtMotor::reset() {
  FrameBuilder fb;
  fb.append(diagnostic_command("d reset\n"));
  saved_kp_kd_.reset();  // 重启后寄存器恢复为 flash 里的值
  kp_kd_dirty_ = false;
  return port_.send(make_frame(fb));
}

}  // namespace ht_fdcan_motor
