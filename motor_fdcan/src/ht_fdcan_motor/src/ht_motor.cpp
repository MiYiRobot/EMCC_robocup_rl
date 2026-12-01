#include "ht_fdcan_motor/ht_motor.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include <rclcpp/logging.hpp>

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
  if (cfg_.name.empty()) cfg_.name = "board" + std::to_string(cfg_.board) + "_motor" + std::to_string(cfg_.id);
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
  check_feedback_limits(s);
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
// 软件限值
// ============================================================================

namespace {
constexpr double kPosReachedEps = 0.01;   // 位置与限值相差 0.01 圈（3.6°）以内视为“到达”，留余量
constexpr double kTorReachedRatio = 0.98; // 实际力矩达到限值的 98% 视为“到达”
std::string fmt(const char* f, double a, double b = 0, double c = 0, double d = 0, double e = 0) {
  char buf[320];
  std::snprintf(buf, sizeof(buf), f, a, b, c, d, e);
  return buf;
}
}  // namespace

void HtMotor::limit_error(LimitLog kind, const std::string& msg) {
  const auto now = std::chrono::steady_clock::now();
  if (now - last_limit_log_[kind] < std::chrono::seconds(1)) return;
  last_limit_log_[kind] = now;
  RCLCPP_ERROR(rclcpp::get_logger("ht_fdcan_motor"), "[%s] %s", cfg_.name.c_str(), msg.c_str());
}

double HtMotor::limit_position_target(double pos, const char* what) {
  const auto& L = cfg_.limits;
  if (!L.pos_limit_enable || std::isnan(pos)) return pos;
  const double out = std::clamp(pos, L.pos_lower, L.pos_upper);
  if (out != pos) {
    limit_error(kLogPosCmd, std::string("[指令被限制] ") + what +
                                fmt(" 的目标位置 %+.4f 圈超出软件限位 [%+.4f, %+.4f]，已改为 %+.4f 圈", pos, L.pos_lower,
                                    L.pos_upper, out) +
                                (std::isnan(state_.position) ? std::string("（电机实际位置未知）")
                                                             : fmt("（电机实际位置 %+.4f 圈）", state_.position)));
  }
  return out;
}

double HtMotor::limit_velocity_command(double vel, const char* what) {
  const auto& L = cfg_.limits;
  if (!L.pos_limit_enable || std::isnan(vel) || std::isnan(state_.position)) return vel;
  const double p = state_.position;
  const bool up = vel > 0 && p >= L.pos_upper - kPosReachedEps;
  const bool low = vel < 0 && p <= L.pos_lower + kPosReachedEps;
  if (up || low) {
    limit_error(kLogPosCmd, std::string("[指令被限制] ") + what + fmt(" 电机实际位置 %+.4f 圈", p) +
                                (up ? "离软件限位上限" : "离软件限位下限") +
                                fmt(" %+.4f 圈不足 %.2f 圈，往外的速度 %+.4f 圈/s 已改为 0", up ? L.pos_upper : L.pos_lower,
                                    kPosReachedEps, vel));
    return 0.0;
  }
  return vel;
}

double HtMotor::limit_torque_command(double torque, const char* what) {
  const auto& L = cfg_.limits;
  if (std::isnan(torque)) return torque;
  double out = torque;
  if (L.tor_limit_enable) {
    out = std::clamp(torque, L.tor_lower, L.tor_upper);
    if (out != torque) {
      limit_error(kLogTorCmd, std::string("[指令被限制] ") + what +
                                  fmt(" 的力矩指令 %+.3f Nm 超出软件限值 [%+.3f, %+.3f]，已改为 %+.3f Nm", torque,
                                      L.tor_lower, L.tor_upper, out));
    }
  }
  // 已经到达位置限值时，不允许继续往外推
  if (L.pos_limit_enable && !std::isnan(state_.position)) {
    const double p = state_.position;
    const bool up = out > 0 && p >= L.pos_upper - kPosReachedEps;
    const bool low = out < 0 && p <= L.pos_lower + kPosReachedEps;
    if (up || low) {
      limit_error(kLogPosCmd, std::string("[指令被限制] ") + what + fmt(" 电机实际位置 %+.4f 圈", p) +
                                  (up ? "离软件限位上限" : "离软件限位下限") +
                                  fmt(" %+.4f 圈不足 %.2f 圈，往外推的力矩 %+.3f Nm 已改为 0",
                                      up ? L.pos_upper : L.pos_lower, kPosReachedEps, out));
      out = 0.0;
    }
  }
  return out;
}

double HtMotor::limit_max_torque(double user_max) const {
  const auto& L = cfg_.limits;
  if (!L.tor_limit_enable) return user_max;
  const double cap = std::min(L.tor_upper, -L.tor_lower);  // 固件最大力矩寄存器是对称的，取较小一侧
  return std::isnan(user_max) ? cap : std::min(std::fabs(user_max), cap);
}

void HtMotor::apply_limits(PositionCommand& c, const char* what) {
  const auto& L = cfg_.limits;
  if (L.pos_limit_enable) {
    if (!std::isnan(c.pos)) {
      // 有位置目标（位置模式、梯形控制）：直接限制目标
      c.pos = limit_position_target(c.pos, what);
    } else if (c.zero_kp_kd_scale) {
      // 力矩模式：在 limit_torque_command 里处理
    } else if (c.vel != 0.0) {
      // 速度类指令：让电机在限值处停住
      const double limit = c.vel > 0 ? L.pos_upper : L.pos_lower;
      const double v = limit_velocity_command(c.vel, what);
      if (v == 0.0) {
        // 已经到达/超出限值：以限值为目标、以原指令速度（至少 0.05 圈/s）梯形运动拉回，
        // 避免位置模式不限速时全速冲回去
        const double back_speed = std::max(std::fabs(c.vel), 0.05);
        c.pos = limit;
        c.vel = 0.0;
        c.stop_pos = kNoLimit;
        c.vel_limit = std::isnan(c.vel_limit) ? back_speed : std::min(c.vel_limit, back_speed);
        if (std::isnan(c.acc_limit)) c.acc_limit = 1.0;
      } else if (!std::isnan(c.vel_limit) || !std::isnan(c.acc_limit)) {
        // 带速度/加速度限制时固件不允许同时用 stop_position（会报错误码 45），
        // 改成以 |vel| 为最大速度、梯形运动到限值，效果等同于“匀速转到限值处减速停住”
        c.pos = limit;
        c.vel_limit = std::fabs(c.vel);
        c.vel = 0.0;
        c.stop_pos = kNoLimit;
      } else {
        // 普通速度指令：用固件的 stop_position 在限值处停住（实时生效，不依赖主机控制频率）
        c.stop_pos = std::isnan(c.stop_pos) ? limit : limit_position_target(c.stop_pos, what);
        if (c.vel > 0) c.stop_pos = std::min(c.stop_pos, L.pos_upper);
        else c.stop_pos = std::max(c.stop_pos, L.pos_lower);
      }
    }
    if (!std::isnan(c.stop_pos)) c.stop_pos = limit_position_target(c.stop_pos, what);
  }
  // 前馈力矩：精确的非对称限制 + 位置限值方向检查
  c.ff_torque = limit_torque_command(c.ff_torque, what);
  if (L.tor_limit_enable) {
    if (c.zero_kp_kd_scale) {
      // 力矩模式：输出就是前馈力矩，最大力矩取前馈方向那一侧的限值，保证非对称限值也能用到上限
      c.max_torque = c.ff_torque >= 0 ? L.tor_upper : -L.tor_lower;
    } else {
      c.max_torque = limit_max_torque(c.max_torque);
    }
  }
}

void HtMotor::check_feedback_limits(const MotorState& s) {
  const auto& L = cfg_.limits;
  if (L.pos_limit_enable && !std::isnan(s.position)) {
    const bool up = s.position >= L.pos_upper - kPosReachedEps;
    const bool low = !up && s.position <= L.pos_lower + kPosReachedEps;
    if (up || low) {
      const double bound = up ? L.pos_upper : L.pos_lower;
      const double gap = up ? L.pos_upper - s.position : s.position - L.pos_lower;  // > 0 还没到，< 0 已超出
      limit_error(kLogPosReached,
                  fmt("[实际到达限位] 电机实际位置 %+.4f 圈，", s.position) + (up ? "软件限位上限" : "软件限位下限") +
                      fmt(" %+.4f 圈，", bound) +
                      (gap < 0 ? fmt("已超出 %.4f 圈", -gap)
                               : fmt("还差 %.4f 圈（在余量 %.2f 圈内，视为已到达）", gap, kPosReachedEps)));
    }
  }
  if (L.tor_limit_enable && !std::isnan(s.torque)) {
    if (L.tor_upper > 0 && s.torque >= L.tor_upper * kTorReachedRatio) {
      limit_error(kLogTorReached, fmt("[实际到达限值] 电机实际力矩 %+.3f Nm，软件力矩上限 %+.3f Nm", s.torque, L.tor_upper));
    } else if (L.tor_lower < 0 && s.torque <= L.tor_lower * kTorReachedRatio) {
      limit_error(kLogTorReached, fmt("[实际到达限值] 电机实际力矩 %+.3f Nm，软件力矩下限 %+.3f Nm", s.torque, L.tor_lower));
    }
  }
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

FrameBuilder HtMotor::build_position(PositionCommand c, const char* what) {
  apply_limits(c, what);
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

FrameBuilder HtMotor::build_dq_volt(double volt) {
  // DQ 模式没有力矩/位置闭环，只做位置限值的方向检查（到达限值后禁止继续往外）
  volt = limit_velocity_command(volt, "DQ电压");
  FrameBuilder fb;
  fb.set_mode(mode::kVoltageDq);
  fb.write(cfg_.data_type, reg::kDVoltageCmd, Quantity::Voltage, {0.0, volt});  // D = 0, Q = volt
  fb.query_state(cfg_.data_type);
  return fb;
}

FrameBuilder HtMotor::build_dq_current(double current) {
  current = limit_velocity_command(current, "DQ电流");
  FrameBuilder fb;
  fb.set_mode(mode::kCurrentDq);
  fb.write(cfg_.data_type, reg::kQCurrentCmd, Quantity::Current, {current, 0.0});  // Q = current, D = 0
  fb.query_state(cfg_.data_type);
  return fb;
}

FrameBuilder HtMotor::build_pos(double pos) {
  PositionCommand c;
  c.pos = pos;
  return build_position(c, "位置模式");
}

FrameBuilder HtMotor::build_vel(double vel) {
  PositionCommand c;
  c.vel = vel;  // 位置不限 + 目标速度 = 匀速转动
  return build_position(c, "速度模式");
}

FrameBuilder HtMotor::build_torque(double torque) {
  PositionCommand c;
  c.ff_torque = torque;
  c.zero_kp_kd_scale = true;  // 关掉位置环和速度环，只剩前馈力矩
  return build_position(c, "力矩模式");
}

FrameBuilder HtMotor::build_pos_vel_max_tqe(double pos, double vel, double max_torque) {
  PositionCommand c;
  c.vel = vel;
  c.max_torque = max_torque;
  c.stop_pos = pos;  // 以 vel 匀速运动，到 stop_pos 停住；pos 为 NaN 时一直转
  return build_position(c, "位置速度最大力矩");
}

FrameBuilder HtMotor::build_pos_velmax_acc(double pos, double vel_max, double acc) {
  PositionCommand c;
  c.pos = pos;
  c.vel_limit = std::fabs(vel_max);
  c.acc_limit = std::fabs(acc);
  return build_position(c, "梯形控制");
}

FrameBuilder HtMotor::build_vel_acc(double vel, double acc) {
  PositionCommand c;
  c.vel = vel;
  c.acc_limit = std::fabs(acc);
  return build_position(c, "速度加速度");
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
  // CAN 文档写运控需要固件 >= 4.6.0，但 FDCAN 下实测 4.5.3 也支持（2026-11-27），所以这里不按版本拦截；
  // 固件不支持时电机会拒绝写模式寄存器，下面会检测到并恢复 Kp/Kd。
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
  // 软件限值：位置目标限幅；到达位置限值时禁止继续往外的速度；
  // 力矩限值按上一次反馈估算总输出 kp·Δpos + kd·Δvel + tqe，超出时减小前馈力矩
  pos = limit_position_target(pos, "运控模式");
  vel = limit_velocity_command(vel, "运控模式");
  torque = limit_torque_command(torque, "运控模式");
  const auto& L = cfg_.limits;
  if (L.tor_limit_enable && !std::isnan(state_.position) && !std::isnan(state_.velocity)) {
    const double p_err = std::isnan(pos) ? 0.0 : pos - state_.position;
    const double est = kp * p_err + kd * (vel - state_.velocity) + torque;
    const double lim = std::clamp(est, L.tor_lower, L.tor_upper);
    if (lim != est) {
      const double adj = torque + (lim - est);
      limit_error(kLogTorCmd, fmt("[指令被限制] 运控模式 按上次反馈估算的输出力矩 %+.3f Nm 超出软件限值 [%+.3f, %+.3f]，"
                                  "前馈力矩由 %+.3f 改为 %+.3f Nm",
                                  est, L.tor_lower, L.tor_upper, torque, adj));
      torque = adj;
    }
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
