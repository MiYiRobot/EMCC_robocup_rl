// 遥控器测试 13 个电机：订阅 /gamepad（gamepad_driver/msg/Gamepad），用一拖多运控（MIT）模式控制。
//
//   ros2 run ht_fdcan_motor gamepad_motor_test_node --ros-args
//     --params-file src/ht_fdcan_motor/config/robocup_motor.yaml
//     --params-file src/ht_fdcan_motor/config/gamepad_motor_test.yaml
//   另开一个终端发布遥控器数据：ros2 launch gamepad_driver gamepad_test.launch.py
//
// 按键（都按“按下那一下”触发，按住不会重复）：
//   Y          使能 / 失能。使能时先读一遍所有电机；失能时所有电机停止（三相悬空）
//   B          切换控制哪条腿：右腿（ID 1~6）-> 左腿（ID 7~12）-> 双腿 -> 右腿 ...；选中腰部时无效
//   X / A      选下一个 / 上一个关节：ankle_roll -> ankle_pitch -> knee -> hip_yaw -> hip_roll -> hip_pitch -> waist_yaw，循环
//   十字键上/下 速度档 +0.01 / -0.01 圈/s，范围 [teleop_speed_min, teleop_speed_max]
//   左摇杆上下 往前推：选中的电机以 +速度档 转动；往后推：-速度档；松开：速度 0。推多少都是同一个速度
//              每个电机实际转向 = 摇杆方向 × 参数文件里的 direction（+1 / -1）
//
// 控制：每个周期给所有在线电机发一次一拖多运控指令（每块板一帧，两块板并行收发）。
//   选中的电机：目标速度 = ±速度档，目标位置按目标速度累加；没选中的：目标速度 0，目标位置不动。
//   kp / kd 用 robocup_motor.yaml 的 mit_kp / mit_kd，前馈力矩固定为 0。
//   kp = 0 时只有阻尼：选中的电机按目标速度转，没选中的电机只受阻尼（不会主动保持位置）。
//
// 安全：
//   * 软件限位（robocup_motor.yaml 的 pos_upper / pos_lower）：目标位置限制在限位内，到限位时目标速度清零；
//     库底层（HtMotor）也会在电机实际位置离限位不足 0.01 圈时，把往外的速度改为 0。
//   * 电机实际位置超出限位 teleop_overshoot_stop 圈以上（比使能时更靠外），立即停止所有电机并失能。
//   * 某个电机连续 teleop_max_lost 个周期没有回复：停止所有电机并失能。
//   * 遥控器超过 teleop_stick_timeout 秒没有数据：摇杆当作松开；断开或超过 teleop_disable_timeout 秒：失能。
//   * Ctrl+C 退出时停止所有电机。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gamepad_driver/msg/gamepad.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ht_fdcan_motor/motor_manager.hpp"
#include "ht_fdcan_motor/motor_many.hpp"

using namespace std::chrono_literals;
using ht_fdcan_motor::HtMotor;
using ht_fdcan_motor::MotorManager;
using ht_fdcan_motor::MotorMany;
using ht_fdcan_motor::MotorState;
using Clock = std::chrono::steady_clock;

namespace {

// 选择顺序：前 6 个是腿（右腿 right_<关节>_joint，左腿 left_<关节>_joint），最后一个是腰
constexpr int kJointCount = 7;
constexpr int kWaist = 6;
const std::array<const char*, kJointCount> kJoints = {"ankle_roll", "ankle_pitch", "knee", "hip_yaw",
                                                      "hip_roll",   "hip_pitch",   "waist_yaw"};

enum class Leg { RIGHT = 0, LEFT, BOTH };
const char* leg_text(Leg l) { return l == Leg::RIGHT ? "右腿" : l == Leg::LEFT ? "左腿" : "双腿"; }

/// 第 j 个关节在某条腿上的电机名。
std::string joint_name(int j, bool right) {
  if (j == kWaist) return "waist_yaw_joint";
  return std::string(right ? "right_" : "left_") + kJoints[j] + "_joint";
}

}  // namespace

class GamepadMotorTestNode : public rclcpp::Node {
 public:
  GamepadMotorTestNode() : Node("ht_fdcan_motor") {
    // ---- 1. 电机：从 robocup_motor.yaml 读板和电机配置并初始化 ----
    const auto cfg = MotorManager::load_config(*this);
    if (!mgr_.init(cfg)) throw std::runtime_error("电机初始化失败: " + mgr_.last_error());
    for (const auto& w : mgr_.warnings()) RCLCPP_WARN(get_logger(), "%s", w.c_str());

    // 13 个电机名字必须都在配置里
    for (int j = 0; j < kJointCount; ++j) {
      for (bool right : {true, false}) {
        const std::string n = joint_name(j, right);
        if (!mgr_.has_motor(n)) throw std::invalid_argument("参数文件里没有名为 " + n + " 的电机");
        if (j == kWaist) break;
      }
    }

    // ---- 2. 参数 ----
    kp_ = declare_parameter<double>("mit_kp", 0.0);
    kd_ = declare_parameter<double>("mit_kd", 10.0);
    if (kp_ < 0 || kp_ > 50 || kd_ < 0 || kd_ > 20)
      throw std::invalid_argument("mit 参数超出安全范围：0 <= mit_kp <= 50，0 <= mit_kd <= 20");
    if (kp_ > 0 && kd_ == 0) throw std::invalid_argument("mit_kp 不为 0 时 mit_kd 不能为 0，否则会震荡");

    const std::string topic = declare_parameter<std::string>("teleop_topic", "/gamepad");
    const double rate = declare_parameter<double>("teleop_rate_hz", 200.0);
    speed_ = declare_parameter<double>("teleop_speed_default", 0.03);
    speed_step_ = declare_parameter<double>("teleop_speed_step", 0.01);
    speed_min_ = declare_parameter<double>("teleop_speed_min", 0.01);
    speed_max_ = declare_parameter<double>("teleop_speed_max", 0.2);
    stick_threshold_ = declare_parameter<double>("teleop_stick_threshold", 0.5);
    stick_timeout_ = declare_parameter<double>("teleop_stick_timeout", 0.3);
    disable_timeout_ = declare_parameter<double>("teleop_disable_timeout", 1.0);
    overshoot_stop_ = declare_parameter<double>("teleop_overshoot_stop", 0.03);
    max_lost_ = static_cast<int>(declare_parameter<int>("teleop_max_lost", 20));
    print_period_ = declare_parameter<double>("teleop_print_period", 0.5);
    if (!(rate > 0 && rate <= 500)) throw std::invalid_argument("teleop_rate_hz 必须在 (0, 500]");
    if (!(speed_min_ > 0 && speed_min_ <= speed_max_ && speed_max_ <= 0.2))
      throw std::invalid_argument("要求 0 < teleop_speed_min <= teleop_speed_max <= 0.2 圈/s");
    if (!(speed_step_ > 0)) throw std::invalid_argument("teleop_speed_step 必须大于 0");
    if (!(stick_threshold_ > 0 && stick_threshold_ < 1)) throw std::invalid_argument("teleop_stick_threshold 必须在 (0, 1)");
    if (!(overshoot_stop_ > 0)) throw std::invalid_argument("teleop_overshoot_stop 必须大于 0");
    if (max_lost_ < 1) throw std::invalid_argument("teleop_max_lost 必须 >= 1");
    speed_ = std::clamp(speed_, speed_min_, speed_max_);

    // 每个电机的方向：摇杆往前推时电机转动的符号
    for (auto* m : mgr_.motors()) {
      const auto d = declare_parameter<int>("direction." + m->name(), 0);
      if (d != 1 && d != -1)
        throw std::invalid_argument("direction." + m->name() + " 必须写 1 或 -1（在 gamepad_motor_test.yaml 里配置）");
      direction_[m->name()] = static_cast<int>(d);
    }

    // ---- 3. 一拖多控制器：每块板一个，只放在线电机 ----
    for (auto* b : mgr_.boards()) {
      std::vector<HtMotor*> ms;
      for (auto* m : b->motors()) {
        const auto& on = b->online_ids();
        if (std::find(on.begin(), on.end(), m->id()) != on.end()) ms.push_back(m);
        else RCLCPP_WARN(get_logger(), "%s（board%d ID %d）离线，不参与控制", m->name().c_str(), b->index(), m->id());
      }
      if (ms.empty()) continue;
      for (auto* m : ms) online_.push_back(m);
      many_.emplace_back(std::make_unique<MotorMany>(b->port(), ms), ms);
    }
    if (online_.empty()) throw std::runtime_error("没有在线电机");

    RCLCPP_INFO(get_logger(), "%zu 个电机在线，一拖多运控 kp=%.2f kd=%.2f，%.0f Hz", online_.size(), kp_, kd_, rate);
    for (auto* m : online_) {
      const auto& L = m->limits();
      RCLCPP_INFO(get_logger(), "  %-24s ID %2d  方向 %+d  限位 %s", m->name().c_str(), m->id(), direction_[m->name()],
                  L.pos_limit_enable ? fmt("[%+.3f, %+.3f] 圈", L.pos_lower, L.pos_upper).c_str() : "未启用（危险）");
    }
    RCLCPP_INFO(get_logger(), "Y 使能/失能  B 切换腿  X/A 下一个/上一个关节  十字键上下 调速度  左摇杆上下 转动");

    sub_ = create_subscription<gamepad_driver::msg::Gamepad>(
        topic, rclcpp::SensorDataQoS(), [this](gamepad_driver::msg::Gamepad::ConstSharedPtr msg) { on_gamepad(*msg); });
    period_ = 1.0 / rate;
    timer_ = create_wall_timer(std::chrono::duration<double>(period_), [this] { on_timer(); });
    print_status("就绪，等待遥控器（话题 " + topic + "）");
  }

  bool enabled() const { return enabled_; }

  /// 停止所有在线电机并失能。
  void disable(const std::string& why) {
    for (auto* m : online_) m->stop();
    const bool was = enabled_;
    enabled_ = false;
    stick_ = 0;
    if (was || !why.empty()) print_status("已失能，所有电机停止" + (why.empty() ? "" : "（" + why + "）"));
  }

 private:
  static std::string fmt(const char* f, double a, double b) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), f, a, b);
    return buf;
  }

  // ---------------- 遥控器 ----------------
  void on_gamepad(const gamepad_driver::msg::Gamepad& g) {
    last_msg_ = Clock::now();
    if (!g.connected) {
      have_prev_ = false;
      stick_ = 0;
      if (enabled_) disable("遥控器断开");
      return;
    }
    // 第一帧（或重连后）只记录按键状态，不当作按下，避免一连上就触发
    if (!have_prev_) {
      prev_ = g;
      have_prev_ = true;
    }
    const auto pressed = [](bool now, bool before) { return now && !before; };

    if (pressed(g.y, prev_.y)) {
      if (enabled_) disable("");
      else enable();
    }
    if (pressed(g.b, prev_.b)) {
      if (joint_ == kWaist) {
        print_status("腰部只有一个电机，B 无效");
      } else {
        leg_ = static_cast<Leg>((static_cast<int>(leg_) + 1) % 3);
        print_status("切换到" + std::string(leg_text(leg_)));
      }
    }
    if (pressed(g.a, prev_.a) || pressed(g.x, prev_.x)) {
      joint_ = (joint_ + (g.x && !prev_.x ? 1 : kJointCount - 1)) % kJointCount;
      print_status(std::string("选择关节 ") + kJoints[joint_]);
    }
    if (pressed(g.dpad_up, prev_.dpad_up) || pressed(g.dpad_down, prev_.dpad_down)) {
      const double s = speed_ + (g.dpad_up && !prev_.dpad_up ? speed_step_ : -speed_step_);
      speed_ = std::clamp(std::round(s * 1000.0) / 1000.0, speed_min_, speed_max_);
      print_status("速度档");
    }

    // 摇杆只取方向：超过阈值才算推动
    stick_ = g.left_y > stick_threshold_ ? 1 : g.left_y < -stick_threshold_ ? -1 : 0;
    prev_ = g;
  }

  /// 当前选中的电机名。
  std::vector<std::string> selected() const {
    if (joint_ == kWaist) return {joint_name(kWaist, true)};
    std::vector<std::string> out;
    if (leg_ != Leg::LEFT) out.push_back(joint_name(joint_, true));
    if (leg_ != Leg::RIGHT) out.push_back(joint_name(joint_, false));
    return out;
  }

  // ---------------- 使能 ----------------
  void enable() {
    // 读一遍所有电机的当前位置，作为目标位置的起点（kp > 0 时电机不会跳）
    const auto states = mgr_.read_all();
    std::string missing;
    for (auto* m : online_) {
      auto it = states.find(m->name());
      if (it == states.end() || std::isnan(it->second.position)) missing += " " + m->name();
    }
    if (!missing.empty()) {
      print_status("使能失败，以下电机读不到位置:" + missing);
      return;
    }
    target_.clear();
    excess0_.clear();
    lost_.clear();
    for (auto* m : online_) {
      const double p = states.at(m->name()).position;
      target_[m->name()] = clamp_pos(*m, p);
      excess0_[m->name()] = excess(*m, p);
      if (excess0_[m->name()] > 0)
        RCLCPP_WARN(get_logger(), "%s 当前位置 %+.4f 圈已在软件限位外，只允许往限位内转", m->name().c_str(), p);
    }
    enabled_ = true;
    last_cycle_ = Clock::now();
    print_status("已使能");
  }

  /// 位置超出限位多少圈（在限位内为 0）。
  static double excess(const HtMotor& m, double p) {
    const auto& L = m.limits();
    if (!L.pos_limit_enable) return 0.0;
    return std::max({0.0, p - L.pos_upper, L.pos_lower - p});
  }

  static double clamp_pos(const HtMotor& m, double p) {
    const auto& L = m.limits();
    return L.pos_limit_enable ? std::clamp(p, L.pos_lower, L.pos_upper) : p;
  }

  // ---------------- 控制周期 ----------------
  void on_timer() {
    const auto now = Clock::now();
    const double since_msg = last_msg_ ? std::chrono::duration<double>(now - *last_msg_).count() : 1e9;
    if (enabled_ && since_msg > disable_timeout_) {
      disable("遥控器超过 " + std::to_string(disable_timeout_).substr(0, 4) + " s 没有数据");
      return;
    }
    if (!enabled_) return;
    const int stick = since_msg > stick_timeout_ ? 0 : stick_;
    const double dt = std::min(std::chrono::duration<double>(now - last_cycle_).count(), 2 * period_);
    last_cycle_ = now;

    // 1. 算每个电机的目标速度和目标位置
    std::map<std::string, double> vel;
    for (auto* m : online_) vel[m->name()] = 0.0;
    for (const auto& n : selected()) {
      if (!vel.count(n) || stick == 0) continue;
      const HtMotor& m = mgr_.motor(n);
      double v = stick * direction_[n] * speed_;
      double& t = target_[n];
      const double next = t + v * dt;
      t = clamp_pos(m, next);
      if (t != next) v = 0.0;  // 目标已到限位，不再往外
      vel[n] = v;
    }

    // 2. 一拖多运控：先给每块板都发出去，再逐块收回复（两块板并行）
    std::vector<bool> sent;
    for (auto& [many, ms] : many_) {
      for (auto* m : ms) many->pos_vel_tqe_kp_kd_2(m->id(), target_[m->name()], vel[m->name()], 0.0, kp_, kd_);
      sent.push_back(many->send_begin());
    }
    std::map<std::string, MotorState> states;
    size_t i = 0;
    for (auto& [many, ms] : many_) {
      if (!sent[i++]) continue;
      const auto r = many->send_finish();
      for (auto* m : ms) {
        auto it = r.find(m->id());
        if (it != r.end()) states[m->name()] = it->second;
      }
    }

    // 3. 安全检查：丢回复、越过限位
    for (auto* m : online_) {
      const std::string& n = m->name();
      auto it = states.find(n);
      if (it == states.end() || std::isnan(it->second.position)) {
        if (++lost_[n] >= max_lost_) {
          disable(n + " 连续 " + std::to_string(max_lost_) + " 个周期没有回复");
          return;
        }
        continue;
      }
      lost_[n] = 0;
      const double e = excess(*m, it->second.position);
      if (e > excess0_[n] + overshoot_stop_) {
        disable(n + fmt(" 实际位置 %+.4f 圈越过软件限位 %.3f 圈", it->second.position, e));
        return;
      }
      excess0_[n] = std::min(excess0_[n], e);  // 往限位内转回来后，允许的余量跟着收紧
      // kp = 0 时位置不起作用，电机只跟速度走：目标位置跟随实际位置，这样“目标到限位就停”判断的就是实际位置
      if (kp_ == 0.0) target_[n] = clamp_pos(*m, it->second.position);
    }

    // 4. 定时打印选中电机的状态
    if (std::chrono::duration<double>(now - last_print_).count() < print_period_) return;
    last_print_ = now;
    for (const auto& n : selected()) {
      auto it = states.find(n);
      if (it == states.end()) {
        RCLCPP_WARN(get_logger(), "[%s] 本周期无回复", n.c_str());
        continue;
      }
      const auto& L = mgr_.motor(n).limits();
      RCLCPP_INFO(get_logger(), "[%s] 指令速度 %+.3f  位置 %+.4f 圈（限位 [%+.3f, %+.3f]）速度 %+.4f 圈/s 力矩 %+.3f Nm",
                  n.c_str(), vel[n], it->second.position, L.pos_lower, L.pos_upper, it->second.velocity,
                  it->second.torque);
    }
  }

  void print_status(const std::string& what) {
    std::string sel;
    for (const auto& n : selected()) sel += (sel.empty() ? "" : " + ") + n;
    RCLCPP_INFO(get_logger(), "[%s] %s | %s | %s | 速度 %.2f 圈/s", what.c_str(), enabled_ ? "使能" : "失能",
                joint_ == kWaist ? "腰" : leg_text(leg_), sel.c_str(), speed_);
  }

  MotorManager mgr_;
  std::vector<HtMotor*> online_;
  std::vector<std::pair<std::unique_ptr<MotorMany>, std::vector<HtMotor*>>> many_;  // 每块板一个
  std::map<std::string, int> direction_;
  std::map<std::string, double> target_;   // 目标位置（圈）
  std::map<std::string, double> excess0_;  // 使能时（或之后最小）的越限量，用于越限保护
  std::map<std::string, int> lost_;        // 连续没回复的周期数

  double kp_ = 0, kd_ = 0;
  double speed_ = 0.03, speed_step_ = 0.01, speed_min_ = 0.01, speed_max_ = 0.2;
  double stick_threshold_ = 0.5, stick_timeout_ = 0.3, disable_timeout_ = 1.0, overshoot_stop_ = 0.03;
  int max_lost_ = 20;
  double print_period_ = 0.5, period_ = 0.005;

  bool enabled_ = false;
  Leg leg_ = Leg::RIGHT;
  int joint_ = 0;
  int stick_ = 0;  // -1 / 0 / +1
  gamepad_driver::msg::Gamepad prev_;
  bool have_prev_ = false;
  std::optional<Clock::time_point> last_msg_;
  Clock::time_point last_cycle_, last_print_;

  rclcpp::Subscription<gamepad_driver::msg::Gamepad>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int ret = 0;
  {
    std::shared_ptr<GamepadMotorTestNode> node;
    try {
      node = std::make_shared<GamepadMotorTestNode>();
      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(node);
      while (rclcpp::ok()) exec.spin_once(100ms);
    } catch (const std::exception& e) {
      RCLCPP_FATAL(rclcpp::get_logger("ht_fdcan_motor"), "%s", e.what());
      ret = 1;
    }
    // Ctrl+C：停止所有电机。先在 context 有效时销毁节点，再 shutdown（与 motor_test_node 相同）
    if (node && node->enabled()) node->disable("退出");
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return ret;
}
