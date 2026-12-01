// 电机测试节点：演示如何用 MotorManager 初始化电机并做状态读取、速度控制。
//
//   ros2 run ht_fdcan_motor motor_test_node --ros-args --params-file <motors.yaml>
//   test_mode = status：持续读取电机状态并打印。不写 test_motors 时，不只读配置文件里列出的电机，
//                       还会现场扫描每块板的总线（用 scan_max_id），把扫描到但没写进配置的电机也读出来
//   test_mode = vel   ：所有测试电机以 speed 圈/s 转动 duration 秒，结束（或 Ctrl+C）后自动停止
//   test_mode = mit   ：运控模式（MIT）测试，力矩 = mit_kp × 位置偏差 + mit_kd × 速度偏差 + mit_tqe，
//                       目标速度 speed，目标位置从起始位置按 speed 匀速推进；结束后停止并检查 Kp/Kd 是否恢复。
//                       mit_send = many（默认）：一拖多，每块板一帧发给所有电机（0xB0），频率高；
//                       mit_send = single：每台电机单独一帧（普通模式运控，写 0x2B/0x2C），每台依次收发
//   test_mode = mixed ：每个电机执行各自不同的指令（mixed_cmds），持续 duration 秒后停止。
//                       每个周期把所有电机的指令一次发出、一次收回复（MotorManager::exchange）
//   test_mode = latency：实时性测试。不经过 ROS 定时器，按 rate_hz 循环收发 latency_cycles 个周期，
//                       统计每个周期的通信耗时、实际周期、抖动和丢包，可导出 CSV。
//                       latency_cmd = read 只读状态（电机不动）；hold 发“保持起始位置”指令（帧长接近真实控制）；
//                       many 用一拖多模式（一帧控制同一块板上所有电机）保持起始位置；
//                       mit 用一拖多运控模式保持起始位置（kp=mit_kp、kd=mit_kd、前馈力矩 0）
//   test_mode = stop  ：停止所有电机后退出
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ht_fdcan_motor/motor_manager.hpp"
#include "ht_fdcan_motor/motor_many.hpp"
#include "ht_fdcan_motor/protocol.hpp"

using namespace std::chrono_literals;
using ht_fdcan_motor::MotorManager;
using ht_fdcan_motor::MotorState;

class MotorTestNode : public rclcpp::Node {
 public:
  MotorTestNode() : Node("ht_fdcan_motor") 
  {
    // 1. 从参数文件读取电机配置并初始化
    const auto cfg = MotorManager::load_config(*this);
    if (!mgr_.init(cfg)) {
      throw std::runtime_error("电机初始化失败: " + mgr_.last_error());
    }
    for (auto* b : mgr_.boards()) {
      RCLCPP_INFO(get_logger(), "board%d: %s，%zu 个电机", b->index(), b->device().c_str(), b->motors().size());
      for (auto* m : b->motors()) {
        const std::string st = m->version() ? "在线，固件 " + m->version()->str() : "无回复";
        const auto& L = m->limits();
        char lim[160] = "";
        if (L.pos_limit_enable || L.tor_limit_enable) {
          int n = std::snprintf(lim, sizeof(lim), "  软件限值:");
          if (L.pos_limit_enable) n += std::snprintf(lim + n, sizeof(lim) - n, " 位置 [%+.3f, %+.3f] 圈", L.pos_lower, L.pos_upper);
          if (L.tor_limit_enable) std::snprintf(lim + n, sizeof(lim) - n, " 力矩 [%+.2f, %+.2f] Nm", L.tor_lower, L.tor_upper);
        }
        RCLCPP_INFO(get_logger(), "  %s (ID %d, 型号 %s, k=%.4f): %s%s", m->name().c_str(), m->id(),
                    m->config().model.c_str(), m->torque_factor(), st.c_str(), lim);
      }
    }
    for (const auto& w : mgr_.warnings()) RCLCPP_WARN(get_logger(), "%s", w.c_str());

    // 2. 测试参数
    mode_ = declare_parameter<std::string>("test_mode", "status");
    speed_ = declare_parameter<double>("speed", 0.05);
    duration_ = declare_parameter<double>("duration", 3.0);
    max_speed_ = declare_parameter<double>("max_speed", 0.2);
    print_period_ = declare_parameter<double>("print_period", 0.5);
    const double rate = declare_parameter<double>("rate_hz", 50.0);
    // 参与测试的电机（名字），不写 = 所有在线电机（status 模式下还包含扫描到但未配置的电机）
    test_motors_ = declare_parameter<std::vector<std::string>>("test_motors", std::vector<std::string>{});
    for (const auto& name : test_motors_) 
    {
      if (!mgr_.has_motor(name)) throw std::invalid_argument("test_motors 里的 " + name + " 不是已配置的电机名字");
    }
    if (test_motors_.empty()) {
      test_motors_ = mgr_.online_names();
      if (mode_ == "status") add_unconfigured_motors();
    }

    if (mode_ == "stop") {
      stop_motors();
      done_ = true;
      return;
    }
    mit_kp_ = declare_parameter<double>("mit_kp", 0.0);
    mit_kd_ = declare_parameter<double>("mit_kd", 10.0);
    mit_tqe_ = declare_parameter<double>("mit_tqe", 0.0);
    mit_send_ = declare_parameter<std::string>("mit_send", "many");
    if (mit_send_ != "many" && mit_send_ != "single")
      throw std::invalid_argument("mit_send 只能是 many / single，当前为 " + mit_send_);

    if (mode_ == "latency") 
    {
      setup_latency(rate);
      return;
    }
    if (mode_ == "mixed") parse_mixed_cmds(declare_parameter<std::vector<std::string>>("mixed_cmds", std::vector<std::string>{}));

    if (mode_ == "vel" || mode_ == "mit" || mode_ == "mixed") 
    {
      if (std::fabs(speed_) > max_speed_) 
      {
        throw std::invalid_argument("speed " + std::to_string(speed_) + " 超过软件限速 max_speed " +
                                    std::to_string(max_speed_) + " 圈/s");
      }
      moving_ = true;
    } 
    else if (mode_ != "status") 
    {
      throw std::invalid_argument("test_mode 只能是 status / vel / mit / mixed / latency / stop，当前为 " + mode_);
    }

    if (mode_ == "vel") 
    {
      RCLCPP_INFO(get_logger(), "%zu 个电机以 %.3f 圈/s 转动 %.1f s，Ctrl+C 立即停止", test_motors_.size(), speed_,
                  duration_);
    }

    if (mode_ == "mit") 
    {
      // 安全限制：测试用的增益不要太大，kp 不为 0 时 kd 不能为 0（文档：否则会震荡）
      if (mit_kp_ < 0 || mit_kp_ > 50 || mit_kd_ < 0 || mit_kd_ > 20 || std::fabs(mit_tqe_) > 1.0)
        throw std::invalid_argument("mit 测试参数超出安全范围：0 <= mit_kp <= 50，0 <= mit_kd <= 20，|mit_tqe| <= 1 Nm");
      if (mit_kp_ > 0 && mit_kd_ == 0) throw std::invalid_argument("mit_kp 不为 0 时 mit_kd 不能为 0，否则会震荡");
      // 以当前位置作为起点，目标位置 = 起点 + speed × t
      for (const auto& name : test_motors_) 
      {
        auto s = mgr_.motor(name).read_state();
        if (!s) throw std::runtime_error(name + " 读取起始位置失败");
        start_pos_[name] = s->position;
      }
      if (mit_send_ == "many") build_many();
      RCLCPP_INFO(get_logger(), "%zu 个电机运控模式测试 %.1f s：kp=%.2f kd=%.2f tqe=%.2f Nm 目标速度 %.3f 圈/s，"
                  "发送方式 %s，%.0f Hz，Ctrl+C 立即停止",
                  test_motors_.size(), duration_, mit_kp_, mit_kd_, mit_tqe_, speed_,
                  mit_send_ == "many" ? "一拖多" : "逐台", rate);
    }
    if (!rclcpp::ok()) return;  // 初始化期间按了 Ctrl+C
    start_ = now();
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { on_timer(); });
  }

  /// 停止所有测试电机：先给速度 0 再进入停止模式。节点退出（含 Ctrl+C）时调用。
  void stop_motors() 
  {
    if (moving_ && mode_ == "mit") {
      moving_ = false;
      // 运控模式直接停止；stop() 会自动写回进入运控前保存的 Kp/Kd
      for (const auto& name : test_motors_) mgr_.motor(name).stop();
      RCLCPP_INFO(get_logger(), "已停止电机");
      check_kp_kd();
      return;
    }
    if (moving_) {
      std::map<std::string, double> zero;
      for (const auto& name : test_motors_) zero[name] = 0.0;
      for (int i = 0; i < 5; i++) {
        mgr_.set_vel_all(zero);
        std::this_thread::sleep_for(20ms);  // rclcpp::sleep_for 在 shutdown 后会立即返回
      }
      moving_ = false;
    }
    for (const auto& name : test_motors_) mgr_.motor(name).stop();
    RCLCPP_INFO(get_logger(), "已停止电机");
  }

  bool moving() const { return moving_; }

  /**
   * @brief status 模式专用：扫描每块板的总线，把扫描到但没写进参数文件的电机也加进 extra_motors_，
   *        这样 status 能看到板上实际存在的所有电机，不只是配置里写的那几个。
   */
  void add_unconfigured_motors() {
    // scan_max_id 可能已被 MotorManager::load_config 声明为 int64_t（当 yaml 里写了这个参数时），
    // 这里不能用不同类型重新声明，改用 get_parameter 读取已声明的值，没声明过就用默认值 32。
    rclcpp::Parameter p;
    const int max_id = get_parameter("scan_max_id", p) ? static_cast<int>(p.as_int()) : 32;
    for (auto* b : mgr_.boards()) {
      for (auto id : b->scan(max_id)) {
        if (b->has_motor(id)) continue;  // 已经在配置里，mgr_.online_names() 已经包含
        ht_fdcan_motor::MotorConfig mc;
        mc.board = b->index();
        mc.id = id;
        mc.name = "board" + std::to_string(b->index()) + "_motor" + std::to_string(id) + "(未配置)";
        auto m = std::make_unique<ht_fdcan_motor::HtMotor>(b->port(), mc);
        m->init();
        const std::string name = m->name();
        test_motors_.push_back(name);
        extra_motors_[name] = std::move(m);
        RCLCPP_WARN(get_logger(), "总线上检测到未配置的电机 ID %d（board%d），临时加入 status 显示：%s", id,
                    b->index(), name.c_str());
      }
    }
  }
  /**
   * @brief latency 模式初始化：读取参数、检查电机，然后用一次性定时器启动测试循环。
   * @param rate 目标频率（Hz），即 rate_hz
   */
  void setup_latency(double rate) 
  {
    lat_cycles_ = declare_parameter<int>("latency_cycles", 1000);
    lat_cmd_ = declare_parameter<std::string>("latency_cmd", "read");
    lat_csv_ = declare_parameter<std::string>("latency_csv", "");
    if (lat_cycles_ <= 0) throw std::invalid_argument("latency_cycles 必须大于 0");
    lat_max_tqe_ = declare_parameter<double>("latency_max_tqe", 1.0);
    if (lat_cmd_ != "read" && lat_cmd_ != "hold" && lat_cmd_ != "many" && lat_cmd_ != "mit")
      throw std::invalid_argument("latency_cmd 只能是 read / hold / many / mit，当前为 " + lat_cmd_);
    if (lat_cmd_ == "mit" && (mit_kp_ < 0 || mit_kp_ > 50 || mit_kd_ <= 0 || mit_kd_ > 20))
      throw std::invalid_argument("latency_cmd=mit 时要求 0 <= mit_kp <= 50，0 < mit_kd <= 20");
    if (lat_max_tqe_ <= 0 || lat_max_tqe_ > 5) throw std::invalid_argument("latency_max_tqe 必须在 (0, 5] Nm 内");
    if (rate <= 0) throw std::invalid_argument("rate_hz 必须大于 0");
    if (test_motors_.empty()) throw std::runtime_error("没有在线电机，无法做实时性测试");
    if (lat_cmd_ == "many" || lat_cmd_ == "mit") {
      // 一拖多：每块板建一个 MotorMany，只放参与测试的电机
      build_many();
    }
    if (lat_cmd_ != "read")
    {
      // 保持起始位置：用梯形控制指令，帧里有模式、位置、最大力矩、速度/加速度限制和状态查询，长度接近真实控制帧
      for (const auto& name : test_motors_) {
        auto s = mgr_.motor(name).read_state();
        if (!s) throw std::runtime_error(name + " 读取起始位置失败");
        start_pos_[name] = s->position;
      }
      moving_ = true;
    }
    RCLCPP_INFO(get_logger(), "实时性测试：%zu 个电机，指令 %s，目标 %.1f Hz，%d 个周期（约 %.1f s），Ctrl+C 提前结束",
                test_motors_.size(), lat_cmd_.c_str(), rate, lat_cycles_, lat_cycles_ / rate);
    // 在定时器回调里跑阻塞循环：构造函数返回后才开始，循环里每个周期检查 rclcpp::ok() 以响应 Ctrl+C
    timer_ = create_wall_timer(1ms, [this, rate] {
      timer_->cancel();
      run_latency(rate);
      if (moving_) stop_motors();
      done_ = true;
    });
  }

  /// 组出本周期要发的指令：read = 只查询状态，hold = 保持起始位置。
  std::vector<std::pair<std::string, ht_fdcan_motor::FrameBuilder>> latency_cmds() {
    std::vector<std::pair<std::string, ht_fdcan_motor::FrameBuilder>> cmds;
    for (const auto& name : test_motors_) {
      auto& m = mgr_.motor(name);
      if (lat_cmd_ == "hold") cmds.emplace_back(name, m.build_pos_velmax_acc(start_pos_[name], max_speed_, 0.5));
      else cmds.emplace_back(name, m.build_query());
    }
    return cmds;
  }

  /// 按板分组，为参与测试的电机各建一个一拖多控制器（MotorMany），存到 many_。
  void build_many() {
    std::map<int, std::vector<ht_fdcan_motor::HtMotor*>> per_board;
    for (const auto& name : test_motors_) {
      auto& m = mgr_.motor(name);
      per_board[m.config().board].push_back(&m);
    }
    for (auto& [b, ms] : per_board)
      many_.emplace_back(std::make_unique<ht_fdcan_motor::MotorMany>(mgr_.board(b).port(), ms), ms);
  }

  /// 一拖多发送：fill 为每台电机写入缓存，然后每块板发一次（各板并行），返回 电机名 -> 实时状态。
  template <typename Fill>
  std::map<std::string, ht_fdcan_motor::MotorState> send_many(Fill fill) {
    std::map<std::string, ht_fdcan_motor::MotorState> out;
    // 先给每块板都发出去，再逐块收回复：多块板的收发同时进行，总耗时约等于最慢的一块
    std::vector<bool> sent;
    for (auto& [many, ms] : many_) {
      for (auto* m : ms) fill(*many, *m);
      sent.push_back(many->send_begin());
    }
    size_t i = 0;
    for (auto& [many, ms] : many_) {
      if (!sent[i++]) continue;
      const auto states = many->send_finish();
      for (auto* m : ms) {
        auto it = states.find(m->id());
        if (it != states.end()) out[m->name()] = it->second;
      }
    }
    return out;
  }

  /// 收发一个周期，返回 电机名 -> 实时状态。many 模式下每块板只发一帧（电机多时拆成几帧）。
  std::map<std::string, ht_fdcan_motor::MotorState> latency_cycle() {
    if (lat_cmd_ == "mit") {
      // 一拖多运控：目标位置 = 起始位置，目标速度 0，前馈力矩 0，电机带阻尼保持不动
      return send_many([this](ht_fdcan_motor::MotorMany& many, ht_fdcan_motor::HtMotor& m) {
        many.pos_vel_tqe_kp_kd_2(m.id(), start_pos_[m.name()], 0.0, 0.0, mit_kp_, mit_kd_);
      });
    }
    if (lat_cmd_ != "many") return mgr_.exchange(latency_cmds());
    // 位置 = 起始位置，速度 0，最大力矩 latency_max_tqe（还会被软件力矩限值进一步限制）
    return send_many([this](ht_fdcan_motor::MotorMany& many, ht_fdcan_motor::HtMotor& m) {
      many.pos_vel_max_tqe(m.id(), start_pos_[m.name()], 0.0, lat_max_tqe_);
    });
  }

  /// 按目标频率循环收发并统计。用 steady_clock 计时，sleep_until 对齐周期；超时的周期不补发，直接从当前时刻重新计时。
  void run_latency(double rate) 
  {
    using clk = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clk::duration>(std::chrono::duration<double>(1.0 / rate));
    const double target_ms = 1000.0 / rate;
    std::vector<double> lat_ms, per_ms;  // 每周期通信耗时、实际周期（相邻两次发送的间隔）
    lat_ms.reserve(lat_cycles_);
    per_ms.reserve(lat_cycles_);
    std::map<std::string, int> lost;     // 每个电机没收到回复的次数
    int overrun = 0;                     // 通信耗时超过目标周期的次数
    FILE* csv = nullptr;
    if (!lat_csv_.empty()) {
      csv = std::fopen(lat_csv_.c_str(), "w");
      if (!csv) RCLCPP_WARN(get_logger(), "无法写入 %s，不导出 CSV", lat_csv_.c_str());
      else std::fprintf(csv, "cycle,t_s,latency_ms,period_ms,replies\n");
    }
    const auto t_start = clk::now();
    auto next = t_start;
    clk::time_point prev;
    int n = 0;
    for (; n < lat_cycles_ && rclcpp::ok(); ++n) {
      const auto t0 = clk::now();
      const auto states = latency_cycle();
      const auto t1 = clk::now();
      const double l = std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double p = n ? std::chrono::duration<double, std::milli>(t0 - prev).count() : 0.0;
      prev = t0;
      lat_ms.push_back(l);
      if (n) per_ms.push_back(p);
      if (l > target_ms) overrun++;
      for (const auto& name : test_motors_) if (!states.count(name)) lost[name]++;
      if (csv)
        std::fprintf(csv, "%d,%.6f,%.4f,%.4f,%zu\n", n, std::chrono::duration<double>(t0 - t_start).count(), l, p,
                     states.size());
      next += period;
      if (clk::now() < next) std::this_thread::sleep_until(next);
      else next = clk::now();  // 已经超时，不追赶
    }
    if (csv) {
      std::fclose(csv);
      RCLCPP_INFO(get_logger(), "每周期数据已写入 %s", lat_csv_.c_str());
    }
    report_latency(lat_ms, per_ms, lost, overrun, n, target_ms);
  }

  /// 打印统计结果：通信耗时、实际周期、抖动的 最小/平均/中位/99%/最大，超时次数和丢包。
  void report_latency(std::vector<double> lat, std::vector<double> per, const std::map<std::string, int>& lost,
                      int overrun, int cycles, double target_ms) {
    if (lat.empty()) return;
    auto stats = [](std::vector<double>& v, double& mn, double& avg, double& p50, double& p99, double& mx) {
      std::sort(v.begin(), v.end());
      double sum = 0;
      for (double x : v) sum += x;
      mn = v.front();
      mx = v.back();
      avg = sum / v.size();
      p50 = v[v.size() / 2];
      p99 = v[std::min(v.size() - 1, static_cast<size_t>(v.size() * 0.99))];
    };
    double mn, avg, p50, p99, mx;
    RCLCPP_INFO(get_logger(), "==== 实时性测试结果（%d 个周期，%zu 个电机，指令 %s，目标周期 %.3f ms）====", cycles,
                test_motors_.size(), lat_cmd_.c_str(), target_ms);
    stats(lat, mn, avg, p50, p99, mx);
    RCLCPP_INFO(get_logger(), "通信耗时 ms：最小 %.3f  平均 %.3f  中位 %.3f  99%% %.3f  最大 %.3f", mn, avg, p50, p99, mx);
    RCLCPP_INFO(get_logger(), "按通信耗时估算的频率上限：按 99%% 约 %.0f Hz，按最大值约 %.0f Hz", 1000.0 / p99,
                1000.0 / mx);
    if (!per.empty()) {
      std::vector<double> jit;
      for (double p : per) jit.push_back(std::fabs(p - target_ms));
      stats(per, mn, avg, p50, p99, mx);
      RCLCPP_INFO(get_logger(), "实际周期 ms：最小 %.3f  平均 %.3f  中位 %.3f  99%% %.3f  最大 %.3f（实际频率 %.1f Hz）", mn,
                  avg, p50, p99, mx, 1000.0 / avg);
      stats(jit, mn, avg, p50, p99, mx);
      RCLCPP_INFO(get_logger(), "周期抖动 |实际-目标| ms：平均 %.3f  99%% %.3f  最大 %.3f", avg, p99, mx);
    }
    if (overrun) RCLCPP_WARN(get_logger(), "%d 个周期（%.1f%%）通信耗时超过目标周期，目标频率太高", overrun, 100.0 * overrun / cycles);
    else RCLCPP_INFO(get_logger(), "没有周期超过目标周期");
    int total = 0;
    for (const auto& [name, c] : lost) {
      total += c;
      RCLCPP_WARN(get_logger(), "[%s] 丢失回复 %d 次（%.2f%%）", name.c_str(), c, 100.0 * c / cycles);
    }
    if (!total) RCLCPP_INFO(get_logger(), "没有丢失回复");
  }

  /// 测试是否已经结束（vel/mit 跑完或 stop 模式执行完）。
  bool done() const { return done_; }

 private:
  /// mixed 模式里单个电机的指令。
  struct MixedCmd {
    std::string kind;   // vel / pos / hold / stop
    double value = 0;   // vel: 速度（圈/s）；pos: 相对起始位置的偏移（圈）
  };

  /**
   * @brief 解析 mixed_cmds，格式为 "电机名:指令[:数值]"，例如：
   *   "motor2:vel:0.05"  速度模式，0.05 圈/s
   *   "motor5:pos:0.1"   梯形控制转到 起始位置 + 0.1 圈（最大速度 max_speed，加速度 0.5 圈/s²）
   *   "motor6:hold"      保持在起始位置
   *   "motor1:stop"      停止（三相悬空）
   * 写进 mixed_cmds 的电机就是本次参与测试的电机。
   */
  void parse_mixed_cmds(const std::vector<std::string>& items) 
  {
    if (items.empty()) throw std::invalid_argument("mixed 模式需要设置 mixed_cmds，例如 [\"motor2:vel:0.05\", \"motor3:pos:0.1\"]");
    test_motors_.clear();
    for (const auto& item : items) {
      const auto a = item.find(':');
      const auto b = item.find(':', a == std::string::npos ? a : a + 1);
      if (a == std::string::npos) throw std::invalid_argument("mixed_cmds 格式错误: " + item + "（应为 电机名:指令[:数值]）");
      const std::string name = item.substr(0, a);
      MixedCmd c;
      c.kind = item.substr(a + 1, b == std::string::npos ? std::string::npos : b - a - 1);
      if (!mgr_.has_motor(name)) throw std::invalid_argument("mixed_cmds 里的 " + name + " 不是已配置的电机名字");
      if (mixed_.count(name)) throw std::invalid_argument("mixed_cmds 里电机 " + name + " 出现了两次");
      const bool need_value = c.kind == "vel" || c.kind == "pos";
      if (need_value != (b != std::string::npos) || (c.kind != "vel" && c.kind != "pos" && c.kind != "hold" && c.kind != "stop"))
        throw std::invalid_argument("mixed_cmds 格式错误: " + item + "（指令只能是 vel:数值 / pos:数值 / hold / stop）");
      if (need_value) c.value = std::stod(item.substr(b + 1));
      if (c.kind == "vel" && std::fabs(c.value) > max_speed_)
        throw std::invalid_argument(item + " 的速度超过 max_speed " + std::to_string(max_speed_));
      if (c.kind == "pos" && std::fabs(c.value) > 0.5) throw std::invalid_argument(item + " 的位置偏移超过 0.5 圈");
      mixed_[name] = c;
      test_motors_.push_back(name);
    }
    for (const auto& name : test_motors_) {
      auto st = mgr_.motor(name).read_state();
      if (!st) throw std::runtime_error(name + " 读取起始位置失败");
      start_pos_[name] = st->position;
      const auto& c = mixed_[name];
      RCLCPP_INFO(get_logger(), "  %s: %s%s", name.c_str(), c.kind.c_str(),
                  c.kind == "vel" || c.kind == "pos" ? (" " + std::to_string(c.value)).c_str() : "");
    }
    RCLCPP_INFO(get_logger(), "%zu 个电机分别执行不同指令 %.1f s，Ctrl+C 立即停止", test_motors_.size(), duration_);
  }

  /// 按每个电机自己的指令组帧，再一次性发出、收回复。
  std::map<std::string, MotorState> send_mixed() 
  {
    std::vector<std::pair<std::string, ht_fdcan_motor::FrameBuilder>> cmds;
    for (const auto& name : test_motors_) 
    {
      auto& m = mgr_.motor(name);
      const auto& c = mixed_[name];
      if (c.kind == "vel") cmds.emplace_back(name, m.build_vel(c.value));
      // 位置模式用“位置、速度、最大力矩”指令测试：pos = 目标位置，vel = 运动速度，不限最大力矩
      else if (c.kind == "pos")
        cmds.emplace_back(name, m.build_pos_vel_max_tqe(start_pos_[name] + c.value, max_speed_ * (c.value >= 0 ? 1 : -1),
                                                        ht_fdcan_motor::kNoLimit));
      else if (c.kind == "hold") cmds.emplace_back(name, m.build_pos_velmax_acc(start_pos_[name], max_speed_, 0.5));
      else cmds.emplace_back(name, m.build_mode(ht_fdcan_motor::mode::kStop));
    }
    return mgr_.exchange(cmds);
  }

  /// mixed 模式结束时打印每个电机的执行情况。
  void report_mixed() {
    RCLCPP_INFO(get_logger(), "==== 不同指令测试结果 ====");
    for (const auto& name : test_motors_) {
      const auto& s = mgr_.motor(name).state();
      const auto& c = mixed_[name];
      RCLCPP_INFO(get_logger(), "[%s] 指令 %s%s：模式 %d(%s)，位置变化 %+.4f 圈，速度 %+.4f 圈/s", name.c_str(),
                  c.kind.c_str(), c.kind == "vel" || c.kind == "pos" ? (" " + std::to_string(c.value)).c_str() : "",
                  s.mode, ht_fdcan_motor::mode_name(s.mode), s.position - start_pos_[name], s.velocity);
    }
  }

  /// 运控测试结束后读回 Kp/Kd（float 0x2B 起 2 个），确认库已经把运控前的值写回去。
  void check_kp_kd() {
    for (const auto& name : test_motors_) {
      auto& m = mgr_.motor(name);
      auto r = m.send_raw({0x1E, 0x2B});
      ht_fdcan_motor::ReplyData d;
      if (!r || !ht_fdcan_motor::parse_reply(r->id, r->data.data(), r->data.size(), d) || !d.kp || !d.kd) {
        RCLCPP_WARN(get_logger(), "[%s] 读取 Kp/Kd 失败", name.c_str());
        continue;
      }
      RCLCPP_INFO(get_logger(), "[%s] 测试后 Kp/Kd = %.1f / %.1f", name.c_str(), *d.kp, *d.kd);
    }
  }

  void on_timer() 
  {
    std::map<std::string, MotorState> states;
    if (mode_ == "mit") 
    {
      const double t = (now() - start_).seconds();
      if (t >= duration_) 
      {
        timer_->cancel();
        report_mit();
        stop_motors();
        done_ = true;  // 由 main 退出循环、先销毁节点再 shutdown
        return;
      }
      if (mit_send_ == "many") 
      {
        // 一拖多运控：每块板一帧（电机多时自动拆成几帧），kp/kd 在帧里，不改电机存的 Kp/Kd 寄存器
        states = send_many([this, t](ht_fdcan_motor::MotorMany& many, ht_fdcan_motor::HtMotor& m) 
        {
          many.pos_vel_tqe_kp_kd_2(m.id(), start_pos_[m.name()] + speed_ * t, speed_, mit_tqe_, mit_kp_, mit_kd_);
        });
      }
      else for (const auto& name : test_motors_) 
      {
        auto s = mgr_.motor(name).set_pos_vel_tqe_kp_kd(start_pos_[name] + speed_ * t, speed_, mit_tqe_, mit_kp_, mit_kd_);
        if (s) 
        {
          states[name] = *s;
          if (!s->errors.empty()) mit_rejected_.insert(name);
        }
      }
    } 
    else if (mode_ == "mixed") 
    {
      if ((now() - start_).seconds() >= duration_) 
      {
        timer_->cancel();
        report_mixed();
        stop_motors();
        done_ = true;
        return;
      }
      states = send_mixed();
    } 
    else if (mode_ == "vel") 
    {
      if ((now() - start_).seconds() >= duration_) 
      {
        timer_->cancel();
        stop_motors();
        done_ = true;  // 由 main 退出循环、先销毁节点再 shutdown
        return;
      }
      std::map<std::string, double> vels;
      for (const auto& name : test_motors_) vels[name] = speed_;
      states = mgr_.set_vel_all(vels);  // 指令帧里带了状态查询，回复就是最新状态
    }
    else 
    {
      states = mgr_.read_all();
      for (auto& [name, m] : extra_motors_) 
      {
        if (auto s = m->read_state()) states[name] = *s;
      }
    }
    if ((now() - last_print_).seconds() < print_period_) return;
    last_print_ = now();
    // 一拖多回复里没有模式号，打印前补读一次完整状态（只在打印时读，不影响控制周期）
    if (mode_ == "mit" && mit_send_ == "many")
      for (auto& [name, st] : states)
        if (auto full = mgr_.motor(name).read_state()) st = *full;
    for (const auto& name : test_motors_) 
    {
      auto it = states.find(name);
      if (it == states.end()) {
        RCLCPP_WARN(get_logger(), "[%s] 本周期无回复", name.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "[%s] %s", name.c_str(), it->second.to_string().c_str());   //打印电机状态数据
      }
    }
  }

  /// 打印运控测试结论：是否进入模式 21、是否被拒绝、转了多少。
  void report_mit() 
  {
    RCLCPP_INFO(get_logger(), "==== 运控模式测试结果 ====");
    // 一拖多的回复只有位置/速度/力矩，不含模式号；停止前补读一次完整状态来确认模式
    if (mit_send_ == "many")
      for (const auto& name : test_motors_) mgr_.motor(name).read_state();
    for (const auto& name : test_motors_) {
      const auto& s = mgr_.motor(name).state();
      const double moved = s.position - start_pos_[name];
      const bool ok = s.valid && s.mode == ht_fdcan_motor::mode::kMit && !mit_rejected_.count(name);
      const std::string ver = mgr_.motor(name).version() ? mgr_.motor(name).version()->str() : "?";
      if (ok) {
        RCLCPP_INFO(get_logger(), "[%s] 固件 %s：模式 %d，位置变化 %+.4f 圈，力矩 %+.3f Nm -> 支持运控", name.c_str(),
                    ver.c_str(), s.mode, moved, s.torque);
      } else {
        RCLCPP_WARN(get_logger(), "[%s] 固件 %s：模式 %d%s -> 运控未生效", name.c_str(), ver.c_str(), s.mode,
                    mit_rejected_.count(name) ? "，电机拒绝写寄存器" : "");
      }
    }
  }

  MotorManager mgr_;
  std::vector<std::string> test_motors_;
  std::string mode_;
  double speed_ = 0, duration_ = 0, max_speed_ = 0, print_period_ = 0.5;
  double mit_kp_ = 0, mit_kd_ = 0, mit_tqe_ = 0;
  std::map<std::string, double> start_pos_;
  std::set<std::string> mit_rejected_;
  std::map<std::string, MixedCmd> mixed_;
  std::map<std::string, std::unique_ptr<ht_fdcan_motor::HtMotor>> extra_motors_;  // status 模式扫描到的未配置电机
  int lat_cycles_ = 1000;                  // latency 模式周期数
  std::string lat_cmd_ = "read", lat_csv_;  // latency 模式指令类型、CSV 路径
  double lat_max_tqe_ = 1.0;               // latency many 模式的最大力矩（Nm）
  std::string mit_send_ = "many";          // mit 模式发送方式：many 一拖多 / single 逐台
  // 一拖多控制器（每块板一个）及其包含的电机，mit(many) 和 latency(many) 模式使用
  std::vector<std::pair<std::unique_ptr<ht_fdcan_motor::MotorMany>, std::vector<ht_fdcan_motor::HtMotor*>>>
      many_;  // latency many 模式每块板一个
  bool moving_ = false;
  bool done_ = false;
  rclcpp::Time start_, last_print_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int ret = 0;
  {
    std::shared_ptr<MotorTestNode> node;
    try {
      node = std::make_shared<MotorTestNode>();
      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(node);
      while (rclcpp::ok() && !node->done()) exec.spin_once(100ms);
    } catch (const std::exception& e) {
      RCLCPP_FATAL(rclcpp::get_logger("ht_fdcan_motor"), "%s", e.what());
      ret = 1;
    }
    // Ctrl+C 退出时电机可能还在转，这里补发停止
    if (node && node->moving()) node->stop_motors();
    // 先在 context 有效时销毁节点，再 shutdown。
    // 反过来（先 shutdown 再析构节点）时，FastDDS 销毁服务会卡在发送报文上，进程无法退出。
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return ret;
}
