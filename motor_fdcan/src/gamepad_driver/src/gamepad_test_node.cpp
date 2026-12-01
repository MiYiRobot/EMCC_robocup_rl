// 手柄测试节点：用 GamepadDriver 读手柄，发布 gamepad_driver/msg/Gamepad，并打印按下的按键和摇杆读数。
//
//   ros2 run gamepad_driver gamepad_test_node
//   ros2 run gamepad_driver gamepad_test_node --ros-args -p device:=/dev/input/event28 -p layout:=generic
//
// 发布：
//   /gamepad  gamepad_driver/msg/Gamepad  输入变化时立即发布，没有变化时按 publish_rate 重发；sensor_data QoS
//
// 连上手柄时会打印设备、内核驱动、选用的映射表，并检查映射表里的按键 / 轴这个手柄上有没有、静止读数是否正常。
// 换到新系统（例如 Jetson）先跑一遍，逐个按键看打印的逻辑按键名对不对。
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "gamepad_driver/gamepad_driver.hpp"
#include "gamepad_driver/msg/gamepad.hpp"

using namespace std::chrono_literals;
using gamepad_driver::Axis;
using gamepad_driver::Button;
using gamepad_driver::Clock;
using gamepad_driver::GamepadDriver;
using gamepad_driver::GamepadEvent;
using gamepad_driver::GamepadState;
using gamepad_driver::kAxisCount;
using gamepad_driver::kButtonCount;

namespace {

bool btn(const GamepadState& s, Button b) { return s.buttons[static_cast<int>(b)]; }
float ax(const GamepadState& s, Axis a) { return s.axes[static_cast<int>(a)]; }

}  // namespace

class GamepadTestNode : public rclcpp::Node {
 public:
  GamepadTestNode() : Node("gamepad_driver") {
    GamepadDriver::Options opt;
    opt.device = declare_parameter<std::string>("device", "");
    opt.layout = declare_parameter<std::string>("layout", "auto");
    frame_id_ = declare_parameter<std::string>("frame_id", "gamepad");
    const double rate = declare_parameter<double>("publish_rate", 50.0);
    const double print_period = declare_parameter<double>("print_period", 0.2);
    print_raw_ = declare_parameter<bool>("print_raw", false);
    if (!(rate > 0)) throw std::invalid_argument("publish_rate 必须大于零");
    if (!(print_period > 0)) throw std::invalid_argument("print_period 必须大于零");
    period_ = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::duration<double>(1.0 / rate));

    pub_ = create_publisher<gamepad_driver::msg::Gamepad>("/gamepad", rclcpp::SensorDataQoS());

    driver_.start(opt, [this](const GamepadEvent& e) { on_event(e); });
    RCLCPP_INFO(get_logger(), "等待手柄（%s，映射表 %s）", opt.device.empty() ? "自动查找" : opt.device.c_str(),
                opt.layout.c_str());

    print_timer_ = create_wall_timer(std::chrono::duration<double>(print_period), [this] { print_axes(); });
    error_timer_ = create_wall_timer(1s, [this] { print_error(); });
    pub_thread_ = std::thread([this] { publish_loop(); });
  }

  ~GamepadTestNode() override {
    stop_ = true;
    if (pub_thread_.joinable()) pub_thread_.join();
    driver_.stop();
  }

 private:
  // ---------------- 发布 ----------------
  void publish_loop() {
    try {
      GamepadState s;
      auto last_pub = Clock::now();
      while (!stop_ && rclcpp::ok()) {
        const bool fresh = driver_.wait_for_state(s, period_);
        if (!fresh && Clock::now() - last_pub < period_) continue;
        // 新数据用主机接收时刻；没有变化时的重发用当前时刻
        const rclcpp::Time stamp = fresh ? now() - rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                       Clock::now() - s.stamp))
                                         : now();
        publish(s, stamp);
        last_pub = Clock::now();
      }
    } catch (const std::exception& e) {
      // Ctrl+C 后 ROS 上下文已关闭时发布可能抛异常，正常退出即可
      if (rclcpp::ok()) RCLCPP_ERROR(get_logger(), "发布线程异常退出: %s", e.what());
    }
  }

  void publish(const GamepadState& s, const rclcpp::Time& stamp) {
    gamepad_driver::msg::Gamepad m;
    m.header.stamp = stamp;
    m.header.frame_id = frame_id_;
    m.connected = s.connected;
    m.a = btn(s, Button::A);
    m.b = btn(s, Button::B);
    m.x = btn(s, Button::X);
    m.y = btn(s, Button::Y);
    m.lb = btn(s, Button::LB);
    m.rb = btn(s, Button::RB);
    m.lt = btn(s, Button::LT);
    m.rt = btn(s, Button::RT);
    m.back = btn(s, Button::BACK);
    m.start = btn(s, Button::START);
    m.home = btn(s, Button::HOME);
    m.ls = btn(s, Button::LS);
    m.rs = btn(s, Button::RS);
    m.dpad_up = btn(s, Button::DPAD_UP);
    m.dpad_down = btn(s, Button::DPAD_DOWN);
    m.dpad_left = btn(s, Button::DPAD_LEFT);
    m.dpad_right = btn(s, Button::DPAD_RIGHT);
    m.left_x = ax(s, Axis::LX);
    m.left_y = ax(s, Axis::LY);
    m.right_x = ax(s, Axis::RX);
    m.right_y = ax(s, Axis::RY);
    m.left_trigger = ax(s, Axis::LT);
    m.right_trigger = ax(s, Axis::RT);
    pub_->publish(m);
  }

  // ---------------- 打印 ----------------
  // on_event 在驱动的后台线程里调用，print_* 在 ROS 定时器里调用，用 print_mutex_ 防止输出交错
  void on_event(const GamepadEvent& e) {
    std::lock_guard<std::mutex> lock(print_mutex_);
    switch (e.type) {
      case GamepadEvent::CONNECTED:
        describe();
        break;
      case GamepadEvent::DISCONNECTED:
        std::printf("\n[手柄] 断开了，插回去会自动重连\n");
        last_axes_.fill(NAN);
        break;
      case GamepadEvent::BUTTON: {
        const bool from_hat = e.code < 0x100;  // 十字键来自 HAT 轴
        const std::string raw = from_hat ? gamepad_driver::abs_code_name(e.code) + "=" + std::to_string(e.raw_value)
                                         : gamepad_driver::key_code_name(e.code) + " 0x" + hex(e.code);
        if (print_raw_) std::printf("  原始 按键 %-14s %d\n", raw.c_str(), e.raw_value);
        const char* name = e.logical >= 0 ? gamepad_driver::button_name(static_cast<Button>(e.logical)) : "未映射";
        std::printf("[按键] %s %-10s（%s）\n", e.value > 0 ? "按下" : "松开", name, raw.c_str());
        break;
      }
      case GamepadEvent::AXIS:
        if (print_raw_) {
          const char* name = e.logical >= 0 ? gamepad_driver::axis_name(static_cast<Axis>(e.logical)) : "未映射";
          std::printf("  原始 轴   %-14s %4d -> %-6s %+.3f\n", gamepad_driver::abs_code_name(e.code).c_str(),
                      e.raw_value, name, e.value);
        }
        break;
    }
    std::fflush(stdout);
  }

  /// 连上手柄时打印设备信息、映射表，并检查映射是否对得上这个手柄。
  void describe() {
    const auto info = driver_.device();
    const auto state = driver_.latest();
    const gamepad_driver::Layout* layout = nullptr;
    for (const auto& l : gamepad_driver::layouts())
      if (l.name == info.layout) layout = &l;
    if (!layout) return;
    const auto has = [](const std::vector<int>& v, int c) { return std::find(v.begin(), v.end(), c) != v.end(); };

    std::printf("\n[手柄] %s  %04x:%04x  %s\n", info.name.c_str(), info.vendor, info.product, info.path.c_str());
    const std::string auto_layout = gamepad_driver::layout_for_driver(info.driver);
    std::printf("[手柄] 内核驱动 %s -> 映射表 %s%s\n", info.driver.c_str(), info.layout.c_str(),
                auto_layout.empty() ? "（这个驱动没有内置映射表，暂按 standard，请逐个按键核对）" : "");

    int warnings = 0;
    std::printf("[映射] 按键：");
    std::vector<int> mapped;
    for (const auto& [code, b] : layout->buttons) {
      if (!has(info.key_codes, code)) continue;  // 例如 standard 表里的 BTN_DPAD_*，DS4 用 HAT 轴代替
      std::printf(" %s=%s", gamepad_driver::button_name(b), gamepad_driver::key_code_name(code).c_str());
      mapped.push_back(code);
    }
    if (has(info.abs_codes, layout->hat_x) && has(info.abs_codes, layout->hat_y))
      std::printf(" 十字键=%s/%s", gamepad_driver::abs_code_name(layout->hat_x).c_str(),
                  gamepad_driver::abs_code_name(layout->hat_y).c_str());
    std::printf("\n[映射] 轴：  ");
    for (int a = 0; a < kAxisCount; ++a) {
      const auto& m = layout->axes[a];
      std::printf(" %s=%s%s", gamepad_driver::axis_name(static_cast<Axis>(a)),
                  m.invert ? "-" : "", gamepad_driver::abs_code_name(m.code).c_str());
    }
    std::printf("\n");

    // 检查 1：映射表里的必要按键 / 轴，这个手柄上有没有
    for (Button b : {Button::A, Button::B, Button::X, Button::Y, Button::LB, Button::RB, Button::START}) {
      bool found = false;
      for (const auto& [code, lb] : layout->buttons) found = found || (lb == b && has(info.key_codes, code));
      if (!found) {
        std::printf("[警告] 按键 %s 在这个手柄上找不到对应编码\n", gamepad_driver::button_name(b));
        ++warnings;
      }
    }
    for (int a = 0; a < kAxisCount; ++a) {
      const auto& m = layout->axes[a];
      if (!has(info.abs_codes, m.code)) {
        std::printf("[警告] 轴 %s 配的 %s 这个手柄上没有\n", gamepad_driver::axis_name(static_cast<Axis>(a)),
                    gamepad_driver::abs_code_name(m.code).c_str());
        ++warnings;
        continue;
      }
      // 检查 2：静止读数。摇杆应在 0 附近、扳机应在 0 附近；对不上说明摇杆和扳机配反了，换了驱动最常见
      const float v = state.axes[a];
      if (std::fabs(v) > (m.trigger ? 0.3f : 0.5f)) {
        std::printf("[警告] 轴 %s（%s）静止读数 %+.2f，%s\n", gamepad_driver::axis_name(static_cast<Axis>(a)),
                    gamepad_driver::abs_code_name(m.code).c_str(), v,
                    m.trigger ? "像是摇杆而不是扳机（或者扳机正按着）" : "像是扳机而不是摇杆（或者摇杆正推着）");
        ++warnings;
      }
    }
    // 手柄上有、但映射表没用到的手柄按键
    std::string unmapped;
    for (int c : info.key_codes)
      if (c >= 0x120 && c < 0x140 && !has(mapped, c)) unmapped += " " + gamepad_driver::key_code_name(c);
    if (!unmapped.empty()) std::printf("[映射] 未映射的按键：%s\n", unmapped.c_str());

    if (warnings)
      std::printf("[检查] 有 %d 个警告，映射可能不对，用 layout 参数换映射表或逐个按键核对\n", warnings);
    else
      std::printf("[检查] 映射和静止读数正常\n");
    std::printf("逐个按键，看打印的按键名对不对；推摇杆看读数（左推 / 上推为正）。Ctrl-C 退出。\n\n");
    last_axes_.fill(NAN);
  }

  /// 摇杆 / 扳机读数，变化超过 0.02 才打印。
  void print_axes() {
    const auto s = driver_.latest();
    if (!s.connected) return;
    std::lock_guard<std::mutex> lock(print_mutex_);
    bool changed = false;
    for (int a = 0; a < kAxisCount; ++a)
      changed = changed || !(std::fabs(s.axes[a] - last_axes_[a]) < 0.02f);  // NaN 也算变化
    if (!changed) return;
    last_axes_ = s.axes;
    std::printf("[摇杆] LX %+.2f  LY %+.2f  RX %+.2f  RY %+.2f  | 扳机 LT %.2f  RT %.2f\n", ax(s, Axis::LX),
                ax(s, Axis::LY), ax(s, Axis::RX), ax(s, Axis::RY), ax(s, Axis::LT), ax(s, Axis::RT));
    std::fflush(stdout);
  }

  /// 没连上时，错误信息变化才打印一次（例如没有权限）。
  void print_error() {
    if (driver_.latest().connected) {
      last_error_.clear();
      return;
    }
    const auto err = driver_.last_error();
    if (err.empty() || err == last_error_) return;
    last_error_ = err;
    RCLCPP_WARN(get_logger(), "%s，后台继续查找", err.c_str());
  }

  static std::string hex(int v) {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%03x", v);
    return buf;
  }

  GamepadDriver driver_;
  std::string frame_id_;
  bool print_raw_ = false;
  std::chrono::microseconds period_{20000};
  rclcpp::Publisher<gamepad_driver::msg::Gamepad>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr print_timer_, error_timer_;
  std::thread pub_thread_;
  std::atomic<bool> stop_{false};
  std::mutex print_mutex_;
  std::array<float, kAxisCount> last_axes_{NAN, NAN, NAN, NAN, NAN, NAN};
  std::string last_error_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int ret = 0;
  try {
    auto node = std::make_shared<GamepadTestNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "gamepad_test_node 退出: %s\n", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
