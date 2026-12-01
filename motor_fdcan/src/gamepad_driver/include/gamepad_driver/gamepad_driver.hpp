// 游戏手柄驱动：读 Linux evdev 接口（/dev/input/event*）。不依赖 ROS，其他程序可直接链接使用。
//
// 为什么只用 evdev：/dev/input/js* 需要 joydev 内核模块，Jetson 等精简系统上经常没有；evdev 一定有。
//
// 防错位的做法：同一个手柄在不同内核驱动下给的按键 / 轴编码不同（例如本机 DS4 走 hid-playstation，
// Jetson 上走 hid-generic）。驱动先从 sysfs 查出内核驱动名，选对应的映射表（见 layouts()），
// 把原始编码换成固定的逻辑按键 Button / 逻辑轴 Axis。上层只用逻辑按键，换系统也不会错位。
// 按键按位置命名（Xbox 习惯）：A 下、B 右、X 左、Y 上，对应 DS4 的 × ○ □ △。
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gamepad_driver {

using Clock = std::chrono::steady_clock;

/// 逻辑按键（按位置命名）。
enum class Button : int {
  A = 0,      // 下   DS4 ×
  B,          // 右   DS4 ○
  X,          // 左   DS4 □
  Y,          // 上   DS4 △
  LB,         // L1
  RB,         // R1
  LT,         // L2 扳机按下（数字量）
  RT,         // R2 扳机按下（数字量）
  BACK,       // Share / Select / -
  START,      // Options / Start / +
  HOME,       // PS / Home
  LS,         // 左摇杆按下
  RS,         // 右摇杆按下
  DPAD_UP,
  DPAD_DOWN,
  DPAD_LEFT,
  DPAD_RIGHT,
  COUNT
};

/// 逻辑轴。摇杆归一化到 [-1, 1]，「左推 / 上推」为正（与 sensor_msgs/Joy 习惯一致）；扳机归一化到 [0, 1]。
enum class Axis : int {
  LX = 0,     // 左摇杆左右，左为正
  LY,         // 左摇杆上下，上为正
  RX,         // 右摇杆左右，左为正
  RY,         // 右摇杆上下，上为正
  LT,         // L2 扳机，松开 0、按到底 1
  RT,         // R2 扳机
  COUNT
};

constexpr int kButtonCount = static_cast<int>(Button::COUNT);
constexpr int kAxisCount = static_cast<int>(Axis::COUNT);

const char* button_name(Button b);
const char* axis_name(Axis a);
/// Linux 输入编码名（linux/input-event-codes.h），例如 0x130 -> "BTN_SOUTH"。
std::string key_code_name(int code);
std::string abs_code_name(int code);

/// 一条轴映射。
struct AxisMap {
  int code = -1;          // ABS_* 编码，-1 表示该手柄没有
  bool invert = false;    // true：取反，让「左推 / 上推」为正
  bool trigger = false;   // true：扳机，归一化到 [0, 1]
};

/// 一个映射表：原始编码 -> 逻辑按键 / 轴。
struct Layout {
  std::string name;
  std::vector<std::pair<int, Button>> buttons;   // (KEY/BTN 编码, 逻辑按键)
  std::array<AxisMap, kAxisCount> axes{};
  int hat_x = -1, hat_y = -1;                    // 十字键用的 ABS_HAT 轴（-1 左/上，+1 右/下），-1 表示没有
};

/// 内置映射表：standard（hid-playstation / hid-sony）、generic（hid-generic）。
const std::vector<Layout>& layouts();
/// 内核驱动名 -> 映射表名；不认识返回空字符串。
std::string layout_for_driver(const std::string& driver);

/// 一组手柄状态（每个 SYN_REPORT 产生一组）。
struct GamepadState {
  uint64_t seq = 0;                       // 序号，从 1 递增；0 表示还没有数据
  Clock::time_point stamp;                // 主机收到这组数据的时刻
  bool connected = false;
  std::array<bool, kButtonCount> buttons{};
  std::array<float, kAxisCount> axes{};
};

/// 单个输入变化，给回调用（例如测试节点打印「按下了哪个键」）。
struct GamepadEvent {
  enum Type { BUTTON, AXIS, CONNECTED, DISCONNECTED } type = BUTTON;
  int code = -1;          // 原始编码（BUTTON / AXIS）
  int logical = -1;       // 逻辑按键或逻辑轴序号，-1 表示映射表里没有（未映射）
  int raw_value = 0;      // 原始数值
  float value = 0.0f;     // BUTTON：0/1；AXIS：归一化后的值
};

/// 当前连接的设备信息。
struct DeviceInfo {
  std::string path;       // /dev/input/eventN
  std::string name;       // 设备名
  std::string driver;     // 内核驱动名
  std::string layout;     // 使用的映射表
  uint16_t vendor = 0, product = 0;
  std::vector<int> key_codes, abs_codes;   // 设备上所有手柄按键 / 轴的原始编码
};

/**
 * @brief 手柄驱动。start() 后在后台线程读 evdev，手柄拔掉后每 0.5 秒自动重新查找。
 * @note 所有公开函数线程安全。回调在后台线程里调用，不要在回调里做耗时操作。
 */
class GamepadDriver {
 public:
  struct Options {
    std::string device;          // 设备路径（event* 或 /dev/input/by-id/...）；空表示自动查找第一个手柄
    std::string layout = "auto"; // 映射表：auto 按内核驱动自动选，或 standard / generic
  };
  using Callback = std::function<void(const GamepadEvent&)>;

  GamepadDriver() = default;
  ~GamepadDriver();
  GamepadDriver(const GamepadDriver&) = delete;
  GamepadDriver& operator=(const GamepadDriver&) = delete;

  /**
   * @brief 启动后台读取线程。
   * @throw std::invalid_argument layout 名字不认识
   */
  void start(const Options& options, Callback cb = nullptr);

  /// 停止后台线程并关闭设备。
  void stop();

  /**
   * @brief 等待一组比 out.seq 更新的状态。
   * @return 拿到新状态返回 true，超时或驱动停止返回 false（out 不变）
   */
  bool wait_for_state(GamepadState& out, std::chrono::microseconds timeout);

  /// 立即返回最新状态。
  GamepadState latest() const;

  /// 当前设备信息（未连接时 path 为空）。
  DeviceInfo device() const;

  /// 最近一次错误或提示（例如没有读权限）。
  std::string last_error() const;

 private:
  void run();
  bool open_device();
  void close_device();
  void sync_state(bool notify);            // 用 ioctl 读一遍全部按键和轴，打开设备和 SYN_DROPPED 时调用
  void handle_key(int code, int value, bool notify);
  void handle_abs(int code, int value, bool notify);
  void disconnect(const std::string& reason);
  float normalize(int code, int raw, bool trigger) const;
  void commit();                           // SYN_REPORT：把 pending_ 发布为新状态
  void emit(const GamepadEvent& e);
  void set_error(const std::string& msg);

  Options opt_;
  Callback cb_;
  std::thread thread_;
  std::atomic<bool> running_{false};

  // 以下只在后台线程使用
  int fd_ = -1;
  const Layout* layout_ = nullptr;
  std::array<std::pair<int, int>, 0x40> abs_range_{};   // ABS 编码 -> (min, max)
  std::array<int, 0x300> key_to_button_{};               // KEY 编码 -> 逻辑按键，-1 未映射
  std::array<int, 0x40> abs_to_axis_{};                   // ABS 编码 -> 逻辑轴，-1 未映射
  std::array<int, 0x300> key_raw_{};                      // 原始按键状态，用于去重
  std::array<int, 0x40> abs_raw_{};                       // 原始轴数值，用于去重
  GamepadState pending_;
  bool dropping_ = false;                                 // 收到 SYN_DROPPED，丢弃事件直到下一个 SYN_REPORT

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  GamepadState latest_;
  DeviceInfo info_;
  std::string last_error_;
};

}  // namespace gamepad_driver
