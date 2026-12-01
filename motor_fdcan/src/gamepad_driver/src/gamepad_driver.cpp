#include "gamepad_driver/gamepad_driver.hpp"

#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <stdexcept>

namespace fs = std::filesystem;

namespace gamepad_driver {

// ---------------- 名字 ----------------
const char* button_name(Button b) {
  static const char* names[kButtonCount] = {
      "A", "B", "X", "Y", "LB", "RB", "LT", "RT", "BACK", "START", "HOME", "LS", "RS",
      "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT"};
  const int i = static_cast<int>(b);
  return (i >= 0 && i < kButtonCount) ? names[i] : "?";
}

const char* axis_name(Axis a) {
  static const char* names[kAxisCount] = {"LX", "LY", "RX", "RY", "LT", "RT"};
  const int i = static_cast<int>(a);
  return (i >= 0 && i < kAxisCount) ? names[i] : "?";
}

std::string key_code_name(int code) {
  static const std::map<int, const char*> names = {
      {0x120, "BTN_TRIGGER"}, {0x121, "BTN_THUMB"}, {0x122, "BTN_THUMB2"}, {0x123, "BTN_TOP"},
      {0x124, "BTN_TOP2"}, {0x125, "BTN_PINKIE"}, {0x126, "BTN_BASE"}, {0x127, "BTN_BASE2"},
      {0x128, "BTN_BASE3"}, {0x129, "BTN_BASE4"}, {0x12A, "BTN_BASE5"}, {0x12B, "BTN_BASE6"},
      {0x12F, "BTN_DEAD"}, {0x130, "BTN_SOUTH"}, {0x131, "BTN_EAST"}, {0x132, "BTN_C"},
      {0x133, "BTN_NORTH"}, {0x134, "BTN_WEST"}, {0x135, "BTN_Z"}, {0x136, "BTN_TL"},
      {0x137, "BTN_TR"}, {0x138, "BTN_TL2"}, {0x139, "BTN_TR2"}, {0x13A, "BTN_SELECT"},
      {0x13B, "BTN_START"}, {0x13C, "BTN_MODE"}, {0x13D, "BTN_THUMBL"}, {0x13E, "BTN_THUMBR"},
      {0x220, "BTN_DPAD_UP"}, {0x221, "BTN_DPAD_DOWN"}, {0x222, "BTN_DPAD_LEFT"}, {0x223, "BTN_DPAD_RIGHT"}};
  auto it = names.find(code);
  if (it != names.end()) return it->second;
  char buf[16];
  std::snprintf(buf, sizeof(buf), "KEY_0x%03x", code);
  return buf;
}

std::string abs_code_name(int code) {
  static const std::map<int, const char*> names = {
      {0x00, "ABS_X"}, {0x01, "ABS_Y"}, {0x02, "ABS_Z"}, {0x03, "ABS_RX"}, {0x04, "ABS_RY"},
      {0x05, "ABS_RZ"}, {0x06, "ABS_THROTTLE"}, {0x07, "ABS_RUDDER"}, {0x08, "ABS_WHEEL"},
      {0x09, "ABS_GAS"}, {0x0A, "ABS_BRAKE"}, {0x10, "ABS_HAT0X"}, {0x11, "ABS_HAT0Y"},
      {0x12, "ABS_HAT1X"}, {0x13, "ABS_HAT1Y"}};
  auto it = names.find(code);
  if (it != names.end()) return it->second;
  char buf[16];
  std::snprintf(buf, sizeof(buf), "ABS_0x%02x", code);
  return buf;
}

// ---------------- 映射表 ----------------
//
// standard：Linux 手柄标准布局（Documentation/input/gamepad.rst），hid-playstation / hid-sony 遵守。
//   本机 DS4（054c:09cc，hid-playstation）实测 2026-11-30：13 个按键、8 个轴，摇杆和扳机范围 0~255。
// generic：DS4 走 hid-generic（Jetson 上没有编 hid-playstation 时）。按键编码就是 HID 报告里的按钮序号：
//   □=0x130 ×=0x131 ○=0x132 △=0x133 L1=0x134 R1=0x135 L2=0x136 R2=0x137 Share=0x138 Options=0x139
//   L3=0x13a R3=0x13b PS=0x13c；右摇杆是 ABS_Z / ABS_RZ，扳机是 ABS_RX / ABS_RY。
//   其中 ×○□△ L1 R1 Options 和 ABS_Z 与 scripts/gamepad_mapping_test.py 里 Jetson 实测一致，其余按 DS4 HID 报告
//   格式推定，到 Jetson 上要用 gamepad_test_node 逐个按键核对。
const std::vector<Layout>& layouts() {
  static const std::vector<Layout> all = [] {
    std::vector<Layout> v;

    Layout s;
    s.name = "standard";
    s.buttons = {{BTN_SOUTH, Button::A}, {BTN_EAST, Button::B}, {BTN_WEST, Button::X}, {BTN_NORTH, Button::Y},
                 {BTN_TL, Button::LB}, {BTN_TR, Button::RB}, {BTN_TL2, Button::LT}, {BTN_TR2, Button::RT},
                 {BTN_SELECT, Button::BACK}, {BTN_START, Button::START}, {BTN_MODE, Button::HOME},
                 {BTN_THUMBL, Button::LS}, {BTN_THUMBR, Button::RS},
                 {BTN_DPAD_UP, Button::DPAD_UP}, {BTN_DPAD_DOWN, Button::DPAD_DOWN},
                 {BTN_DPAD_LEFT, Button::DPAD_LEFT}, {BTN_DPAD_RIGHT, Button::DPAD_RIGHT}};
    s.axes[static_cast<int>(Axis::LX)] = {ABS_X, true, false};
    s.axes[static_cast<int>(Axis::LY)] = {ABS_Y, true, false};
    s.axes[static_cast<int>(Axis::RX)] = {ABS_RX, true, false};
    s.axes[static_cast<int>(Axis::RY)] = {ABS_RY, true, false};
    s.axes[static_cast<int>(Axis::LT)] = {ABS_Z, false, true};
    s.axes[static_cast<int>(Axis::RT)] = {ABS_RZ, false, true};
    s.hat_x = ABS_HAT0X;
    s.hat_y = ABS_HAT0Y;
    v.push_back(s);

    Layout g;
    g.name = "generic";
    g.buttons = {{0x131, Button::A}, {0x132, Button::B}, {0x130, Button::X}, {0x133, Button::Y},
                 {0x134, Button::LB}, {0x135, Button::RB}, {0x136, Button::LT}, {0x137, Button::RT},
                 {0x138, Button::BACK}, {0x139, Button::START}, {0x13C, Button::HOME},
                 {0x13A, Button::LS}, {0x13B, Button::RS}};
    g.axes[static_cast<int>(Axis::LX)] = {ABS_X, true, false};
    g.axes[static_cast<int>(Axis::LY)] = {ABS_Y, true, false};
    g.axes[static_cast<int>(Axis::RX)] = {ABS_Z, true, false};
    g.axes[static_cast<int>(Axis::RY)] = {ABS_RZ, true, false};
    g.axes[static_cast<int>(Axis::LT)] = {ABS_RX, false, true};
    g.axes[static_cast<int>(Axis::RT)] = {ABS_RY, false, true};
    g.hat_x = ABS_HAT0X;
    g.hat_y = ABS_HAT0Y;
    v.push_back(g);
    return v;
  }();
  return all;
}

std::string layout_for_driver(const std::string& driver) {
  if (driver == "playstation" || driver == "hid-playstation" || driver == "sony" || driver == "hid-sony")
    return "standard";
  if (driver == "hid-generic") return "generic";
  return "";
}

static const Layout* find_layout(const std::string& name) {
  for (const auto& l : layouts())
    if (l.name == name) return &l;
  return nullptr;
}

// ---------------- 设备查找 ----------------
namespace {

constexpr int kKeyMax = 0x300;
constexpr int kAbsMax = 0x40;

bool test_bit(const uint8_t* bits, int i) { return bits[i / 8] & (1u << (i % 8)); }

/// sysfs 里查 eventN 用的内核驱动名。
std::string driver_of(const std::string& path) {
  std::error_code ec;
  const fs::path real = fs::canonical(path, ec);
  const std::string node = (ec ? fs::path(path) : real).filename().string();
  const fs::path link = fs::read_symlink("/sys/class/input/" + node + "/device/device/driver", ec);
  return ec ? "未知" : link.filename().string();
}

/// /dev/input/event* 按序号排序。
std::vector<std::string> event_devices() {
  std::vector<std::pair<int, std::string>> found;
  std::error_code ec;
  for (const auto& e : fs::directory_iterator("/dev/input", ec)) {
    const std::string name = e.path().filename().string();
    if (name.rfind("event", 0) != 0) continue;
    try {
      found.emplace_back(std::stoi(name.substr(5)), e.path().string());
    } catch (const std::exception&) {
    }
  }
  std::sort(found.begin(), found.end());
  std::vector<std::string> out;
  for (auto& f : found) out.push_back(f.second);
  return out;
}

const char* kPermissionHint =
    "找到了手柄但没有读权限：sudo usermod -aG input $USER 后重新登录，或者装 udev 规则（见 config/99-gamepad.rules）";

}  // namespace

// ---------------- GamepadDriver ----------------
GamepadDriver::~GamepadDriver() { stop(); }

void GamepadDriver::start(const Options& options, Callback cb) {
  if (options.layout != "auto" && !find_layout(options.layout))
    throw std::invalid_argument("不认识的映射表 " + options.layout + "（可选 auto / standard / generic）");
  stop();
  opt_ = options;
  cb_ = std::move(cb);
  running_ = true;
  thread_ = std::thread([this] { run(); });
}

void GamepadDriver::stop() {
  running_ = false;
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  close_device();
}

bool GamepadDriver::wait_for_state(GamepadState& out, std::chrono::microseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock, timeout, [&] { return !running_ || latest_.seq > out.seq; });
  if (latest_.seq <= out.seq) return false;
  out = latest_;
  return true;
}

GamepadState GamepadDriver::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

DeviceInfo GamepadDriver::device() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return info_;
}

std::string GamepadDriver::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void GamepadDriver::set_error(const std::string& msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  last_error_ = msg;
}

void GamepadDriver::emit(const GamepadEvent& e) {
  if (!cb_) return;
  try {
    cb_(e);
  } catch (const std::exception&) {
    // 回调出错不能让读取线程退出
  }
}

bool GamepadDriver::open_device() {
  const std::vector<std::string> candidates = opt_.device.empty() ? event_devices() : std::vector<std::string>{opt_.device};
  bool denied = false;
  for (const auto& path : candidates) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      if (errno == EACCES || errno == EPERM) denied = true;
      continue;
    }
    uint8_t keybits[kKeyMax / 8] = {}, absbits[kAbsMax / 8] = {};
    if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits) < 0 ||
        ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(absbits)), absbits) < 0) {
      ::close(fd);
      continue;
    }
    // 手柄的判断：有手柄按键（0x120~0x13f），且有左摇杆 ABS_X / ABS_Y。
    // 这样会排除 DS4 附带的陀螺仪、触摸板，以及键盘鼠标。
    bool has_btn = false;
    for (int c = 0x120; c < 0x140; ++c) has_btn = has_btn || test_bit(keybits, c);
    if (!has_btn || !test_bit(absbits, ABS_X) || !test_bit(absbits, ABS_Y)) {
      ::close(fd);
      continue;
    }

    DeviceInfo info;
    info.path = path;
    char name[256] = {};
    ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name);
    info.name = name;
    input_id id{};
    if (ioctl(fd, EVIOCGID, &id) == 0) {
      info.vendor = id.vendor;
      info.product = id.product;
    }
    info.driver = driver_of(path);
    for (int c = 0x100; c < kKeyMax; ++c)
      if (test_bit(keybits, c)) info.key_codes.push_back(c);
    for (int c = 0; c < kAbsMax; ++c)
      if (test_bit(absbits, c)) info.abs_codes.push_back(c);

    std::string layout_name = opt_.layout;
    if (layout_name == "auto") {
      layout_name = layout_for_driver(info.driver);
      if (layout_name.empty()) layout_name = "standard";  // 新内核的手柄驱动基本都遵守标准布局
    }
    layout_ = find_layout(layout_name);
    info.layout = layout_name;

    key_to_button_.fill(-1);
    abs_to_axis_.fill(-1);
    key_raw_.fill(INT_MIN);
    abs_raw_.fill(INT_MIN);
    abs_range_.fill({0, 0});
    for (const auto& [code, b] : layout_->buttons)
      if (code >= 0 && code < kKeyMax) key_to_button_[code] = static_cast<int>(b);
    for (int a = 0; a < kAxisCount; ++a) {
      const int code = layout_->axes[a].code;
      if (code >= 0 && code < kAbsMax) abs_to_axis_[code] = a;
    }
    for (int c : info.abs_codes) {
      input_absinfo ai{};
      if (ioctl(fd, EVIOCGABS(c), &ai) == 0) abs_range_[c] = {ai.minimum, ai.maximum};
    }

    fd_ = fd;
    dropping_ = false;
    pending_ = GamepadState{};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_.seq = latest_.seq;
      info_ = info;
      last_error_.clear();
    }
    sync_state(false);
    commit();
    return true;
  }
  set_error(denied ? kPermissionHint : (opt_.device.empty() ? "没有找到手柄" : opt_.device + " 打不开或不是手柄"));
  return false;
}

void GamepadDriver::close_device() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

void GamepadDriver::sync_state(bool notify) {
  uint8_t keystate[kKeyMax / 8] = {};
  if (ioctl(fd_, EVIOCGKEY(sizeof(keystate)), keystate) >= 0) {
    std::vector<int> codes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      codes = info_.key_codes;
    }
    for (int c : codes) handle_key(c, test_bit(keystate, c) ? 1 : 0, notify);
  }
  for (int c = 0; c < kAbsMax; ++c) {
    if (abs_range_[c].first == 0 && abs_range_[c].second == 0) continue;
    input_absinfo ai{};
    if (ioctl(fd_, EVIOCGABS(c), &ai) == 0) handle_abs(c, ai.value, notify);
  }
}

void GamepadDriver::handle_key(int code, int value, bool notify) {
  if (code < 0 || code >= kKeyMax || value == 2) return;  // 2 是长按自动重复
  if (key_raw_[code] == value) return;
  key_raw_[code] = value;
  const int logical = key_to_button_[code];
  if (logical >= 0) pending_.buttons[logical] = value != 0;
  if (notify) emit({GamepadEvent::BUTTON, code, logical, value, value ? 1.0f : 0.0f});
}

float GamepadDriver::normalize(int code, int raw, bool trigger) const {
  const auto [lo, hi] = abs_range_[code];
  if (hi <= lo) return 0.0f;
  const float t = std::clamp(static_cast<float>(raw - lo) / static_cast<float>(hi - lo), 0.0f, 1.0f);
  return trigger ? t : 2.0f * t - 1.0f;
}

void GamepadDriver::handle_abs(int code, int value, bool notify) {
  if (code < 0 || code >= kAbsMax) return;
  if (abs_raw_[code] == value) return;
  abs_raw_[code] = value;

  // 十字键：HAT 轴拆成两个逻辑按键（-1 左 / 上，+1 右 / 下）
  if (code == layout_->hat_x || code == layout_->hat_y) {
    const bool is_x = code == layout_->hat_x;
    const Button neg = is_x ? Button::DPAD_LEFT : Button::DPAD_UP;
    const Button pos = is_x ? Button::DPAD_RIGHT : Button::DPAD_DOWN;
    for (const auto& [b, on] : {std::pair{neg, value < 0}, std::pair{pos, value > 0}}) {
      bool& cur = pending_.buttons[static_cast<int>(b)];
      if (cur == on) continue;
      cur = on;
      if (notify) emit({GamepadEvent::BUTTON, code, static_cast<int>(b), value, on ? 1.0f : 0.0f});
    }
    return;
  }

  const int logical = abs_to_axis_[code];
  float v;
  if (logical >= 0) {
    const AxisMap& m = layout_->axes[logical];
    v = normalize(code, value, m.trigger);
    if (m.invert) v = -v;
    pending_.axes[logical] = v;
  } else {
    v = normalize(code, value, false);
  }
  if (notify) emit({GamepadEvent::AXIS, code, logical, value, v});
}

void GamepadDriver::commit() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.seq = latest_.seq + 1;
    pending_.stamp = Clock::now();
    pending_.connected = true;
    latest_ = pending_;
  }
  cv_.notify_all();
}

void GamepadDriver::disconnect(const std::string& reason) {
  close_device();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    GamepadState s;  // 断开时按键全松开、摇杆归零，上层拿到的就是安全值
    s.seq = latest_.seq + 1;
    s.stamp = Clock::now();
    latest_ = s;
    info_ = DeviceInfo{};
    last_error_ = reason;
  }
  cv_.notify_all();
  emit({GamepadEvent::DISCONNECTED, -1, -1, 0, 0.0f});
}

void GamepadDriver::run() {
  input_event buf[64];
  while (running_) {
    if (fd_ < 0) {
      if (!open_device()) {
        for (int i = 0; i < 5 && running_; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      emit({GamepadEvent::CONNECTED, -1, -1, 0, 0.0f});
    }

    pollfd pfd{fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, 100);
    if (r < 0) {
      if (errno == EINTR) continue;
      disconnect(std::string("poll 失败: ") + std::strerror(errno));
      continue;
    }
    if (r == 0) continue;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      disconnect("手柄断开");
      continue;
    }

    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) continue;
      disconnect(errno == ENODEV ? "手柄断开" : std::string("读取失败: ") + std::strerror(errno));
      continue;
    }
    const size_t count = static_cast<size_t>(n) / sizeof(input_event);
    for (size_t i = 0; i < count; ++i) {
      const input_event& ev = buf[i];
      if (ev.type == EV_SYN) {
        if (ev.code == SYN_DROPPED) {
          dropping_ = true;  // 内核缓冲区溢出，后面的事件不完整
        } else if (ev.code == SYN_REPORT) {
          if (dropping_) {
            dropping_ = false;
            sync_state(true);  // 重新读一遍完整状态
          }
          commit();
        }
        continue;
      }
      if (dropping_) continue;
      if (ev.type == EV_KEY) handle_key(ev.code, ev.value, true);
      else if (ev.type == EV_ABS) handle_abs(ev.code, ev.value, true);
    }
  }
}

}  // namespace gamepad_driver
