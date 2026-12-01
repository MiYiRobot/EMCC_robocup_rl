#include "ht_fdcan_motor/fdcanusb_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <set>
#include <sstream>

namespace ht_fdcan_motor {

namespace {

using Clock = std::chrono::steady_clock;

bool is_hex(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isxdigit(c); });
}

}  // namespace

std::vector<std::string> list_fdcanusb_devices() {
  namespace fs = std::filesystem;
  const fs::path dir("/dev/serial/by-id");
  std::vector<std::string> found;
  std::error_code ec;
  if (fs::is_directory(dir, ec)) {
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
      const std::string name = entry.path().filename().string();
      if (name.find("fdcanusb") != std::string::npos) found.push_back(entry.path().string());
    }
  }
  std::sort(found.begin(), found.end());
  return found;
}

std::string normalize_device(const std::string& device) {
  if (device.empty() || device.find('/') != std::string::npos) return device;
  return "/dev/" + device;
}

std::string canonical_device(const std::string& device) {
  std::error_code ec;
  const auto p = std::filesystem::canonical(device, ec);
  return ec ? device : p.string();
}

FdcanusbPort::~FdcanusbPort() { close(); }

bool FdcanusbPort::open(const std::string& device) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  if (device.empty()) {
    const auto found = list_fdcanusb_devices();
    device_ = found.empty() ? "/dev/ttyACM0" : found.front();
  } else {
    device_ = device;
  }
  fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    last_error_ = "打开 " + device_ + " 失败: " + std::strerror(errno) +
                  (errno == EACCES ? "（当前用户需在 dialout 组）" : "");
    return false;
  }
  // 原始模式：不做行缓冲、回显和字符转换。USB 虚拟串口的波特率不影响实际速度。
  termios tio{};
  if (tcgetattr(fd_, &tio) == 0) {
    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd_, TCSANOW, &tio);
  }
  tcflush(fd_, TCIOFLUSH);
  rx_buf_.clear();
  last_error_.clear();
  return true;
}

void FdcanusbPort::close() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool FdcanusbPort::send(const CanFrame& frame) {
  std::lock_guard<std::mutex> lock(mutex_);
  return send_locked(frame);
}

std::optional<CanFrame> FdcanusbPort::receive(std::chrono::microseconds timeout) {
  std::lock_guard<std::mutex> lock(mutex_);
  return receive_locked(timeout);
}

std::vector<CanFrame> FdcanusbPort::transact(const std::vector<CanFrame>& frames, const std::vector<uint8_t>& expected,
                                             std::chrono::microseconds timeout) {
  if (!begin(frames)) return {};
  return finish(expected, timeout);
}

bool FdcanusbPort::begin(const std::vector<CanFrame>& frames) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) return false;
  drain_locked();
  for (const auto& f : frames) {
    if (!send_locked(f)) return false;
  }
  return true;
}

std::vector<CanFrame> FdcanusbPort::finish(const std::vector<uint8_t>& expected, std::chrono::microseconds timeout) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<CanFrame> replies;
  if (fd_ < 0) return replies;
  std::multiset<uint8_t> waiting(expected.begin(), expected.end());
  const auto deadline = Clock::now() + timeout;
  while (!waiting.empty()) {
    const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
    if (left.count() <= 0) break;
    auto r = receive_locked(left);
    if (!r) break;
    const uint8_t source = (r->id >> 8) & 0x7F;
    auto it = waiting.find(source);
    if (it != waiting.end()) {
      waiting.erase(it);
      replies.push_back(std::move(*r));
    }
  }
  return replies;
}

bool FdcanusbPort::send_locked(const CanFrame& frame) {
  if (fd_ < 0) {
    last_error_ = "串口未打开";
    return false;
  }
  if (frame.data.size() > 64) {
    last_error_ = "数据超过 64 字节";
    return false;
  }
  // fdcanusb 根据 ID 大小决定帧类型：ID > 0x7FF 为扩展帧
  if (!frame.extended && frame.id > 0x7FF) {
    last_error_ = "标准帧 ID 不能大于 0x7FF";
    return false;
  }
  std::string line = "can send ";
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%x ", frame.id);
  line += buf;
  for (uint8_t b : frame.data) {
    std::snprintf(buf, sizeof(buf), "%02x", b);
    line += buf;
  }
  // 标志必须写在同一个词里（例如 "BF"），分开写调试器会回 "ERR unknown flag"
  line += " ";
  line += frame.brs ? "B" : "b";
  line += frame.fd ? "F" : "f";
  line += "\n";

  size_t written = 0;
  const auto deadline = Clock::now() + std::chrono::milliseconds(100);  // 串口写不出去时不要无限等待
  while (written < line.size()) {
    const ssize_t n = ::write(fd_, line.data() + written, line.size() - written);
    if (n > 0) {
      written += static_cast<size_t>(n);
    } else if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
      if (Clock::now() >= deadline) {
        last_error_ = "写串口超时（设备不是调试器或调试器无响应）";
        return false;
      }
      pollfd p{fd_, POLLOUT, 0};
      ::poll(&p, 1, 10);
    } else {
      last_error_ = std::string("写串口失败: ") + std::strerror(errno);
      return false;
    }
  }
  return true;
}

std::optional<CanFrame> FdcanusbPort::receive_locked(std::chrono::microseconds timeout) {
  if (fd_ < 0) return std::nullopt;
  const auto deadline = Clock::now() + timeout;
  while (true) {
    // 先处理缓冲区里已有的完整行
    size_t pos;
    while ((pos = rx_buf_.find('\n')) != std::string::npos) {
      std::string line = rx_buf_.substr(0, pos);
      rx_buf_.erase(0, pos + 1);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (auto f = parse_line(line)) return f;
    }
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
    if (deadline <= Clock::now()) return std::nullopt;
    pollfd p{fd_, POLLIN, 0};
    const int ms = static_cast<int>(std::max<int64_t>(left.count(), 1));
    if (::poll(&p, 1, ms) <= 0) {
      if (Clock::now() >= deadline) return std::nullopt;
      continue;
    }
    char buf[4096];
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {
      rx_buf_.append(buf, static_cast<size_t>(n));
    } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
      last_error_ = "读串口失败（调试器是否被拔掉？）";
      return std::nullopt;
    }
  }
}

std::optional<CanFrame> FdcanusbPort::parse_line(const std::string& line) {
  std::istringstream ss(line);
  std::string word;
  if (!(ss >> word)) return std::nullopt;
  if (word == "OK") return std::nullopt;
  if (word != "rcv") {
    last_error_ = "调试器返回: " + line;
    return std::nullopt;
  }
  std::vector<std::string> parts;
  while (ss >> word) parts.push_back(word);
  if (parts.empty() || !is_hex(parts[0])) return std::nullopt;

  CanFrame f;
  f.id = static_cast<uint32_t>(std::stoul(parts[0], nullptr, 16));
  size_t flag_start = 1;
  // 数据字段为偶数长度的十六进制；长度为 0 的帧没有数据字段，直接是标志
  if (parts.size() > 1 && parts[1].size() % 2 == 0 && is_hex(parts[1])) {
    for (size_t i = 0; i + 1 < parts[1].size(); i += 2) {
      f.data.push_back(static_cast<uint8_t>(std::stoul(parts[1].substr(i, 2), nullptr, 16)));
    }
    flag_start = 2;
  }
  f.extended = f.id > 0x7FF;
  f.fd = true;
  f.brs = false;
  for (size_t i = flag_start; i < parts.size(); i++) {
    const std::string& p = parts[i];
    if (p == "E") f.extended = true;
    else if (p == "e") f.extended = false;
    else if (p == "B") f.brs = true;
    else if (p == "b") f.brs = false;
    else if (p == "F") f.fd = true;
    else if (p == "f") f.fd = false;
  }
  return f;
}

void FdcanusbPort::drain_locked() {
  char buf[4096];
  while (::read(fd_, buf, sizeof(buf)) > 0) {
  }
  rx_buf_.clear();
}

}  // namespace ht_fdcan_motor
