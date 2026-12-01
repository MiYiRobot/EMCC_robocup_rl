#include "hiwonder_imu/imu_driver.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace hiwonder_imu {

namespace {

constexpr size_t kFrameLen = 11;
constexpr uint8_t kHeader = 0x55;
constexpr uint8_t kTypeAcc = 0x51, kTypeGyro = 0x52, kTypeAngle = 0x53, kTypeMag = 0x54;
constexpr double kGravity = 9.80665;
constexpr double kAccScale = 16.0 * kGravity / 32768.0;     // m/s² / LSB
constexpr double kGyroScale = 2000.0 * M_PI / 180.0 / 32768.0;  // rad/s / LSB
constexpr double kAngleScale = M_PI / 32768.0;              // rad / LSB

std::optional<speed_t> baud_constant(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return std::nullopt;
  }
}

Vec3 to_vec(const Frame& f, double scale) {
  return {f.values[0] * scale, f.values[1] * scale, f.values[2] * scale};
}

std::optional<double> age(const std::optional<Clock::time_point>& t, Clock::time_point now) {
  if (!t) return std::nullopt;
  return std::chrono::duration<double>(now - *t).count();
}

}  // namespace

Quat euler_to_quaternion(const Euler& e) {
  const double cr = std::cos(e.roll / 2), sr = std::sin(e.roll / 2);
  const double cp = std::cos(e.pitch / 2), sp = std::sin(e.pitch / 2);
  const double cy = std::cos(e.yaw / 2), sy = std::sin(e.yaw / 2);
  return {sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy,
          cr * cp * sy - sr * sp * cy,
          cr * cp * cy + sr * sp * sy};
}

Euler quaternion_to_euler(const Quat& q) {
  Euler e;
  e.roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  e.pitch = std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
  e.yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  return e;
}

// ---------------- FrameParser ----------------

void FrameParser::feed(const uint8_t* data, size_t len) {
  // 已消费的字节较多时再整体挪动，避免每帧都做 erase
  if (head_ > 4096) {
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(head_));
    head_ = 0;
  }
  buf_.insert(buf_.end(), data, data + len);
}

std::optional<Frame> FrameParser::next() {
  while (buf_.size() - head_ >= 2) {
    const uint8_t* p = buf_.data() + head_;
    if (p[0] != kHeader || p[1] < 0x50 || p[1] > 0x5A) {
      ++head_;
      continue;
    }
    if (buf_.size() - head_ < kFrameLen) break;
    uint8_t sum = 0;
    for (size_t i = 0; i < kFrameLen - 1; ++i) sum = static_cast<uint8_t>(sum + p[i]);
    if (sum != p[kFrameLen - 1]) {
      ++bad_checksums_;
      ++head_;
      continue;
    }
    Frame f;
    f.type = p[1];
    for (int i = 0; i < 3; ++i) {
      f.values[i] = static_cast<int16_t>(static_cast<uint16_t>(p[2 + 2 * i]) |
                                         static_cast<uint16_t>(p[3 + 2 * i]) << 8);
    }
    head_ += kFrameLen;
    return f;
  }
  if (head_ == buf_.size()) {
    buf_.clear();
    head_ = 0;
  }
  return std::nullopt;
}

// ---------------- ImuDriver ----------------

ImuDriver::~ImuDriver() { stop(); }

bool ImuDriver::start(const Options& options) {
  if (!baud_constant(options.baud)) throw std::invalid_argument("不支持的波特率: " + std::to_string(options.baud));
  if (!(options.timeout_sec > 0)) throw std::invalid_argument("timeout_sec 必须大于零");
  stop();
  opt_ = options;
  const bool ok = open_port();
  running_ = true;
  thread_ = std::thread(&ImuDriver::run, this);
  return ok;
}

void ImuDriver::stop() {
  running_ = false;
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  close_port();
}

bool ImuDriver::open_port() {
  const int fd = ::open(opt_.port.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "打开 " + opt_.port + " 失败: " + std::strerror(errno) +
                  (errno == EACCES ? "（当前用户需在 dialout 组）" : "");
    return false;
  }
  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "读取 " + opt_.port + " 串口参数失败: " + std::strerror(errno);
    ::close(fd);
    return false;
  }
  cfmakeraw(&tio);
  const speed_t speed = *baud_constant(opt_.baud);
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "设置 " + opt_.port + " 串口参数失败: " + std::strerror(errno);
    ::close(fd);
    return false;
  }
  tcflush(fd, TCIFLUSH);  // 丢弃打开前积压的旧数据
  fd_ = fd;
  parser_.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  connected_ = true;
  last_error_.clear();
  return true;
}

void ImuDriver::close_port() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  connected_ = false;
  reset_state_locked();
}

void ImuDriver::reset_state_locked() {
  pending_acc_.reset();
  pending_gyro_.reset();
  angle_.reset();
  mag_.reset();
  last_acc_.reset();
  last_gyro_.reset();
}

void ImuDriver::run() {
  auto next_open = Clock::now();
  uint8_t chunk[4096];
  while (running_) {
    if (fd_ < 0) {
      const auto now = Clock::now();
      if (now < next_open) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }
      next_open = now + std::chrono::seconds(1);
      open_port();
      continue;
    }
    pollfd pfd{fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, 100);  // 100 ms 超时，保证 stop() 能及时退出
    if (r < 0) {
      if (errno == EINTR) continue;
    }
    if (r == 0) continue;
    std::string err;
    ssize_t n = 0;
    if (r < 0) {
      err = std::string("poll 失败: ") + std::strerror(errno);
    } else if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      err = "串口断开";
    } else {
      n = ::read(fd_, chunk, sizeof(chunk));
      if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
      if (n < 0) err = std::string("读串口失败: ") + std::strerror(errno);
      if (n == 0) err = "串口断开";  // poll 报可读但读到 0 字节：设备已拔出
    }
    if (!err.empty()) {
      close_port();
      std::lock_guard<std::mutex> lock(mutex_);
      last_error_ = opt_.port + " " + err + "，1 秒后重连";
      continue;
    }
    // 同一批字节用同一个接收时刻，与 Python 版一致
    const auto received = Clock::now();
    parser_.feed(chunk, static_cast<size_t>(n));
    bool produced = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const uint64_t before = latest_.seq;
      while (auto f = parser_.next()) handle_frame(*f, received);
      bad_checksums_ = parser_.bad_checksums();
      produced = latest_.seq != before;
    }
    if (produced) cv_.notify_all();
  }
}

// 调用方已持有 mutex_
void ImuDriver::handle_frame(const Frame& f, Clock::time_point received) {
  const auto timeout = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(opt_.timeout_sec));
  switch (f.type) {
    case kTypeAngle: {
      Euler e{f.values[0] * kAngleScale, f.values[1] * kAngleScale, f.values[2] * kAngleScale};
      angle_ = std::make_pair(e, received);
      ++angle_frames_;
      return;
    }
    case kTypeMag:
      mag_ = std::make_pair(to_vec(f, 1.0), received);
      ++mag_frames_;
      return;
    case kTypeAcc:
      pending_acc_ = std::make_pair(to_vec(f, kAccScale), received);
      last_acc_ = received;
      ++acc_frames_;
      break;
    case kTypeGyro:
      pending_gyro_ = std::make_pair(to_vec(f, kGyroScale), received);
      last_gyro_ = received;
      ++gyro_frames_;
      break;
    default:
      return;  // 其他类型（气压、时间等）不处理
  }
  if (!pending_acc_ || !pending_gyro_) return;
  // 加速度和角速度相隔太久，说明中间丢了帧，丢掉旧的那个重新配对
  if (received - std::min(pending_acc_->second, pending_gyro_->second) > timeout) {
    if (f.type == kTypeAcc) pending_gyro_.reset();
    else pending_acc_.reset();
    return;
  }
  ImuSample s;
  s.seq = latest_.seq + 1;
  s.stamp = received;
  s.linear_acceleration = pending_acc_->first;
  s.angular_velocity = pending_gyro_->first;
  if (angle_ && received - angle_->second <= timeout) {
    s.orientation_valid = true;
    s.euler = angle_->first;
    s.orientation = euler_to_quaternion(s.euler);
  }
  if (mag_ && received - mag_->second <= timeout) {
    s.mag_valid = true;
    s.magnetic_field = mag_->first;
  }
  latest_ = s;
  pending_acc_.reset();
  pending_gyro_.reset();
}

bool ImuDriver::wait_for_sample(ImuSample& out, std::chrono::microseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  const uint64_t after = out.seq;
  if (!cv_.wait_for(lock, timeout, [&] { return latest_.seq > after || !running_; })) return false;
  if (latest_.seq <= after) return false;
  out = latest_;
  return true;
}

ImuSample ImuDriver::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

ImuStatus ImuDriver::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  ImuStatus st;
  st.connected = connected_;
  st.acc_age_sec = age(last_acc_, now);
  st.gyro_age_sec = age(last_gyro_, now);
  st.angle_age_sec = angle_ ? age(angle_->second, now) : std::nullopt;
  st.mag_age_sec = mag_ ? age(mag_->second, now) : std::nullopt;
  const auto fresh = [&](const std::optional<double>& a) { return a && *a <= opt_.timeout_sec; };
  st.imu_valid = connected_ && fresh(st.acc_age_sec) && fresh(st.gyro_age_sec);
  st.orientation_valid = st.imu_valid && fresh(st.angle_age_sec);
  st.acc_frames = acc_frames_;
  st.gyro_frames = gyro_frames_;
  st.angle_frames = angle_frames_;
  st.mag_frames = mag_frames_;
  st.bad_checksums = bad_checksums_;
  st.samples = latest_.seq;
  st.last_error = last_error_;
  return st;
}

}  // namespace hiwonder_imu
