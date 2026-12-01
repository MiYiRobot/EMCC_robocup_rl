// 幻尔科技 10 轴 IMU 惯导模块（IM10A）串口驱动。不依赖 ROS，其他程序可直接链接使用。
//
// 模块上电后主动输出 11 字节一帧的数据：0x55 + 类型 + 8 字节数据 + 校验和（前 10 字节之和的低 8 位）。
//   0x51 加速度   int16 × 3，±16 g
//   0x52 角速度   int16 × 3，±2000 °/s
//   0x53 角度     int16 × 3，±180°（横滚 Roll、俯仰 Pitch、偏航 Yaw，厂家 RzRyRx 约定）
//   0x54 磁场     int16 × 3，原始计数值（单位未标定）
// 驱动只读串口，不向模块发送任何配置命令。输出频率由模块自身设置决定（当前为 200 Hz）。
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace hiwonder_imu {

using Clock = std::chrono::steady_clock;

struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

/// 四元数（x, y, z, w）。
struct Quat {
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
};

/// 欧拉角，单位 rad。按 Z-Y-X 顺序：先偏航 yaw，再俯仰 pitch，最后横滚 roll。
struct Euler {
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
};

/// 一组 IMU 数据（加速度 + 角速度配齐后产生一组）。
struct ImuSample {
  uint64_t seq = 0;              // 序号，从 1 开始递增；0 表示还没有数据
  Clock::time_point stamp;       // 主机收到这组数据的时刻（steady_clock），不是设备采样时刻
  Vec3 linear_acceleration;      // m/s²
  Vec3 angular_velocity;         // rad/s
  bool orientation_valid = false;  // 姿态是否有效（收到过角度帧且未超时）
  Euler euler;                   // 模块直接输出的角度，rad
  Quat orientation;              // 由 euler 换算的四元数
  bool mag_valid = false;        // 磁场是否有效
  Vec3 magnetic_field;           // 原始计数值，单位未标定
};

/// 驱动运行状态，用于健康检查。
struct ImuStatus {
  bool connected = false;                 // 串口是否已打开
  std::optional<double> acc_age_sec;      // 距上一帧加速度的时间；从未收到为空
  std::optional<double> gyro_age_sec;     // 距上一帧角速度的时间
  std::optional<double> angle_age_sec;    // 距上一帧角度的时间
  std::optional<double> mag_age_sec;      // 距上一帧磁场的时间
  bool imu_valid = false;                 // 已连接，且加速度、角速度都未超时
  bool orientation_valid = false;         // imu_valid 且角度未超时
  uint64_t acc_frames = 0, gyro_frames = 0, angle_frames = 0, mag_frames = 0;
  uint64_t bad_checksums = 0;             // 校验失败次数
  uint64_t samples = 0;                   // 已产生的数据组数
  std::string last_error;                 // 最近一次串口错误
};

/// 欧拉角（Z-Y-X）转四元数，与厂家示例一致。
Quat euler_to_quaternion(const Euler& e);

/// 四元数转欧拉角（Z-Y-X），俯仰角范围 [-90°, 90°]。
Euler quaternion_to_euler(const Quat& q);

/// 一帧解码结果。
struct Frame {
  uint8_t type = 0;
  std::array<int16_t, 3> values{};
};

/**
 * @brief 帧解析器：把串口字节流拆成帧，自动跳过错位字节和校验失败的帧。
 * @note 不加锁，只在一个线程里使用。
 */
class FrameParser {
 public:
  /// 追加收到的字节。
  void feed(const uint8_t* data, size_t len);
  /// 取下一帧，没有完整帧时返回空。
  std::optional<Frame> next();
  /// 清空缓冲区。
  void clear() { buf_.clear(); }
  uint64_t bad_checksums() const { return bad_checksums_; }

 private:
  std::vector<uint8_t> buf_;
  size_t head_ = 0;
  uint64_t bad_checksums_ = 0;
};

/**
 * @brief IMU 驱动。start() 后在后台线程读串口并解码，串口断开时每秒自动重连。
 * @note 所有公开函数线程安全。
 */
class ImuDriver {
 public:
  struct Options {
    std::string port = "/dev/ttyUSB0";  // 串口路径
    int baud = 115200;                   // 波特率，需与模块设置一致
    double timeout_sec = 0.1;            // 数据超过这个时间未更新即视为无效
  };

  ImuDriver() = default;
  ~ImuDriver();
  ImuDriver(const ImuDriver&) = delete;
  ImuDriver& operator=(const ImuDriver&) = delete;

  /**
   * @brief 启动后台读取线程。
   * @return 参数合法且首次打开串口成功返回 true；打开失败也会继续在后台重试，原因见 status().last_error
   * @throw std::invalid_argument 波特率不支持或 timeout_sec <= 0
   */
  bool start(const Options& options);

  /// 停止后台线程并关闭串口。
  void stop();

  /// 后台线程是否在运行。
  bool running() const { return running_; }

  /**
   * @brief 等待一组比 out.seq 更新的数据。
   * @param out     输入：上次拿到的数据（首次传 seq=0 的默认对象）；输出：新数据
   * @param timeout 最长等待时间
   * @return 拿到新数据返回 true，超时或驱动停止返回 false（out 不变）
   * @note 反复用同一个 out 调用，就能按模块输出频率逐组取到数据。调用太慢时只拿到最新一组，中间的会被跳过。
   */
  bool wait_for_sample(ImuSample& out, std::chrono::microseconds timeout);

  /// 立即返回最新一组数据（seq = 0 表示还没有数据）。数据可能已过期，需要检查 status() 或 stamp。
  ImuSample latest() const;

  /// 当前运行状态。
  ImuStatus status() const;

 private:
  void run();
  bool open_port();
  void close_port();
  void handle_frame(const Frame& f, Clock::time_point received);
  void reset_state_locked();

  Options opt_;
  int fd_ = -1;
  std::thread thread_;
  std::atomic<bool> running_{false};
  FrameParser parser_;  // 只在后台线程使用

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool connected_ = false;
  std::string last_error_;
  ImuSample latest_;
  // 待配对的加速度 / 角速度
  std::optional<std::pair<Vec3, Clock::time_point>> pending_acc_, pending_gyro_;
  std::optional<std::pair<Euler, Clock::time_point>> angle_;
  std::optional<std::pair<Vec3, Clock::time_point>> mag_;
  std::optional<Clock::time_point> last_acc_, last_gyro_;
  uint64_t acc_frames_ = 0, gyro_frames_ = 0, angle_frames_ = 0, mag_frames_ = 0;
  uint64_t bad_checksums_ = 0;
};

}  // namespace hiwonder_imu
