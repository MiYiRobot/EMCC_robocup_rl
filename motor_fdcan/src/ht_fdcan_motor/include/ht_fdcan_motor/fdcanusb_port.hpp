// 高擎 USB 转 CANFD 调试器（mjbots fdcanusb 固件）的串口传输层。
//
// 调试器在 Linux 下是 USB 虚拟串口（/dev/ttyACM*），使用文本协议：
//   发送: "can send <ID十六进制> <数据十六进制> <标志>\n"，调试器回 "OK"
//         ID > 0x7FF 时自动用扩展帧；标志写在一个词里，如 "BF"：B/b = 开/关比特率切换，F/f = CAN-FD/经典 CAN
//   接收: "rcv <ID> <数据> [E|e] [B|b] [F|f] ..."
// CAN 波特率由调试器固件决定，不需要在主机上配置。
#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ht_fdcan_motor {

/// 一帧 CAN / CAN-FD 数据。
struct CanFrame {
  uint32_t id = 0;            // CAN ID
  std::vector<uint8_t> data;  // 数据（最多 64 字节）
  bool extended = true;       // 扩展帧（29 位 ID）
  bool fd = true;             // CAN-FD 帧
  bool brs = true;            // 比特率切换（数据段用高速率）
};

/**
 * @brief 列出所有已插入的调试器（/dev/serial/by-id/ 下名字含 fdcanusb 的设备），按路径排序。
 * @note by-id 路径里带调试器序列号，插拔或换 USB 口后不会变，适合写进参数文件。
 */
std::vector<std::string> list_fdcanusb_devices();

/// 把串口路径解析为真实设备（例如 by-id 链接 -> /dev/ttyACM0），用于判断两个路径是否是同一个设备。
std::string canonical_device(const std::string& device);

/// 规范化参数里写的串口名："ttyACM0" -> "/dev/ttyACM0"，已是完整路径的保持不变。
std::string normalize_device(const std::string& device);

/// fdcanusb 串口端口。线程安全：所有公开函数内部加锁。
class FdcanusbPort {
 public:
  FdcanusbPort() = default;
  ~FdcanusbPort();
  FdcanusbPort(const FdcanusbPort&) = delete;
  FdcanusbPort& operator=(const FdcanusbPort&) = delete;

  /**
   * @brief 打开调试器串口。
   * @param device 串口路径，例如 "/dev/ttyACM0"；为空时自动查找 /dev/serial/by-id/ 下名字含 fdcanusb 的设备
   * @return 成功返回 true；失败返回 false，原因可用 last_error() 查看
   */
  bool open(const std::string& device = "");

  /// 关闭串口。
  void close();

  /// 串口是否已打开。
  bool is_open() const { return fd_ >= 0; }

  /// 实际打开的串口路径。
  const std::string& device() const { return device_; }

  /// 最近一次错误的说明。
  const std::string& last_error() const { return last_error_; }

  /**
   * @brief 发送一帧，不等待回复。
   * @return 写入串口成功返回 true
   */
  bool send(const CanFrame& frame);

  /**
   * @brief 接收一帧。
   * @param timeout 最长等待时间
   * @return 收到的帧；超时返回空
   */
  std::optional<CanFrame> receive(std::chrono::microseconds timeout);

  /**
   * @brief 连续发出多帧，再收集回复（流水线方式，多电机时比逐个收发快）。
   * @param frames    要发送的帧
   * @param expected  期望收到回复的电机 ID（回复 CAN ID 的源地址），收齐后立即返回
   * @param timeout   从发完到收齐的最长等待时间
   * @return 收到的所有回复帧（顺序为到达顺序）
   */
  std::vector<CanFrame> transact(const std::vector<CanFrame>& frames, const std::vector<uint8_t>& expected,
                                 std::chrono::microseconds timeout);

  /**
   * @brief transact 的前半段：丢弃残留数据，连续发出多帧，不等回复。
   * @return 全部写入成功返回 true
   * @note 多块板并行收发用：先对每块板调 begin()，再逐块调 finish()。等第一块板回复时，
   *       其他板的回复已经在内核缓冲区里，所以总耗时约等于最慢的一块，而不是各块相加。
   *       begin() 和 finish() 必须成对、在同一个线程里调用，中间不要用这个端口做别的收发。
   */
  bool begin(const std::vector<CanFrame>& frames);

  /**
   * @brief transact 的后半段：收集回复，收齐 expected 或超时后返回。
   * @param timeout 从调用 finish() 开始计算的最长等待时间
   */
  std::vector<CanFrame> finish(const std::vector<uint8_t>& expected, std::chrono::microseconds timeout);

 private:
  bool send_locked(const CanFrame& frame);
  std::optional<CanFrame> receive_locked(std::chrono::microseconds timeout);
  std::optional<CanFrame> parse_line(const std::string& line);
  void drain_locked();  // 丢弃串口里残留的旧数据

  int fd_ = -1;
  std::string device_;
  std::string last_error_;
  std::string rx_buf_;
  std::mutex mutex_;
};

}  // namespace ht_fdcan_motor
