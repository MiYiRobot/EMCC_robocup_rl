// 高擎电机 CAN-FD 协议层：只负责“组帧”和“解析回复”，不做任何 I/O，方便单独测试。
//
// 协议要点（doc/1.2 fdcan协议解析）：
//   * CAN ID 16 位：bit15 = 需要回复，bit[14:8] = 源地址，bit[6:0] = 目的地址；0x7F 为广播。
//     ID 低 8 位 >= 0x80 时为一拖多模式。
//   * 一帧 FD 数据由若干“子帧”拼接，子帧头 cmd：
//       cmd[7:4] 0 写 / 1 读 / 2 回复
//       cmd[3:2] 0 int8 / 1 int16 / 2 int32 / 3 float
//       cmd[1:0] 数据个数 1~3；为 0 时是“模式二”，后一字节为个数
//     之后是起始寄存器地址，再之后是小端数据。
//   * 寄存器地址 > 0x7F 时用 2 字节（低 7 位在前，最高位为延续标志），例如 0x135 -> B5 02。
//   * 尾部用 0x50（NOP）填充到合法 FD 长度：0~8,12,16,20,24,32,48,64。
//   * “无限制”取值：int8 0x80，int16 0x8000，int32 0x80000000，float NaN。
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ht_fdcan_motor {

/// 通信数据类型，决定精度和量程（doc「常用类型（单位）说明」）。
enum class DataType : uint8_t { Int8 = 0, Int16 = 1, Int32 = 2, Float = 3 };

/// 由字符串（"int8"/"int16"/"int32"/"float"）解析数据类型，失败返回空。
std::optional<DataType> parse_data_type(const std::string& name);
/// 数据类型名称，用于打印。
const char* data_type_name(DataType t);

/// 物理量种类：每种物理量在不同数据类型下的 LSB 不同。
enum class Quantity {
  Raw,          // 模式、错误码等，不缩放
  Current,      // A
  Voltage,      // V
  Torque,       // Nm（寄存器值，扭矩系数的修正由调用者处理）
  Temperature,  // ℃
  Time,         // s
  Position,     // 圈
  Velocity,     // 圈/s
  Accel,        // 圈/s²
  Pid,          // Kp/Kd（寄存器 0x2B/0x2C）
  Scale,        // rKp/rKd 比例（寄存器 0x23/0x24），1/127、1/32767...
};

/// 1 个物理单位对应多少个整数计数，例如 Position + Int16 = 10000（LSB 0.0001 圈）。float 恒为 1。
double counts_per_unit(Quantity q, DataType t);

/// 电机运行模式（寄存器 0x00 的取值）。
namespace mode {
constexpr uint8_t kStop = 0;        // 停止：三相悬空，可清除错误
constexpr uint8_t kFault = 1;       // 错误状态
constexpr uint8_t kVoltageDq = 8;   // DQ 电压模式
constexpr uint8_t kCurrentDq = 9;   // DQ 电流模式
constexpr uint8_t kPosition = 10;   // 位置模式（位置/速度/力矩/梯形等都在这个模式下实现）
constexpr uint8_t kTimeout = 11;    // 超时模式
constexpr uint8_t kBrake = 15;      // 刹车：三相短接
constexpr uint8_t kMit = 21;        // 真运控模式（MIT）；FDCAN 下实测 4.5.3 固件也支持
}  // namespace mode

/// 模式名称（中文），用于打印。
const char* mode_name(uint8_t m);
/// 错误码说明（中文），用于打印。
const char* fault_name(uint8_t f);

/// 常用寄存器地址。
namespace reg {
constexpr uint16_t kMode = 0x000;          // 模式
constexpr uint16_t kPosition = 0x001;      // 当前位置
constexpr uint16_t kVelocity = 0x002;      // 当前速度
constexpr uint16_t kTorque = 0x003;        // 当前力矩
constexpr uint16_t kQCurrent = 0x004;      // Q 相电流
constexpr uint16_t kDCurrent = 0x005;      // D 相电流
constexpr uint16_t kVoltage = 0x00D;       // 母线电压
constexpr uint16_t kTemperature = 0x00E;   // 温度
constexpr uint16_t kFault = 0x00F;         // 错误码
constexpr uint16_t kDVoltageCmd = 0x01A;   // D 相电压指令
constexpr uint16_t kQVoltageCmd = 0x01B;   // Q 相电压指令
constexpr uint16_t kQCurrentCmd = 0x01C;   // Q 相电流指令
constexpr uint16_t kDCurrentCmd = 0x01D;   // D 相电流指令
constexpr uint16_t kPositionCmd = 0x020;   // 目标位置
constexpr uint16_t kVelocityCmd = 0x021;   // 目标速度
constexpr uint16_t kTorqueCmd = 0x022;     // 前馈力矩
constexpr uint16_t kKpScale = 0x023;       // 位置环 Kp 比例
constexpr uint16_t kKdScale = 0x024;       // 位置环 Kd 比例
constexpr uint16_t kMaxTorque = 0x025;     // 最大力矩
constexpr uint16_t kVelocityLimit = 0x028; // 梯形控制最大速度
constexpr uint16_t kAccelLimit = 0x029;    // 梯形控制加速度
constexpr uint16_t kKp = 0x02B;            // 位置环 Kp（运控模式会改写）
constexpr uint16_t kKd = 0x02C;            // 位置环 Kd（运控模式会改写）
constexpr uint16_t kVersion = 0x135;       // 固件版本号
}  // namespace reg

constexpr uint16_t kReplyFlag = 0x8000;  // CAN ID 最高位：要求电机回复
constexpr uint8_t kNop = 0x50;           // 填充字节

/// 向上取整到合法的 CAN-FD 数据长度。
size_t round_up_fd_len(size_t size);

/// 组帧器：把多个子帧拼成一帧 CAN-FD 数据。所有数值用物理单位传入，NaN 表示“无限制”。
class FrameBuilder {
 public:
  /// 写寄存器：从 start_reg 开始连续写入 values，每个值有自己的物理量种类。
  FrameBuilder& write(DataType type, uint16_t start_reg, const std::vector<double>& values,
                      const std::vector<Quantity>& quantities);
  /// 写寄存器：所有值是同一种物理量。
  FrameBuilder& write(DataType type, uint16_t start_reg, Quantity q, const std::vector<double>& values);
  /// 写原始整数（不缩放）。
  FrameBuilder& write_raw(DataType type, uint16_t start_reg, const std::vector<int64_t>& values);
  /// 写模式寄存器 0x00（int8）。
  FrameBuilder& set_mode(uint8_t m);
  /// 读寄存器：从 start_reg 开始读 count 个。
  FrameBuilder& read(DataType type, uint16_t start_reg, uint32_t count);
  /// 简短状态查询：模式/位置/速度/力矩（type 类型 4 个）+ 错误码（int8）。
  FrameBuilder& query_state(DataType type);
  /// 完整状态查询：在 query_state 基础上换成 int16 读 电压/温度/错误码。
  FrameBuilder& query_state_full(DataType type);
  /// 追加原始字节。
  FrameBuilder& append(const std::vector<uint8_t>& bytes);

  /// 输出填充 0x50 后的数据。
  std::vector<uint8_t> build() const;
  /// 未填充的数据长度。
  size_t size() const { return data_.size(); }

 private:
  void header(uint8_t op, DataType type, uint16_t start_reg, uint32_t count);
  std::vector<uint8_t> data_;
};

/// 诊断通道文本命令（例如 "d reset\n"），生成子帧 0x40 0x01 <长度> <ASCII...>。
std::vector<uint8_t> diagnostic_command(const std::string& text);

/// 电机返回的寄存器写/读错误（子帧 0x30 / 0x31）。
struct RegisterError {
  bool write = true;  // true 写错误，false 读错误
  uint32_t reg = 0;   // 出错的寄存器
  uint32_t code = 0;  // 错误码
};

/// 从一帧回复中解析出的数据，帧里没有的字段保持为空。
struct ReplyData {
  uint8_t source_id = 0;                  // 回复的电机 ID（CAN ID 高 8 位的低 7 位）
  std::optional<uint8_t> mode;
  std::optional<double> position;         // 圈
  std::optional<double> velocity;         // 圈/s
  std::optional<double> torque;           // Nm，寄存器原始值（未乘扭矩系数）
  std::optional<double> q_current;        // A
  std::optional<double> d_current;        // A
  std::optional<double> voltage;          // V
  std::optional<double> temperature;      // ℃
  std::optional<uint8_t> fault;           // 错误码
  std::optional<uint16_t> version;        // 固件版本原始值：major 4 位 | minor 8 位 | patch 4 位
  std::optional<double> kp;               // 寄存器 0x2B
  std::optional<double> kd;               // 寄存器 0x2C
  std::vector<RegisterError> errors;
  bool empty = false;                     // 长度为 0 的回复
};

/// 解析普通回复（子帧格式）。成功解析到任何内容返回 true。
bool parse_reply(uint32_t can_id, const uint8_t* data, size_t size, ReplyData& out);

/// 字节数组转十六进制字符串（大写，空格分隔）。
std::string to_hex(const std::vector<uint8_t>& data);

}  // namespace ht_fdcan_motor
