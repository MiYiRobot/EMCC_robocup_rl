#include "ht_fdcan_motor/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace ht_fdcan_motor {

namespace {

// 每种数据类型占用的字节数。
size_t type_size(DataType t) {
  switch (t) {
    case DataType::Int8: return 1;
    case DataType::Int16: return 2;
    default: return 4;
  }
}

int64_t int_min(DataType t) {
  switch (t) {
    case DataType::Int8: return std::numeric_limits<int8_t>::min();
    case DataType::Int16: return std::numeric_limits<int16_t>::min();
    default: return std::numeric_limits<int32_t>::min();
  }
}

int64_t int_max(DataType t) {
  switch (t) {
    case DataType::Int8: return std::numeric_limits<int8_t>::max();
    case DataType::Int16: return std::numeric_limits<int16_t>::max();
    default: return std::numeric_limits<int32_t>::max();
  }
}

// 小端写入 n 个字节。
void append_le(std::vector<uint8_t>& out, uint32_t v, size_t n) {
  for (size_t i = 0; i < n; i++) out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

// 写入变长无符号整数（寄存器地址/模式二的数据个数），每字节低 7 位有效，最高位为延续标志。
void append_varuint(std::vector<uint8_t>& out, uint32_t value) {
  do {
    uint8_t b = value & 0x7F;
    value >>= 7;
    if (value) b |= 0x80;
    out.push_back(b);
  } while (value);
}

// 读取变长无符号整数，越界返回 false。
bool read_varuint(const uint8_t* data, size_t size, size_t& i, uint32_t& value) {
  value = 0;
  for (int shift = 0; shift < 35; shift += 7) {
    if (i >= size) return false;
    const uint8_t b = data[i++];
    value |= static_cast<uint32_t>(b & 0x7F) << shift;
    if (!(b & 0x80)) return true;
  }
  return false;
}

// 把一个物理量编码为寄存器值。NaN 编码为“无限制”；整数类型四舍五入并限幅，避免大数误变成 0x8000。
void append_value(std::vector<uint8_t>& out, DataType t, Quantity q, double value) {
  if (t == DataType::Float) {
    const float f = static_cast<float>(value);
    uint32_t bits;
    std::memcpy(&bits, &f, 4);
    append_le(out, bits, 4);
    return;
  }
  if (std::isnan(value)) {
    append_le(out, static_cast<uint32_t>(int_min(t)), type_size(t));
    return;
  }
  const double scaled = std::round(value * counts_per_unit(q, t));
  const double clamped = std::clamp(scaled, static_cast<double>(int_min(t) + 1), static_cast<double>(int_max(t)));
  append_le(out, static_cast<uint32_t>(static_cast<int64_t>(clamped)), type_size(t));
}

// 寄存器对应的物理量种类（解析回复时用）。
Quantity register_quantity(uint32_t r) {
  switch (r) {
    case reg::kPosition: case reg::kPositionCmd: return Quantity::Position;
    case reg::kVelocity: case reg::kVelocityCmd: case reg::kVelocityLimit: return Quantity::Velocity;
    case reg::kTorque: case reg::kTorqueCmd: case reg::kMaxTorque: return Quantity::Torque;
    case reg::kQCurrent: case reg::kDCurrent: case reg::kQCurrentCmd: case reg::kDCurrentCmd:
      return Quantity::Current;
    case reg::kVoltage: case reg::kDVoltageCmd: case reg::kQVoltageCmd: return Quantity::Voltage;
    case reg::kTemperature: return Quantity::Temperature;
    case reg::kAccelLimit: return Quantity::Accel;
    case reg::kKp: case reg::kKd: return Quantity::Pid;
    case reg::kKpScale: case reg::kKdScale: return Quantity::Scale;
    default: return Quantity::Raw;
  }
}

// 把寄存器原始位解码为物理量；“无限制”值解码为 NaN。
double decode_value(DataType t, Quantity q, uint32_t bits) {
  int64_t v = 0;
  switch (t) {
    case DataType::Float: {
      float f;
      std::memcpy(&f, &bits, 4);
      return f;
    }
    case DataType::Int8: v = static_cast<int8_t>(bits); break;
    case DataType::Int16: v = static_cast<int16_t>(bits); break;
    case DataType::Int32: v = static_cast<int32_t>(bits); break;
  }
  if (v == int_min(t)) return std::nan("");
  return static_cast<double>(v) / counts_per_unit(q, t);
}

// 模式/错误码这类整数寄存器：float 回复时电机发的是 10.0f 这样的值，整数回复取低字节。
uint8_t decode_raw_byte(DataType t, uint32_t bits) {
  if (t == DataType::Float) {
    float f;
    std::memcpy(&f, &bits, 4);
    if (std::isfinite(f) && f >= 0.0f && f <= 255.0f) return static_cast<uint8_t>(f);
  }
  return static_cast<uint8_t>(bits & 0xFF);
}

// 把一个寄存器的值存进 ReplyData 对应字段，不关心的寄存器忽略。
void store_register(ReplyData& s, uint32_t r, DataType t, uint32_t bits) {
  switch (r) {
    case reg::kMode: s.mode = decode_raw_byte(t, bits); return;
    case reg::kFault: s.fault = decode_raw_byte(t, bits); return;
    case reg::kVersion: s.version = static_cast<uint16_t>(bits); return;
    default: break;
  }
  const double value = decode_value(t, register_quantity(r), bits);
  switch (r) {
    case reg::kPosition: s.position = value; break;
    case reg::kVelocity: s.velocity = value; break;
    case reg::kTorque: s.torque = value; break;
    case reg::kQCurrent: s.q_current = value; break;
    case reg::kDCurrent: s.d_current = value; break;
    case reg::kVoltage: s.voltage = value; break;
    case reg::kTemperature: s.temperature = value; break;
    case reg::kKp: s.kp = value; break;
    case reg::kKd: s.kd = value; break;
    default: break;
  }
}

}  // namespace

std::optional<DataType> parse_data_type(const std::string& name) {
  if (name == "int8") return DataType::Int8;
  if (name == "int16") return DataType::Int16;
  if (name == "int32") return DataType::Int32;
  if (name == "float") return DataType::Float;
  return std::nullopt;
}

const char* data_type_name(DataType t) {
  switch (t) {
    case DataType::Int8: return "int8";
    case DataType::Int16: return "int16";
    case DataType::Int32: return "int32";
    case DataType::Float: return "float";
  }
  return "?";
}

double counts_per_unit(Quantity q, DataType t) {
  if (t == DataType::Float) return 1.0;
  // 依次为 int8 / int16 / int32 的“每单位计数”。数据来自 doc 单位表；
  // 力矩文档未列出，按高擎例程 convert.c 取 int8 0.5Nm、int16 0.01Nm、int32 0.001Nm，
  // 并已在真机上核对过（寄存器 0x25 的 float 100 = int32 99999 = int16 10000）。
  struct Row { double i8, i16, i32; };
  Row r{1, 1, 1};
  switch (q) {
    case Quantity::Raw:         r = {1, 1, 1}; break;
    case Quantity::Current:     r = {1, 10, 1000}; break;
    case Quantity::Voltage:     r = {2, 10, 1000}; break;
    case Quantity::Torque:      r = {2, 100, 1000}; break;
    case Quantity::Temperature: r = {1, 10, 1000}; break;
    case Quantity::Time:        r = {100, 1000, 1000000}; break;
    case Quantity::Position:    r = {100, 10000, 100000}; break;
    case Quantity::Velocity:    r = {100, 4000, 100000}; break;
    case Quantity::Accel:       r = {20, 1000, 100000}; break;
    case Quantity::Pid:         r = {1, 10, 1000}; break;
    case Quantity::Scale:       r = {127, 32767, 2147483647.0}; break;
  }
  switch (t) {
    case DataType::Int8: return r.i8;
    case DataType::Int16: return r.i16;
    default: return r.i32;
  }
}

const char* mode_name(uint8_t m) {
  switch (m) {
    case mode::kStop: return "停止";
    case mode::kFault: return "错误";
    case 2: case 3: case 4: return "准备中";
    case mode::kVoltageDq: return "DQ电压";
    case mode::kCurrentDq: return "DQ电流";
    case mode::kPosition: return "闭环控制";  // 速度/位置/力矩/梯形/位置速度最大力矩等都用这个模式号
    case mode::kTimeout: return "超时";
    case mode::kBrake: return "刹车";
    case mode::kMit: return "运控";
    default: return "其他";
  }
}

const char* fault_name(uint8_t f) {
  switch (f) {
    case 0: return "正常";
    case 32: return "校准失败（编码器检测不到磁铁）";
    case 33: return "驱动故障（通常是欠压或电源限流过小）";
    case 34: return "过压";
    case 35: return "编码器故障";
    case 36: return "电机未校准";
    case 37: return "PWM 周期超限";
    case 38: return "过温";
    case 39: return "启动位置超出限位";
    case 40: return "欠压";
    case 41: return "配置已更改";
    case 42: return "角度无效";
    case 43: return "位置无效";
    case 44: return "驱动使能故障";
    default: return "未知错误";
  }
}

size_t round_up_fd_len(size_t size) {
  if (size <= 8) return size;
  for (size_t s : {12, 16, 20, 24, 32, 48, 64}) {
    if (size <= s) return s;
  }
  return 64;
}

void FrameBuilder::header(uint8_t op, DataType type, uint16_t start_reg, uint32_t count) {
  const uint8_t base = static_cast<uint8_t>((op << 4) | (static_cast<uint8_t>(type) << 2));
  if (count >= 1 && count <= 3) {
    data_.push_back(base | static_cast<uint8_t>(count));  // 模式一：个数在低 2 位
  } else {
    data_.push_back(base);                                 // 模式二：低 2 位为 0，后跟个数
    append_varuint(data_, count);
  }
  append_varuint(data_, start_reg);
}

FrameBuilder& FrameBuilder::write(DataType type, uint16_t start_reg, const std::vector<double>& values,
                                  const std::vector<Quantity>& quantities) {
  header(0x0, type, start_reg, static_cast<uint32_t>(values.size()));
  for (size_t i = 0; i < values.size(); i++) {
    append_value(data_, type, i < quantities.size() ? quantities[i] : Quantity::Raw, values[i]);
  }
  return *this;
}

FrameBuilder& FrameBuilder::write(DataType type, uint16_t start_reg, Quantity q, const std::vector<double>& values) {
  return write(type, start_reg, values, std::vector<Quantity>(values.size(), q));
}

FrameBuilder& FrameBuilder::write_raw(DataType type, uint16_t start_reg, const std::vector<int64_t>& values) {
  header(0x0, type, start_reg, static_cast<uint32_t>(values.size()));
  for (int64_t v : values) append_le(data_, static_cast<uint32_t>(v), type_size(type));
  return *this;
}

FrameBuilder& FrameBuilder::set_mode(uint8_t m) { return write_raw(DataType::Int8, reg::kMode, {m}); }

FrameBuilder& FrameBuilder::read(DataType type, uint16_t start_reg, uint32_t count) {
  header(0x1, type, start_reg, count);
  return *this;
}

FrameBuilder& FrameBuilder::query_state(DataType type) {
  read(type, reg::kMode, 4);             // 模式、位置、速度、力矩
  read(DataType::Int8, reg::kFault, 1);  // 错误码
  return *this;
}

FrameBuilder& FrameBuilder::query_state_full(DataType type) {
  read(type, reg::kMode, 4);                // 模式、位置、速度、力矩
  read(DataType::Int16, reg::kVoltage, 3);  // 电压、温度、错误码
  return *this;
}

FrameBuilder& FrameBuilder::append(const std::vector<uint8_t>& bytes) {
  data_.insert(data_.end(), bytes.begin(), bytes.end());
  return *this;
}

std::vector<uint8_t> FrameBuilder::build() const {
  std::vector<uint8_t> out = data_;
  out.resize(round_up_fd_len(out.size()), kNop);
  return out;
}

std::vector<uint8_t> diagnostic_command(const std::string& text) {
  std::vector<uint8_t> out = {0x40, 0x01, static_cast<uint8_t>(text.size())};
  out.insert(out.end(), text.begin(), text.end());
  return out;
}

bool parse_reply(uint32_t can_id, const uint8_t* data, size_t size, ReplyData& out) {
  out.source_id = (can_id >> 8) & 0x7F;
  if (size == 0) {
    out.empty = true;
    return true;
  }
  bool parsed_any = false;
  size_t i = 0;
  while (i < size) {
    const uint8_t cmd = data[i];
    if (cmd == kNop) {
      i++;
      continue;
    }
    if ((cmd & 0xF0) == 0x20) {
      // 回复子帧：cmd [个数] 地址 数据...
      i++;
      const DataType t = static_cast<DataType>((cmd >> 2) & 0x3);
      uint32_t count = cmd & 0x3;
      if (count == 0 && !read_varuint(data, size, i, count)) break;
      uint32_t start = 0;
      if (!read_varuint(data, size, i, start)) break;
      const size_t n = type_size(t);
      if (i + n * count > size) break;
      for (uint32_t k = 0; k < count; k++) {
        uint32_t bits = 0;
        for (size_t b = 0; b < n; b++) bits |= static_cast<uint32_t>(data[i + b]) << (8 * b);
        i += n;
        store_register(out, start + k, t, bits);
      }
      parsed_any = true;
    } else if (cmd == 0x30 || cmd == 0x31) {
      // 写/读错误：寄存器 错误码
      i++;
      uint32_t r = 0, e = 0;
      if (!read_varuint(data, size, i, r) || !read_varuint(data, size, i, e)) break;
      out.errors.push_back({cmd == 0x30, r, e});
      parsed_any = true;
    } else if (cmd == 0x41) {
      // 诊断通道回复：0x41 通道 长度 文本...，这里只跳过
      i++;
      uint32_t channel = 0;
      if (!read_varuint(data, size, i, channel) || i >= size) break;
      const size_t len = data[i++];
      i += len;
      parsed_any = true;
    } else {
      break;  // 未知子帧，无法确定长度，停止解析
    }
  }
  return parsed_any;
}

std::string to_hex(const std::vector<uint8_t>& data) {
  std::string s;
  char buf[4];
  for (size_t i = 0; i < data.size(); i++) {
    std::snprintf(buf, sizeof(buf), i ? " %02X" : "%02X", data[i]);
    s += buf;
  }
  return s;
}

}  // namespace ht_fdcan_motor
