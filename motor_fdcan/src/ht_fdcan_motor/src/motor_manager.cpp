#include "ht_fdcan_motor/motor_manager.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <regex>
#include <set>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace ht_fdcan_motor {

namespace {

using Overrides = std::map<std::string, rclcpp::ParameterValue>;

// 板级参数名（board<n>.xxx）和电机参数名（board<n>.motor.motor<k>.xxx）
const std::set<std::string> kBoardKeys = {"device", "motor_num", "data_type", "brs", "timeout_us", "default_type"};
const std::set<std::string> kMotorKeys = {"id",        "type",      "name",      "pos_limit_enable", "pos_upper",
                                          "pos_lower", "tor_limit_enable", "tor_upper", "tor_lower"};

std::string join(const std::vector<std::string>& v, const std::string& sep = " ") {
  std::string out;
  for (size_t i = 0; i < v.size(); i++) out += (i ? sep : "") + v[i];
  return out;
}

std::string join_ids(const std::vector<uint8_t>& ids) {
  std::vector<std::string> s;
  for (auto id : ids) s.push_back(std::to_string(id));
  return s.empty() ? "无" : join(s);
}

// 只在参数文件里写了这个参数时才声明并读取；类型不对时给出中文报错。
template <typename T>
std::optional<T> opt_param(rclcpp::Node& node, const Overrides& ov, const std::string& name, const char* type_name) {
  if (!ov.count(name)) return std::nullopt;
  try {
    return node.declare_parameter<T>(name, T{});
  } catch (const rclcpp::exceptions::InvalidParameterTypeException&) {
    throw std::invalid_argument("参数 " + name + " 类型错误，应为" + type_name);
  }
}

// 读取数值参数：yaml 里写 1 是整数、写 1.0 是小数，两种都接受。
std::optional<double> opt_number(rclcpp::Node& node, const Overrides& ov, const std::string& name) {
  auto it = ov.find(name);
  if (it == ov.end()) return std::nullopt;
  if (it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    return static_cast<double>(node.declare_parameter<int64_t>(name, 0));
  return opt_param<double>(node, ov, name, "数字");
}

// 读取 data_type 字符串。
DataType data_type_param(const std::optional<std::string>& v, DataType def, const std::string& name) {
  if (!v) return def;
  const auto t = parse_data_type(*v);
  if (!t) throw std::invalid_argument("参数 " + name + " 只能是 int8/int16/int32/float，当前为 \"" + *v + "\"");
  return *t;
}

// 检查电机型号是否支持。
void check_type(const std::string& type, const std::string& name) {
  if (!torque_factor(type)) {
    throw std::invalid_argument("参数 " + name + " 的电机型号 \"" + type + "\" 未知，可选: " + join(supported_models()));
  }
}

// 检查编号是否为 1..n 连续。
void check_contiguous(const std::set<int>& indices, const std::string& prefix, const std::string& where) {
  int expect = 1;
  for (int i : indices) {
    if (i != expect) {
      throw std::invalid_argument(where + "的 " + prefix + " 编号必须从 " + prefix + "1 开始连续，缺少 " + prefix +
                                  std::to_string(expect));
    }
    expect++;
  }
}

// ttyACM 编号排序用：/dev/ttyACM2 < /dev/ttyACM10
bool tty_less(const std::string& a, const std::string& b) {
  auto num = [](const std::string& s) {
    size_t i = s.size();
    while (i > 0 && std::isdigit(static_cast<unsigned char>(s[i - 1]))) i--;
    return std::make_pair(s.substr(0, i), i < s.size() ? std::stol(s.substr(i)) : -1L);
  };
  return num(a) < num(b);
}

bool device_exists(const std::string& path) {
  std::error_code ec;
  return std::filesystem::exists(path, ec);
}

}  // namespace

// ============================================================================
// CanBoard
// ============================================================================

std::vector<HtMotor*> CanBoard::motors() {
  std::vector<HtMotor*> out;
  for (auto& m : motors_) out.push_back(m.get());
  return out;
}

std::vector<uint8_t> CanBoard::ids() const {
  std::vector<uint8_t> out;
  for (const auto& m : motors_) out.push_back(m->id());
  return out;
}

bool CanBoard::has_motor(uint8_t id) const {
  return std::any_of(motors_.begin(), motors_.end(), [id](const auto& m) { return m->id() == id; });
}

HtMotor& CanBoard::motor(uint8_t id) {
  for (auto& m : motors_) {
    if (m->id() == id) return *m;
  }
  throw std::out_of_range("board" + std::to_string(index_) + " 上没有 ID 为 " + std::to_string(id) + " 的电机");
}

std::map<uint8_t, MotorState> CanBoard::exchange(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands) {
  return exchange_finish(exchange_begin(commands));
}

std::vector<uint8_t> CanBoard::exchange_begin(const std::vector<std::pair<uint8_t, FrameBuilder>>& commands) {
  std::vector<CanFrame> tx;
  std::vector<uint8_t> ids;
  for (const auto& [id, fb] : commands) {
    tx.push_back(motor(id).make_frame(fb));
    ids.push_back(id);
  }
  if (tx.empty() || !port_.begin(tx)) return {};
  return ids;
}

std::map<uint8_t, MotorState> CanBoard::exchange_finish(const std::vector<uint8_t>& ids) {
  std::map<uint8_t, MotorState> result;
  if (ids.empty()) return result;
  for (const auto& r : port_.finish(ids, timeout_)) {
    const uint8_t source = (r.id >> 8) & 0x7F;
    if (has_motor(source)) result[source] = motor(source).decode(r);
  }
  return result;
}

std::map<uint8_t, MotorState> CanBoard::read_all() {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (auto& m : motors_) cmds.emplace_back(m->id(), m->build_query());
  return exchange(cmds);
}

std::map<uint8_t, MotorState> CanBoard::set_vel_all(double vel) {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (auto& m : motors_) cmds.emplace_back(m->id(), m->build_vel(vel));
  return exchange(cmds);
}

std::map<uint8_t, MotorState> CanBoard::set_vel_all(const std::map<uint8_t, double>& vels) {
  std::vector<std::pair<uint8_t, FrameBuilder>> cmds;
  for (const auto& [id, v] : vels) cmds.emplace_back(id, motor(id).build_vel(v));
  return exchange(cmds);
}

std::map<uint8_t, MotorState> CanBoard::stop_all() {
  std::map<uint8_t, MotorState> result;
  for (auto& m : motors_) {
    if (auto s = m->stop()) result[m->id()] = *s;
  }
  return result;
}

std::map<uint8_t, MotorState> CanBoard::brake_all() {
  std::map<uint8_t, MotorState> result;
  for (auto& m : motors_) {
    if (auto s = m->brake()) result[m->id()] = *s;
  }
  return result;
}

MotorMany CanBoard::make_many() { return MotorMany(port_, motors(), timeout_); }

std::vector<uint8_t> CanBoard::scan(int max_id) {
  max_id = std::clamp(max_id, 1, 126);
  std::set<uint8_t> found;
  FrameBuilder fb;
  fb.read(DataType::Int16, reg::kVersion, 1);  // 读版本号，只读，所有固件都会回复
  constexpr int kBatch = 8;                    // 每批 8 个 ID 一起发，避免调试器队列溢出
  for (int start = 1; start <= max_id; start += kBatch) {
    std::vector<CanFrame> tx;
    std::vector<uint8_t> ids;
    for (int id = start; id < start + kBatch && id <= max_id; id++) {
      CanFrame f;
      f.id = kReplyFlag | id;
      f.data = fb.build();
      tx.push_back(f);
      ids.push_back(static_cast<uint8_t>(id));
    }
    for (const auto& r : port_.transact(tx, ids, timeout_)) found.insert((r.id >> 8) & 0x7F);
  }
  return std::vector<uint8_t>(found.begin(), found.end());
}

// ============================================================================
// 读取参数
// ============================================================================

ManagerConfig MotorManager::load_config(rclcpp::Node& node) {
  const Overrides ov = node.get_node_parameters_interface()->get_parameter_overrides();
  ManagerConfig cfg;

  // ---- 全局参数（也是每块板的默认值）----
  BoardConfig& d = cfg.board_defaults;
  if (auto n = opt_param<int64_t>(node, ov, "CANboard_num", "整数")) cfg.board_num = static_cast<int>(*n);
  cfg.require_all_online = opt_param<bool>(node, ov, "require_all_online", "true/false").value_or(false);
  cfg.scan_max_id = static_cast<int>(opt_param<int64_t>(node, ov, "scan_max_id", "整数").value_or(32));
  d.data_type = data_type_param(opt_param<std::string>(node, ov, "data_type", "字符串"), d.data_type, "data_type");
  d.brs = opt_param<bool>(node, ov, "brs", "true/false").value_or(d.brs);
  d.timeout = std::chrono::microseconds(opt_param<int64_t>(node, ov, "timeout_us", "整数").value_or(30000));
  d.default_type = opt_param<std::string>(node, ov, "default_type", "字符串").value_or(d.default_type);
  check_type(d.default_type, "default_type");
  if (cfg.board_num && *cfg.board_num < 1) throw std::invalid_argument("CANboard_num 必须 >= 1");
  if (cfg.scan_max_id < 1 || cfg.scan_max_id > 126) throw std::invalid_argument("scan_max_id 必须在 1~126");
  if (d.timeout.count() <= 0) throw std::invalid_argument("timeout_us 必须大于 0");

  // ---- 找出参数文件里出现的所有 board<n> 和 board<n>.motor.motor<k>，顺便检查参数名拼写 ----
  const std::regex board_re(R"(^board(\d+)\.(.+)$)");
  const std::regex motor_re(R"(^motor\.motor(\d+)\.(.+)$)");
  std::map<int, std::set<int>> layout;  // 板号 -> 电机编号
  for (const auto& [key, value] : ov) {
    std::smatch m;
    if (!std::regex_match(key, m, board_re)) {
      if (key.rfind("board", 0) == 0) throw std::invalid_argument("无法识别的参数 " + key + "（应为 board<数字>.xxx）");
      continue;
    }
    const int b = std::stoi(m[1]);
    const std::string rest = m[2];
    layout[b];
    std::smatch mm;
    if (kBoardKeys.count(rest)) continue;
    if (std::regex_match(rest, mm, motor_re) && kMotorKeys.count(mm[2].str())) {
      layout[b].insert(std::stoi(mm[1]));
      continue;
    }
    throw std::invalid_argument("无法识别的参数 " + key + "。板参数可用: " +
                                join(std::vector<std::string>(kBoardKeys.begin(), kBoardKeys.end())) +
                                "；电机参数写法: board<n>.motor.motor<k>.{id,type,name,pos_limit_enable,pos_upper,pos_lower,tor_limit_enable,tor_upper,tor_lower}");
  }

  // ---- 板数量检查 ----
  std::set<int> board_indices;
  for (const auto& [b, _] : layout) board_indices.insert(b);
  if (!board_indices.empty()) {
    check_contiguous(board_indices, "board", "参数文件");
    if (cfg.board_num && *cfg.board_num != static_cast<int>(board_indices.size())) {
      throw std::invalid_argument("CANboard_num = " + std::to_string(*cfg.board_num) + "，但参数文件里配置了 " +
                                  std::to_string(board_indices.size()) + " 块板（board1~board" +
                                  std::to_string(board_indices.size()) + "），两者必须一致");
    }
  }

  // ---- 逐块板读取 ----
  std::set<std::string> names;
  for (const auto& [b, motor_indices] : layout) {
    const std::string bp = "board" + std::to_string(b) + ".";
    BoardConfig bc = d;
    bc.index = b;
    bc.device = opt_param<std::string>(node, ov, bp + "device", "字符串").value_or("");
    if (auto n = opt_param<int64_t>(node, ov, bp + "motor_num", "整数")) bc.motor_num = static_cast<int>(*n);
    bc.data_type = data_type_param(opt_param<std::string>(node, ov, bp + "data_type", "字符串"), d.data_type,
                                   bp + "data_type");
    bc.brs = opt_param<bool>(node, ov, bp + "brs", "true/false").value_or(d.brs);
    bc.timeout = std::chrono::microseconds(opt_param<int64_t>(node, ov, bp + "timeout_us", "整数").value_or(
        d.timeout.count()));
    bc.default_type = opt_param<std::string>(node, ov, bp + "default_type", "字符串").value_or(d.default_type);
    check_type(bc.default_type, bp + "default_type");
    if (bc.motor_num && (*bc.motor_num < 1 || *bc.motor_num > 126))
      throw std::invalid_argument(bp + "motor_num 必须在 1~126");
    if (bc.timeout.count() <= 0) throw std::invalid_argument(bp + "timeout_us 必须大于 0");

    if (!motor_indices.empty()) {
      check_contiguous(motor_indices, "motor", "board" + std::to_string(b));
      if (bc.motor_num && *bc.motor_num != static_cast<int>(motor_indices.size())) {
        throw std::invalid_argument(bp + "motor_num = " + std::to_string(*bc.motor_num) + "，但下面配置了 " +
                                    std::to_string(motor_indices.size()) + " 个电机（motor1~motor" +
                                    std::to_string(motor_indices.size()) + "），两者必须一致");
      }
    }
    std::set<int> ids;
    for (int k : motor_indices) {
      const std::string mp = bp + "motor.motor" + std::to_string(k) + ".";
      MotorConfig mc;
      mc.board = b;
      const int64_t id = opt_param<int64_t>(node, ov, mp + "id", "整数").value_or(k);  // 不写 id 时用编号 k
      if (id < 1 || id > 126) throw std::invalid_argument(mp + "id 必须在 1~126，当前为 " + std::to_string(id));
      if (!ids.insert(static_cast<int>(id)).second)
        throw std::invalid_argument("board" + std::to_string(b) + " 上电机 ID " + std::to_string(id) + " 重复");
      mc.id = static_cast<uint8_t>(id);
      mc.model = opt_param<std::string>(node, ov, mp + "type", "字符串").value_or(bc.default_type);
      check_type(mc.model, mp + "type");
      mc.name = opt_param<std::string>(node, ov, mp + "name", "字符串")
                    .value_or("board" + std::to_string(b) + "_motor" + std::to_string(k));
      if (!names.insert(mc.name).second) throw std::invalid_argument("电机名字 " + mc.name + " 重复");
      mc.data_type = bc.data_type;
      mc.brs = bc.brs;
      mc.timeout = bc.timeout;

      // ---- 软件限值 ----
      auto& L = mc.limits;
      L.pos_limit_enable = opt_param<bool>(node, ov, mp + "pos_limit_enable", "true/false").value_or(false);
      L.tor_limit_enable = opt_param<bool>(node, ov, mp + "tor_limit_enable", "true/false").value_or(false);
      const auto pu = opt_number(node, ov, mp + "pos_upper"), pl = opt_number(node, ov, mp + "pos_lower");
      const auto tu = opt_number(node, ov, mp + "tor_upper"), tl = opt_number(node, ov, mp + "tor_lower");
      L.pos_upper = pu.value_or(NAN);
      L.pos_lower = pl.value_or(NAN);
      L.tor_upper = tu.value_or(NAN);
      L.tor_lower = tl.value_or(NAN);
      if (L.pos_limit_enable) {
        if (!pu || !pl) throw std::invalid_argument(mp + "pos_limit_enable 为 true 时必须同时写 pos_upper 和 pos_lower");
        if (!(L.pos_lower < L.pos_upper))
          throw std::invalid_argument(mp + "pos_lower 必须小于 pos_upper（当前 " + std::to_string(L.pos_lower) + " / " +
                                      std::to_string(L.pos_upper) + "）");
      }
      if (L.tor_limit_enable) {
        if (!tu || !tl) throw std::invalid_argument(mp + "tor_limit_enable 为 true 时必须同时写 tor_upper 和 tor_lower");
        if (L.tor_upper < 0 || L.tor_lower > 0)
          throw std::invalid_argument(mp + "tor_lower/tor_upper 要求 tor_lower <= 0 <= tor_upper（当前 " + std::to_string(L.tor_lower) +
                                      " / " + std::to_string(L.tor_upper) + "）");
      }
      bc.motors.push_back(mc);
    }
    cfg.boards.push_back(bc);
  }
  return cfg;
}

// ============================================================================
// 初始化
// ============================================================================

bool MotorManager::fail(const std::string& msg) {
  last_error_ = msg;
  for (const auto& w : warnings_) last_error_ += "\n  （之前的警告）" + w;
  boards_.clear();
  return false;
}

bool MotorManager::init(const ManagerConfig& config) {
  boards_.clear();
  warnings_.clear();
  last_error_.clear();

  // ---- 1. 检测调试器（统一用 /dev/ttyACMx 表示），确定板数量 ----
  std::vector<std::string> detected;
  for (const auto& d : list_fdcanusb_devices()) detected.push_back(canonical_device(d));
  std::sort(detected.begin(), detected.end(), tty_less);
  std::vector<BoardConfig> boards = config.boards;
  if (boards.empty()) {
    int n = 0;
    if (config.board_num) {
      n = *config.board_num;
    } else {
      n = detected.empty() ? 1 : static_cast<int>(detected.size());
      warnings_.push_back("参数里没有配置板，按检测到的调试器自动创建 " + std::to_string(n) + " 块板");
    }
    for (int i = 1; i <= n; i++) {
      BoardConfig bc = config.board_defaults;
      bc.index = i;
      boards.push_back(bc);
    }
  }

  // ---- 2. 分配串口：先处理参数里写明的，再把剩下检测到的按顺序分给没写的 ----
  std::set<std::string> used;
  for (auto& bc : boards) {
    bc.device = normalize_device(bc.device);
    if (bc.device.empty()) continue;
    if (!device_exists(bc.device)) {
      return fail("board" + std::to_string(bc.index) + ".device 指定的 " + bc.device + " 不存在。当前检测到的调试器: " +
                  (detected.empty() ? "无" : join(detected, ", ")));
    }
    const std::string real = canonical_device(bc.device);
    if (!used.insert(real).second) {
      return fail("board" + std::to_string(bc.index) + ".device = " + bc.device + " 与其他板重复");
    }
    if (!detected.empty() && std::find(detected.begin(), detected.end(), real) == detected.end()) {
      return fail("board" + std::to_string(bc.index) + ".device = " + bc.device +
                  " 不是高擎调试器。当前检测到的调试器: " + join(detected, ", "));
    }
  }
  std::vector<std::string> available;
  for (const auto& dev : detected) {
    if (!used.count(dev)) available.push_back(dev);
  }
  size_t auto_count = 0;
  for (const auto& bc : boards) auto_count += bc.device.empty();
  if (auto_count > available.size()) {
    // 没有 by-id 链接（例如老系统）但只要 1 块板时，退回 /dev/ttyACM0
    if (detected.empty() && boards.size() == 1 && device_exists("/dev/ttyACM0")) {
      available.push_back("/dev/ttyACM0");
      warnings_.push_back("没有在 /dev/serial/by-id/ 找到 fdcanusb 设备，尝试使用 /dev/ttyACM0");
    } else {
      return fail("需要 " + std::to_string(boards.size()) + " 块板（其中 " + std::to_string(auto_count) +
                  " 块未指定 device），但只检测到 " + std::to_string(detected.size()) + " 个调试器" +
                  (detected.empty() ? "" : ": " + join(detected, ", ")) + "。请检查 CANboard_num 和调试器连接");
    }
  }
  size_t next = 0;
  for (auto& bc : boards) {
    if (!bc.device.empty()) continue;
    bc.device = available[next++];
    if (boards.size() > 1) {
      warnings_.push_back("board" + std::to_string(bc.index) + " 未指定 device，自动分配为 " + bc.device +
                          "（多块板时建议在参数里写明 device）");
    }
  }
  if (detected.size() > boards.size()) {
    warnings_.push_back("检测到 " + std::to_string(detected.size()) + " 个调试器，但只配置了 " +
                        std::to_string(boards.size()) + " 块板，多出的调试器未使用");
  }

  // ---- 3. 打开每块板，配置或扫描电机 ----
  std::set<std::string> names;
  for (const auto& bc : boards) {
    const std::string bn = "board" + std::to_string(bc.index);
    auto board = std::make_unique<CanBoard>(bc.index, bc.timeout);
    if (!board->port_.open(bc.device)) return fail(bn + ": " + board->port_.last_error());

    const auto on_bus = board->scan(config.scan_max_id);
    std::vector<MotorConfig> motors = bc.motors;
    if (motors.empty()) {
      // 没有配置电机：自动扫描
      if (on_bus.empty()) {
        return fail(bn + " (" + bc.device + ") 上没有扫描到电机（ID 1~" + std::to_string(config.scan_max_id) +
                    "）。检查电机供电和接线，或在参数里配置电机");
      }
      if (bc.motor_num && *bc.motor_num != static_cast<int>(on_bus.size())) {
        return fail(bn + ".motor_num = " + std::to_string(*bc.motor_num) + "，但总线上扫描到 " +
                    std::to_string(on_bus.size()) + " 个电机（ID: " + join_ids(on_bus) + "）");
      }
      for (auto id : on_bus) {
        MotorConfig mc;
        mc.board = bc.index;
        mc.id = id;
        mc.model = bc.default_type;
        mc.data_type = bc.data_type;
        mc.brs = bc.brs;
        mc.timeout = bc.timeout;
        motors.push_back(mc);
      }
      warnings_.push_back(bn + " 未配置电机，自动扫描到 ID: " + join_ids(on_bus) + "，型号均使用 " + bc.default_type);
    } else {
      // 已配置电机：提示总线上多出来的电机
      std::vector<uint8_t> extra;
      for (auto id : on_bus) {
        if (std::none_of(motors.begin(), motors.end(), [id](const MotorConfig& m) { return m.id == id; }))
          extra.push_back(id);
      }
      if (!extra.empty()) warnings_.push_back(bn + " 总线上还有未配置的电机 ID: " + join_ids(extra));
    }

    std::vector<uint8_t> offline;
    for (const auto& mc : motors) {
      auto m = std::make_unique<HtMotor>(board->port_, mc);
      if (!names.insert(m->name()).second) return fail("电机名字 " + m->name() + " 重复");
      if (m->init()) {
        board->online_.push_back(m->id());
      } else {
        offline.push_back(m->id());
      }
      board->motors_.push_back(std::move(m));
    }
    if (!offline.empty()) {
      const std::string msg = bn + " 上以下电机没有回复: " + join_ids(offline) + "（总线上扫描到的 ID: " +
                              join_ids(on_bus) + "）";
      if (config.require_all_online) return fail(msg);
      warnings_.push_back(msg);
    }
    boards_.push_back(std::move(board));
  }
  return true;
}

// ============================================================================
// 访问与多电机操作
// ============================================================================

CanBoard& MotorManager::board(int index) {
  for (auto& b : boards_) {
    if (b->index() == index) return *b;
  }
  throw std::out_of_range("没有 board" + std::to_string(index) + "（共 " + std::to_string(boards_.size()) + " 块板）");
}

std::vector<CanBoard*> MotorManager::boards() {
  std::vector<CanBoard*> out;
  for (auto& b : boards_) out.push_back(b.get());
  return out;
}

HtMotor& MotorManager::motor(const std::string& name) {
  for (auto& b : boards_) {
    for (auto* m : b->motors()) {
      if (m->name() == name) return *m;
    }
  }
  throw std::out_of_range("没有名为 " + name + " 的电机");
}

HtMotor& MotorManager::motor(int board_index, uint8_t id) { return board(board_index).motor(id); }

HtMotor& MotorManager::motor(uint8_t id) {
  HtMotor* found = nullptr;
  for (auto& b : boards_) {
    if (!b->has_motor(id)) continue;
    if (found) {
      throw std::out_of_range("电机 ID " + std::to_string(id) + " 在多块板上都有，请用 motor(板号, ID) 或名字来取");
    }
    found = &b->motor(id);
  }
  if (!found) throw std::out_of_range("没有 ID 为 " + std::to_string(id) + " 的电机");
  return *found;
}

bool MotorManager::has_motor(const std::string& name) const {
  for (const auto& b : boards_) {
    for (const auto& m : b->motors_) {
      if (m->name() == name) return true;
    }
  }
  return false;
}

std::vector<HtMotor*> MotorManager::motors() {
  std::vector<HtMotor*> out;
  for (auto& b : boards_) {
    for (auto* m : b->motors()) out.push_back(m);
  }
  return out;
}

std::vector<std::string> MotorManager::online_names() const {
  std::vector<std::string> out;
  for (const auto& b : boards_) {
    for (const auto& m : b->motors_) {
      const auto& on = b->online_ids();
      if (std::find(on.begin(), on.end(), m->id()) != on.end()) out.push_back(m->name());
    }
  }
  return out;
}

std::map<std::string, MotorState> MotorManager::by_name(int board_index, const std::map<uint8_t, MotorState>& states) {
  std::map<std::string, MotorState> out;
  for (const auto& [id, s] : states) out[board(board_index).motor(id).name()] = s;
  return out;
}

std::map<std::string, MotorState> MotorManager::exchange(
    const std::vector<std::pair<std::string, FrameBuilder>>& commands) {
  std::map<int, std::vector<std::pair<uint8_t, FrameBuilder>>> per_board;
  for (const auto& [name, fb] : commands) {
    HtMotor& m = motor(name);
    per_board[m.config().board].emplace_back(m.id(), fb);
  }
  // 先给每块板都发出去，再逐块收回复：各块板的 USB 收发同时进行，总耗时约等于最慢的一块
  std::map<int, std::vector<uint8_t>> pending;
  for (auto& [b, cmds] : per_board) pending[b] = board(b).exchange_begin(cmds);
  std::map<std::string, MotorState> out;
  for (auto& [b, ids] : pending) {
    for (auto& [name, s] : by_name(b, board(b).exchange_finish(ids))) out[name] = s;
  }
  return out;
}

std::map<std::string, MotorState> MotorManager::read_all() {
  std::vector<std::pair<std::string, FrameBuilder>> cmds;
  for (auto* m : motors()) cmds.emplace_back(m->name(), m->build_query());
  return exchange(cmds);
}

std::map<std::string, MotorState> MotorManager::set_vel_all(double vel) {
  std::vector<std::pair<std::string, FrameBuilder>> cmds;
  for (auto* m : motors()) cmds.emplace_back(m->name(), m->build_vel(vel));
  return exchange(cmds);
}

std::map<std::string, MotorState> MotorManager::set_vel_all(const std::map<std::string, double>& vels) {
  std::vector<std::pair<std::string, FrameBuilder>> cmds;
  for (const auto& [name, v] : vels) cmds.emplace_back(name, motor(name).build_vel(v));
  return exchange(cmds);
}

std::map<std::string, MotorState> MotorManager::stop_all() {
  std::map<std::string, MotorState> out;
  for (auto& b : boards_) {
    for (auto& [name, s] : by_name(b->index(), b->stop_all())) out[name] = s;
  }
  return out;
}

std::map<std::string, MotorState> MotorManager::brake_all() {
  std::map<std::string, MotorState> out;
  for (auto& b : boards_) {
    for (auto& [name, s] : by_name(b->index(), b->brake_all())) out[name] = s;
  }
  return out;
}

}  // namespace ht_fdcan_motor
