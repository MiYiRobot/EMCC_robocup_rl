// IMU 测试节点：用 ImuDriver 读取模块数据，按模块输出频率发布 ROS 2 话题，并定时打印姿态角。
//
//   ros2 run hiwonder_imu imu_test_node --ros-args -p port:=/dev/ttyUSB0
//
// 发布：
//   /imu/data_raw  sensor_msgs/Imu          每组数据发一次（约 200 Hz），sensor_data QoS。
//                                           姿态无效时 orientation_covariance[0] = -1
//   /imu/status    std_msgs/String (JSON)   10 Hz，字段与 imu_real.py 一致，robot_interface.py 可直接订阅
//   /imu/mag       sensor_msgs/MagneticField  publish_mag:=true 时发布；数值是原始计数值，未换算成特斯拉
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/string.hpp>

#include "hiwonder_imu/imu_driver.hpp"

using namespace std::chrono_literals;
using hiwonder_imu::Clock;
using hiwonder_imu::ImuDriver;
using hiwonder_imu::ImuSample;

namespace {

std::string json_num(const std::optional<double>& v) {
  if (!v) return "null";
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.6f", *v);
  return buf;
}

constexpr double kRad2Deg = 180.0 / M_PI;

}  // namespace

class ImuTestNode : public rclcpp::Node {
 public:
  ImuTestNode() : Node("hiwonder_imu") 
  {
    ImuDriver::Options opt;
    opt.port = declare_parameter<std::string>("port", opt.port);
    opt.baud = static_cast<int>(declare_parameter<int>("baud", opt.baud));
    opt.timeout_sec = declare_parameter<double>("timeout_sec", opt.timeout_sec);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    const double print_period = declare_parameter<double>("print_period", 0.5);
    const bool publish_mag = declare_parameter<bool>("publish_mag", false);
    if (!(print_period > 0)) throw std::invalid_argument("print_period 必须大于零");

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<std_msgs::msg::String>("/imu/status", 10);
    if (publish_mag) mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("/imu/mag", rclcpp::SensorDataQoS());

    if (driver_.start(opt)) {
      RCLCPP_INFO(get_logger(), "串口 %s 已打开（%d），等待数据", opt.port.c_str(), opt.baud);
    } else {
      RCLCPP_WARN(get_logger(), "%s，后台每秒重试", driver_.status().last_error.c_str());
    }

    status_timer_ = create_wall_timer(100ms, [this] { publish_status(); });
    print_timer_ = create_wall_timer(std::chrono::duration<double>(print_period), [this] { print(); });
    last_print_ = Clock::now();
    // 单独线程等数据并发布，频率跟随模块输出，不受 ROS 定时器限制
    pub_thread_ = std::thread([this] { publish_loop(); });
  }

  ~ImuTestNode() override {
    stop_ = true;
    if (pub_thread_.joinable()) pub_thread_.join();
    driver_.stop();
  }

 private:
  void publish_loop() 
  {
    try {
      publish_loop_impl();
    } catch (const std::exception& e) {
      // Ctrl+C 后 ROS 上下文已关闭时发布可能抛异常，正常退出即可
      if (rclcpp::ok()) RCLCPP_ERROR(get_logger(), "发布线程异常退出: %s", e.what());
    }
  }

  void publish_loop_impl() 
  {
    ImuSample s;
    while (!stop_ && rclcpp::ok()) 
    {
      if (!driver_.wait_for_sample(s, 100ms)) continue;
      // 主机接收时刻换算成 ROS 时间
      const auto lag = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - s.stamp);
      const rclcpp::Time stamp = now() - rclcpp::Duration(lag);

      sensor_msgs::msg::Imu msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id_;
      msg.linear_acceleration.x = s.linear_acceleration.x;
      msg.linear_acceleration.y = s.linear_acceleration.y;
      msg.linear_acceleration.z = s.linear_acceleration.z;
      msg.angular_velocity.x = s.angular_velocity.x;
      msg.angular_velocity.y = s.angular_velocity.y;
      msg.angular_velocity.z = s.angular_velocity.z;
      if (s.orientation_valid) {
        msg.orientation.x = s.orientation.x;
        msg.orientation.y = s.orientation.y;
        msg.orientation.z = s.orientation.z;
        msg.orientation.w = s.orientation.w;
        msg.orientation_covariance[0] = 0.0;  // 全零协方差表示噪声未知，与 imu_real.py 一致
      } else {
        msg.orientation_covariance[0] = -1.0;
      }
      imu_pub_->publish(msg);
      ++published_;

      if (mag_pub_ && s.mag_valid) 
      {
        sensor_msgs::msg::MagneticField m;
        m.header = msg.header;
        m.magnetic_field.x = s.magnetic_field.x;
        m.magnetic_field.y = s.magnetic_field.y;
        m.magnetic_field.z = s.magnetic_field.z;
        mag_pub_->publish(m);
      }

      std::lock_guard<std::mutex> lock(last_mutex_);
      last_ = s;
    }
  }

  void publish_status() 
  {
    const auto st = driver_.status();
    std::ostringstream os;
    os << "{\"connected\": " << (st.connected ? "true" : "false")
       << ", \"valid\": " << (st.imu_valid ? "true" : "false")
       << ", \"age_sec\": {\"acc\": " << json_num(st.acc_age_sec) << ", \"gyro\": " << json_num(st.gyro_age_sec) << "}"
       << ", \"frames\": {\"acc\": " << st.acc_frames << ", \"gyro\": " << st.gyro_frames
       << ", \"angle\": " << st.angle_frames << ", \"mag\": " << st.mag_frames << "}"
       << ", \"orientation_valid\": " << (st.orientation_valid ? "true" : "false")
       << ", \"orientation_age_sec\": " << json_num(st.angle_age_sec)
       << ", \"orientation_convention\": \"vendor_RzRyRx_xyzw\""
       << ", \"orientation_accuracy_verified\": false"
       << ", \"published\": " << published_.load()
       << ", \"bad_checksums\": " << st.bad_checksums << "}";
    std_msgs::msg::String msg;
    msg.data = os.str();
    status_pub_->publish(msg);
  }

  void print() {
    const auto now = Clock::now();
    const uint64_t count = published_.load();
    const double hz = (count - last_count_) / std::chrono::duration<double>(now - last_print_).count();
    last_count_ = count;
    last_print_ = now;

    const auto st = driver_.status();
    ImuSample s;
    {
      std::lock_guard<std::mutex> lock(last_mutex_);
      s = last_;
    }
    const char* state = !st.connected ? "未连接" : !st.imu_valid ? "数据超时" : !st.orientation_valid ? "姿态无效" : "OK";
    if (s.seq == 0 || !s.orientation_valid) {
      std::printf("[IMU] Roll    --.--°  Pitch   --.--°  Yaw    --.--°  | %5.1f Hz | %s\n", hz, state);
    } else {
      // 用发布出去的四元数反算欧拉角，顺便验证四元数换算正确
      const auto e = hiwonder_imu::quaternion_to_euler(s.orientation);
      std::printf("[IMU] Roll %+8.2f°  Pitch %+7.2f°  Yaw %+8.2f°  | %5.1f Hz | %s\n",
                  e.roll * kRad2Deg, e.pitch * kRad2Deg, e.yaw * kRad2Deg, hz, state);
    }
    std::fflush(stdout);
  }

  ImuDriver driver_;
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_, print_timer_;
  std::thread pub_thread_;
  std::atomic<bool> stop_{false};
  std::atomic<uint64_t> published_{0};
  uint64_t last_count_ = 0;
  Clock::time_point last_print_;
  std::mutex last_mutex_;
  ImuSample last_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int ret = 0;
  try {
    auto node = std::make_shared<ImuTestNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "imu_test_node 退出: %s\n", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
