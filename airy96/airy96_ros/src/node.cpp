#include "airy96/driver.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cmath>
#include <chrono>
#include <fstream>
#include <mutex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {

using sensor_msgs::msg::PointField;

// Sample both host clocks at callback entry, before allocation or waiting for the CSV lock.
struct CallbackTime {
  std::chrono::steady_clock::time_point monotonic = std::chrono::steady_clock::now();
  std::chrono::system_clock::time_point wall = std::chrono::system_clock::now();
};

PointField field(const char* name, std::uint32_t offset, std::uint8_t type) {
  PointField result;
  result.name = name;
  result.offset = offset;
  result.datatype = type;
  result.count = 1;
  return result;
}

builtin_interfaces::msg::Time stamp(double seconds) {
  if (!std::isfinite(seconds) || seconds < 0.0 ||
      seconds >= static_cast<double>(std::numeric_limits<std::int32_t>::max()) + 1.0) {
    throw std::range_error("Airy96 timestamp is outside the ROS 2 Time range");
  }
  const auto ns = std::llround(seconds * 1e9);
  const auto sec = ns / 1000000000;
  if (sec > std::numeric_limits<std::int32_t>::max()) {
    throw std::range_error("Airy96 timestamp rounds outside the ROS 2 Time range");
  }
  builtin_interfaces::msg::Time time;
  time.sec = static_cast<std::int32_t>(sec);
  time.nanosec = static_cast<std::uint32_t>(ns % 1000000000);
  return time;
}

template <typename T>
void store(std::uint8_t* data, std::size_t offset, T value) {
  std::memcpy(data + offset, &value, sizeof(value));
}

class AiryNode : public rclcpp::Node {
 public:
  AiryNode() : Node("airy96") {
    airy96::Config config;
    const auto input = setting<std::string>("input", "udp");
    if (input == "pcap") {
      config.input = airy96::Input::pcap;
    } else if (input != "udp") {
      throw std::invalid_argument("input must be udp or pcap");
    }
    const auto clock = setting<std::string>("clock", "sensor");
    if (clock == "host") {
      config.clock = airy96::Clock::host;
    } else if (clock != "sensor") {
      throw std::invalid_argument("clock must be sensor or host");
    }
    config.host_address = setting("host_address", config.host_address);
    config.multicast_group = setting("multicast_group", config.multicast_group);
    config.msop_port = port("msop_port", config.msop_port);
    config.difop_port = port("difop_port", config.difop_port);
    config.imu_port = port("imu_port", config.imu_port);
    config.wait_for_difop = setting("wait_for_difop", config.wait_for_difop);
    config.pcap_path = setting("pcap_path", config.pcap_path);
    config.pcap_rate = static_cast<float>(setting<double>("pcap_rate", config.pcap_rate));
    config.pcap_repeat = setting("pcap_repeat", config.pcap_repeat);
    config.pcap_vlan = setting("pcap_vlan", config.pcap_vlan);
    lidar_frame_ = setting<std::string>("lidar_frame", "airy96_link");
    imu_frame_ = setting<std::string>("imu_frame", "airy96_imu_link");
    if (lidar_frame_.empty() || (config.imu_port != 0 && imu_frame_.empty())) {
      throw std::invalid_argument("Published streams require non-empty frame IDs");
    }

    points_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        setting<std::string>("points_topic", "points"), rclcpp::SensorDataQoS());
    const auto imu_topic = setting<std::string>("imu_topic", "imu");
    if (config.imu_port != 0) {
      imu_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS());
    }
    const auto log_path = setting<std::string>("host_time_csv", "");
    if (!log_path.empty()) {
      host_times_.open(log_path);
      if (!host_times_) throw std::runtime_error("Cannot open " + log_path);
      host_times_ << "stream,header_sec,header_nanosec,host_monotonic_ns,host_unix_ns\n";
    }
    driver_.start(config, {
        [this](const airy96::Frame& frame) { publish(frame); },
        [this](const airy96::Imu& sample) { publish(sample); },
        [this](const std::string& error) { RCLCPP_WARN(get_logger(), "%s", error.c_str()); }});
  }

 private:
  template <typename T>
  T setting(const std::string& name, const T& value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  std::uint16_t port(const std::string& name, std::uint16_t default_value) {
    const auto value = setting<std::int64_t>(name, default_value);
    if (value < 0 || value > 65535) {
      throw std::invalid_argument(name + " must be in [0, 65535]");
    }
    return static_cast<std::uint16_t>(value);
  }

  void record_time(const char* stream, const builtin_interfaces::msg::Time& header,
                   const CallbackTime& received) {
    std::lock_guard<std::mutex> lock(time_mutex_);
    if (!host_times_.is_open()) return;
    using namespace std::chrono;
    const auto mono_ns = duration_cast<nanoseconds>(received.monotonic.time_since_epoch()).count();
    const auto unix_ns = duration_cast<nanoseconds>(received.wall.time_since_epoch()).count();
    host_times_ << stream << ',' << header.sec << ',' << header.nanosec << ','
                << mono_ns << ',' << unix_ns << '\n';
  }

  void publish(const airy96::Frame& frame) {
    const CallbackTime received;
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = stamp(frame.timestamp);
    record_time("points", msg->header.stamp, received);
    msg->header.frame_id = lidar_frame_;
    msg->height = 1;
    msg->width = static_cast<std::uint32_t>(frame.points.size());
    msg->fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
                   field("z", 8, PointField::FLOAT32), field("intensity", 12, PointField::FLOAT32),
                   field("ring", 16, PointField::UINT16), field("timestamp", 24, PointField::FLOAT64)};
    const std::uint16_t endian_probe = 1;
    msg->is_bigendian = *reinterpret_cast<const unsigned char*>(&endian_probe) == 0;
    msg->point_step = 32;
    msg->row_step = msg->point_step * msg->width;
    msg->is_dense = true;
    msg->data.resize(msg->row_step);
    auto* data = msg->data.data();
    for (const auto& point : frame.points) {
      store(data, 0, point.x);
      store(data, 4, point.y);
      store(data, 8, point.z);
      store(data, 12, point.intensity);
      store(data, 16, point.ring);
      store(data, 24, point.timestamp);
      data += msg->point_step;
    }
    points_->publish(std::move(msg));
  }

  void publish(const airy96::Imu& sample) {
    const CallbackTime received;
    auto msg = std::make_unique<sensor_msgs::msg::Imu>();
    msg->header.stamp = stamp(sample.timestamp);
    record_time("imu", msg->header.stamp, received);
    msg->header.frame_id = imu_frame_;
    msg->orientation_covariance[0] = -1.0;
    msg->angular_velocity.x = sample.angular_velocity[0];
    msg->angular_velocity.y = sample.angular_velocity[1];
    msg->angular_velocity.z = sample.angular_velocity[2];
    msg->linear_acceleration.x = sample.linear_acceleration[0];
    msg->linear_acceleration.y = sample.linear_acceleration[1];
    msg->linear_acceleration.z = sample.linear_acceleration[2];
    imu_->publish(std::move(msg));
  }

  std::string lidar_frame_;
  std::string imu_frame_;
  std::mutex time_mutex_;
  std::ofstream host_times_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  // Stop worker callbacks before tearing down publishers.
  airy96::Driver driver_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<AiryNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("airy96"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}

