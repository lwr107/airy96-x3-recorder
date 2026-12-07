#include "airy96/driver.hpp"

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/msg/point_cloud_msg.hpp>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace airy96 {
namespace rs = robosense::lidar;
using VendorCloud = PointCloudT<PointXYZIRT>;

struct Driver::Session {
  explicit Session(Callbacks handlers) : callbacks(std::move(handlers)) {}

  void report(const std::string& message) const noexcept {
    try {
      if (callbacks.error) {
        callbacks.error(message);
      }
    } catch (...) {
      // An application exception must not unwind an upstream worker thread.
    }
  }

  template <typename Callback, typename Value>
  void deliver(const Callback& callback, const Value& value) const noexcept {
    try {
      callback(value);
    } catch (...) {
      report("Airy96 data callback threw an exception");
    }
  }

  Callbacks callbacks;
  Frame frame{};
  rs::LidarDriver<VendorCloud> driver;
};

Driver::Driver() = default;
Driver::~Driver() = default;

void Driver::start(const Config& config, Callbacks callbacks) {
  if (session_) {
    throw std::logic_error("Airy96 is already running");
  }
  if (!callbacks.frame || config.msop_port == 0 || config.difop_port == 0 ||
      config.msop_port == config.difop_port || config.imu_port == config.msop_port ||
      config.imu_port == config.difop_port) {
    throw std::invalid_argument("Airy96 requires a frame callback and distinct enabled ports");
  }
  if (config.input == Input::pcap &&
      (config.pcap_path.empty() || !std::isfinite(config.pcap_rate) || config.pcap_rate <= 0)) {
    throw std::invalid_argument("PCAP mode requires a path and a finite positive replay rate");
  }

  rs::RSDriverParam params;
  params.lidar_type = rs::LidarType::RSAIRY;
  params.input_type = config.input == Input::udp ? rs::InputType::ONLINE_LIDAR : rs::InputType::PCAP_FILE;
  params.input_param.host_address = config.host_address;
  params.input_param.group_address = config.multicast_group;
  params.input_param.msop_port = config.msop_port;
  params.input_param.difop_port = config.difop_port;
  params.input_param.imu_port = config.imu_port;
  params.input_param.pcap_path = config.pcap_path;
  params.input_param.pcap_rate = config.pcap_rate;
  params.input_param.pcap_repeat = config.pcap_repeat;
  params.input_param.use_vlan = config.pcap_vlan;
  params.decoder_param.use_lidar_clock = config.clock == Clock::sensor;
  params.decoder_param.wait_for_difop = config.wait_for_difop;
  params.decoder_param.dense_points = true;
  params.decoder_param.ts_first_point = true;

  auto session = std::make_unique<Session>(std::move(callbacks));
  auto* active = session.get();
  active->driver.regExceptionCallback([active](const rs::Error& error) {
    active->report(error.toString());
  });
  active->driver.regPointCloudCallback(
      [] { return std::make_shared<VendorCloud>(); },
      [active](const std::shared_ptr<VendorCloud>& cloud) {
        auto& frame = active->frame;
        frame.sequence = cloud->seq;
        frame.timestamp = cloud->timestamp;
        frame.points.clear();
        frame.points.reserve(cloud->points.size());
        for (const auto& point : cloud->points) {
          frame.points.push_back({point.x, point.y, point.z, static_cast<float>(point.intensity),
                                  point.ring, point.timestamp});
        }
        active->deliver(active->callbacks.frame, frame);
      });
  if (config.imu_port != 0 && active->callbacks.imu) {
    active->driver.regImuDataCallback(
        [] { return std::make_shared<rs::ImuData>(); },
        [active](const std::shared_ptr<rs::ImuData>& sample) {
          constexpr double gravity = 9.80665;
          const Imu imu{sample->timestamp,
                        {sample->angular_velocity_x, sample->angular_velocity_y, sample->angular_velocity_z},
                        {sample->linear_acceleration_x * gravity, sample->linear_acceleration_y * gravity,
                         sample->linear_acceleration_z * gravity}};
          active->deliver(active->callbacks.imu, imu);
        });
  }
  if (!active->driver.init(params) || !active->driver.start()) {
    throw std::runtime_error("Could not initialize or start Airy96");
  }
  session_ = std::move(session);
}

void Driver::stop() {
  session_.reset();
}

}  // namespace airy96

