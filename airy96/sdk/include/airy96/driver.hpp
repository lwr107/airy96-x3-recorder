#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace airy96 {

enum class Clock { sensor, host };
enum class Input { udp, pcap };

struct Config {
  Input input = Input::udp;
  Clock clock = Clock::sensor;
  std::string host_address = "0.0.0.0";
  std::string multicast_group = "0.0.0.0";
  std::uint16_t msop_port = 6699;
  std::uint16_t difop_port = 7788;
  std::uint16_t imu_port = 6688;  // Zero disables standalone IMU packets.
  std::string pcap_path;
  float pcap_rate = 1.0F;
  bool pcap_repeat = false;
  bool pcap_vlan = false;
  bool wait_for_difop = true;
};

struct Point {
  float x, y, z;  // Metres in the vendor LiDAR coordinate frame.
  float intensity;
  std::uint16_t ring;
  double timestamp;  // Absolute seconds in the selected clock domain.
};

struct Frame {
  std::uint32_t sequence;
  double timestamp;  // Upstream first-point frame timestamp, in seconds.
  std::vector<Point> points;
};

struct Imu {
  double timestamp;
  std::array<double, 3> angular_velocity;     // rad/s
  std::array<double, 3> linear_acceleration;  // m/s²
};

struct Callbacks {
  std::function<void(const Frame&)> frame;
  std::function<void(const Imu&)> imu;
  std::function<void(const std::string&)> error;
};

// Callbacks run on driver threads. References are valid only during a callback.
// Callbacks may run concurrently. Serialize start/stop on a control thread and
// keep callbacks short. Never stop or destroy the driver inside a callback.
class Driver {
 public:
  Driver();
  ~Driver();
  Driver(const Driver&) = delete;
  Driver& operator=(const Driver&) = delete;

  void start(const Config& config, Callbacks callbacks);
  void stop();

 private:
  struct Session;
  std::unique_ptr<Session> session_;
};

}  // namespace airy96

