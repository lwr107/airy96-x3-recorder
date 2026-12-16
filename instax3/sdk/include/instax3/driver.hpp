#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace instax3 {

struct ImuSample {
    std::int64_t camera_timestamp_us, host_monotonic_ns, host_unix_ns;
    double ax, ay, az, gx, gy, gz;
};
using ImuCallback = std::function<void(const ImuSample&)>;

struct VideoPacket {
    std::vector<std::uint8_t> bytes;
    std::int64_t camera_timestamp;
    std::int64_t host_monotonic_ns;
    std::uint64_t sequence;
    std::uint8_t stream_type;
    int stream_index;
};

// Call public methods serially from the consumer thread.
class Driver {
public:
    explicit Driver(std::size_t queue_capacity = 128);
    ~Driver();

    void open(const std::string& serial = {});
    void start(ImuCallback on_imu = {}, bool queue_video = true);
    void start_card_recording();
    std::vector<std::string> stop_card_recording();
    void close() noexcept;
    bool connected() const;
    int video_encode_type() const;
    std::optional<VideoPacket> read(std::chrono::milliseconds timeout);
    std::uint64_t dropped_packets() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace instax3
