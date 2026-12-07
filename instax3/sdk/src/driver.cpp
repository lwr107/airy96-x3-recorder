#include "instax3/driver.hpp"

#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <stream/stream_delegate.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace instax3 {
namespace {

struct Preview final : ins_camera::StreamDelegate {
    Preview(std::size_t capacity, ImuCallback callback)
        : capacity(capacity), on_imu(std::move(callback)) {}

    void OnAudioData(const std::uint8_t*, std::size_t, std::int64_t) override {}
    void OnGyroData(const std::vector<ins_camera::GyroData>& samples) override {
        const auto received = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (on_imu) {
            for (const auto& s : samples) {
                // X3 live IMU timestamps are in milliseconds in the tested recording.
                const auto timestamp_us = std::llround(static_cast<long double>(s.timestamp) * 1000.0L);
                on_imu({timestamp_us, received, s.ax, s.ay, s.az, s.gx, s.gy, s.gz});
            }
        }
    }
    void OnExposureData(const ins_camera::ExposureData&) override {}

    void OnVideoData(const std::uint8_t* data, std::size_t size,
                     std::int64_t timestamp, std::uint8_t type, int index) override {
        const auto received = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (capacity == 0 || !data || size == 0) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex);
            const auto sequence = next_sequence++;
            try {
                packets.push_back({{data, data + size}, timestamp, received, sequence, type, index});
            } catch (const std::bad_alloc&) {
                ++dropped;
                return;
            }
            if (packets.size() > capacity) {
                packets.pop_front();
                ++dropped;
            }
        }
        ready.notify_one();
    }

    const std::size_t capacity;
    const ImuCallback on_imu;
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<VideoPacket> packets;
    std::uint64_t next_sequence = 0;
    std::uint64_t dropped = 0;
};

struct Devices {
    ins_camera::DeviceDiscovery discovery;
    decltype(discovery.GetAvailableDevices()) entries = discovery.GetAvailableDevices();

    ~Devices() { discovery.FreeDeviceDescriptors(entries); }
};

}  // namespace

struct Driver::Impl {
    explicit Impl(std::size_t capacity) : capacity(capacity) {}
    const std::size_t capacity;
    std::shared_ptr<Preview> preview;
    std::unique_ptr<ins_camera::Camera> camera;
    bool recording = false;
};

Driver::Driver(std::size_t queue_capacity) : impl_(std::make_unique<Impl>(queue_capacity)) {
    if (queue_capacity == 0) {
        throw std::invalid_argument("Preview queue capacity must be positive");
    }
}

Driver::~Driver() { close(); }

void Driver::open(const std::string& serial) {
    if (impl_->camera) {
        throw std::logic_error("Close the camera before opening it again");
    }
    Devices devices;
    const auto is_selected = [&serial](const auto& device) {
        return device.camera_type == ins_camera::CameraType::Insta360X3 &&
               (serial.empty() || device.serial_number == serial);
    };
    const auto device = std::find_if(devices.entries.begin(), devices.entries.end(), is_selected);
    if (device == devices.entries.end()) {
        throw std::runtime_error("No matching Insta360 X3. Check Android USB mode and permissions.");
    }
    if (std::count_if(devices.entries.begin(), devices.entries.end(), is_selected) > 1) {
        throw std::runtime_error("Multiple Insta360 X3 cameras found. Specify a serial number.");
    }
    auto camera = std::make_unique<ins_camera::Camera>(device->info);
    if (!camera->Open()) {
        camera->Close();
        throw std::runtime_error("Insta360 CameraSDK failed to open the X3");
    }
    impl_->camera = std::move(camera);
}

void Driver::start(ImuCallback on_imu, bool queue_video) {
    if (!impl_->camera || impl_->preview) {
        throw std::logic_error("Starting preview requires an open, idle camera");
    }
    impl_->preview = std::make_shared<Preview>(queue_video ? impl_->capacity : 0, std::move(on_imu));
    try {
        std::shared_ptr<ins_camera::StreamDelegate> delegate = impl_->preview;
        impl_->camera->SetStreamDelegate(delegate);
        ins_camera::LiveStreamParam params{};
        params.video_resolution = ins_camera::VideoResolution::RES_1920_960P30;
        params.lrv_video_resulution = params.video_resolution;
        params.video_bitrate = 512 * 1024;
        params.enable_audio = false;
        params.using_lrv = false;
        if (!impl_->camera->StartLiveStreaming(params)) {
            throw std::runtime_error("Insta360 CameraSDK failed to start X3 preview");
        }
    } catch (...) {
        close();
        throw;
    }
}

void Driver::start_card_recording() {
    if (!impl_->preview || impl_->recording)
        throw std::logic_error("Start the IMU stream before card recording");
    if (!impl_->camera->StartRecording())
        throw std::runtime_error("X3 rejected card recording; check SD card and camera mode");
    impl_->recording = true;
}

std::vector<std::string> Driver::stop_card_recording() {
    if (!impl_->recording) throw std::logic_error("No active card recording");
    auto result = impl_->camera->StopRecording();
    impl_->recording = false;
    if (result.Empty() || result.OriginUrls().empty())
        throw std::runtime_error("X3 did not confirm any recorded file on the card");
    const auto& files = result.OriginUrls();
    return {files.begin(), files.end()};
}

void Driver::close() noexcept {
    if (!impl_->camera) {
        return;
    }
    if (impl_->recording) {
        try { stop_card_recording(); } catch (...) {}
        impl_->recording = false;
    }
    if (impl_->preview) {
        try {
            impl_->camera->StopLiveStreaming();
        } catch (...) {
            // Continue closing the USB connection even if preview stop fails.
        }
    }
    try {
        impl_->camera->Close();
    } catch (...) {
        // The destructor must remain safe after USB disconnect.
    }
    impl_->camera.reset();
    impl_->preview.reset();
}

bool Driver::connected() const {
    return impl_->camera && impl_->camera->IsConnected();
}

int Driver::video_encode_type() const {
    if (!impl_->preview) {
        throw std::logic_error("Start preview before querying the video encoding");
    }
    return static_cast<int>(impl_->camera->GetVideoEncodeType());
}

std::optional<VideoPacket> Driver::read(std::chrono::milliseconds timeout) {
    if (!impl_->preview) {
        throw std::logic_error("Start preview before reading");
    }
    auto& preview = *impl_->preview;
    std::unique_lock<std::mutex> lock(preview.mutex);
    if (!preview.ready.wait_for(lock, timeout, [&preview] { return !preview.packets.empty(); })) {
        return std::nullopt;
    }
    auto packet = std::move(preview.packets.front());
    preview.packets.pop_front();
    return packet;
}

std::uint64_t Driver::dropped_packets() const {
    if (!impl_->preview) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(impl_->preview->mutex);
    return impl_->preview->dropped;
}

}  // namespace instax3
