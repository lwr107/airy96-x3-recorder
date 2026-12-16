#include "instax3/driver.hpp"

#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <stream/stream_delegate.h>

#include <algorithm>
#include <thread>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <cstdlib>
#include <fstream>
#include <iomanip>

namespace instax3 {
namespace {

using Clock = std::chrono::steady_clock;

struct SdkCall {
    const char* name;
    Clock::time_point start = Clock::now();

    explicit SdkCall(const char* name, const std::string& args = "") : name(name) {
        log("begin", args);
    }
    void log(const char* event, const std::string& detail) const {
        using namespace std::chrono;
        const auto wall = duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
        const auto now = Clock::now();
        const auto elapsed = duration_cast<microseconds>(now - start).count();
        const auto monotonic = duration_cast<nanoseconds>(now.time_since_epoch()).count();
        std::fprintf(stderr, "[X3] epoch_us=%lld %s %s %s elapsed_us=%lld host_monotonic_ns=%lld\n",
                     static_cast<long long>(wall), name, event, detail.c_str(),
                     static_cast<long long>(elapsed), static_cast<long long>(monotonic));
        std::fflush(stderr);
    }
    bool result(bool ok) const {
        log("return", ok ? "true" : "false");
        return ok;
    }
};

void close_camera(ins_camera::Camera& camera) {
    SdkCall call("Close");
    camera.Close();
    call.log("return", "void");
}

struct Preview final : ins_camera::StreamDelegate {
    struct TimingEvent {
        enum class Kind { Imu, Exposure, Video } kind = Kind::Imu;
        std::uint64_t sequence = 0;
        std::uint64_t batch_id = 0;
        std::int64_t host_monotonic_ns = 0;
        std::int64_t host_unix_ns = 0;
        std::int64_t callback_processing_duration_ns = 0;
        std::int64_t clock_pair_bracket_ns = 0;
        std::uint64_t imu_dispatch_queue_depth = 0;
        std::uint64_t timing_queue_depth = 0;
        std::int64_t camera_timestamp = 0;
        double exposure_timestamp_raw = 0.0;
        double exposure_time = 0.0;
        std::uint8_t stream_type = 0;
        int stream_index = 0;
        std::size_t size = 0;
        std::vector<ins_camera::GyroData> samples;
    };

    Preview(std::size_t capacity, ImuCallback callback)
        : capacity(capacity), on_imu(std::move(callback)) {
        // X3_TIMING_ASYNC_V4_4: raw SDK callback data is written by a worker.
        if (const char* dir = std::getenv("X3_TIMING_LOG_DIR")) {
            if (*dir) {
                const std::string base(dir);
                imu_log.open(base + "/imu_sdk_raw.csv");
                exposure_log.open(base + "/exposure_sdk_raw.csv");
                video_log.open(base + "/preview_callbacks_raw.csv");
                const char* schema = std::getenv("X3_TIMING_LOG_SCHEMA");
                separate_batch_receipt = schema && std::string(schema) == "raw-v4.4";
                log_raw_imu = separate_batch_receipt || (schema && std::string(schema) == "raw-v4.2");
                if (log_raw_imu) {
                    imu_batches.open(base + "/imu_sdk_batches_raw.csv");
                    if (separate_batch_receipt) {
                        imu_batches << "batch_id,batch_size,batch_callback_host_monotonic_ns,"
                                       "batch_callback_host_unix_ns,callback_processing_duration_ns,"
                                       "clock_pair_bracket_ns,imu_dispatch_queue_depth,timing_queue_depth\n";
                    } else {
                        imu_batches << "batch_id,batch_size,host_monotonic_ns\n";
                    }
                }
                if (!imu_log || !exposure_log || !video_log || (log_raw_imu && !imu_batches))
                    throw std::runtime_error("Cannot open X3 callback timing logs");
                imu_log << "batch_id,sample_index,batch_size,"
                        << (log_raw_imu ? "camera_timestamp_raw" : "camera_timestamp_ns")
                        << (separate_batch_receipt ? "" : ",host_monotonic_ns")
                        << ",ax,ay,az,gx,gy,gz\n" << std::setprecision(17);
                exposure_log << "sequence,host_monotonic_ns,timestamp_raw,exposure_time_raw\n" << std::setprecision(17);
                video_log << "sequence,camera_timestamp_raw,host_monotonic_ns,stream_type,stream_index,size\n";
                timing_enabled = true;
            }
        }
        try {
            if (timing_enabled) timing_writer = std::thread(&Preview::timing_writer_loop, this);
            if (on_imu) imu_dispatcher = std::thread(&Preview::imu_dispatch_loop, this);
        } catch (...) {
            {
                std::lock_guard<std::mutex> lock(imu_dispatch_mutex);
                imu_dispatch_stop = true;
            }
            imu_dispatch_ready.notify_all();
            if (imu_dispatcher.joinable()) imu_dispatcher.join();
            {
                std::lock_guard<std::mutex> lock(timing_mutex);
                timing_stop = true;
            }
            timing_ready.notify_all();
            if (timing_writer.joinable()) timing_writer.join();
            throw;
        }
    }

    ~Preview() {
        {
            std::lock_guard<std::mutex> lock(imu_dispatch_mutex);
            imu_dispatch_stop = true;
        }
        imu_dispatch_ready.notify_all();
        if (imu_dispatcher.joinable()) imu_dispatcher.join();

        {
            std::lock_guard<std::mutex> lock(timing_mutex);
            timing_stop = true;
        }
        timing_ready.notify_all();
        if (timing_writer.joinable()) timing_writer.join();

        std::fprintf(stderr,
            "[X3_TIMING] logger_version=X3_TIMING_ASYNC_V4_4 timing_imu_batches=%llu timing_imu_samples=%llu timing_video_events=%llu "
            "timing_exposure_events=%llu timing_queue_max=%llu timing_enqueue_errors=%llu "
            "timing_write_errors=%llu imu_dispatch_batches=%llu imu_dispatch_samples=%llu "
            "imu_dispatch_queue_max=%llu imu_dispatch_enqueue_errors=%llu imu_callback_errors=%llu "
            "preview_video_queue_dropped=%llu\n",
            static_cast<unsigned long long>(timing_imu_batches_written),
            static_cast<unsigned long long>(timing_imu_samples_written),
            static_cast<unsigned long long>(timing_video_events_written),
            static_cast<unsigned long long>(timing_exposure_events_written),
            static_cast<unsigned long long>(timing_queue_max),
            static_cast<unsigned long long>(timing_enqueue_errors.load()),
            static_cast<unsigned long long>(timing_write_errors),
            static_cast<unsigned long long>(imu_dispatch_batches_written),
            static_cast<unsigned long long>(imu_dispatch_samples_written),
            static_cast<unsigned long long>(imu_dispatch_queue_max),
            static_cast<unsigned long long>(imu_dispatch_enqueue_errors.load()),
            static_cast<unsigned long long>(imu_callback_errors),
            static_cast<unsigned long long>(dropped));
        std::fflush(stderr);
    }

    void OnAudioData(const std::uint8_t*, std::size_t, std::int64_t) override {}

    void OnGyroData(const std::vector<ins_camera::GyroData>& samples) override {
        // Bracket CLOCK_REALTIME with two STEADY_CLOCK reads. The monotonic
        // midpoint is the closest paired receipt time; bracket width is retained.
        const auto host_before = Clock::now();
        const auto unix_now = std::chrono::system_clock::now();
        const auto host_after = Clock::now();
        const auto host_mid = host_before + (host_after - host_before) / 2;
        const auto received = std::chrono::duration_cast<std::chrono::nanoseconds>(
            host_mid.time_since_epoch()).count();
        const auto received_unix = std::chrono::duration_cast<std::chrono::nanoseconds>(
            unix_now.time_since_epoch()).count();
        const auto pair_bracket = std::chrono::duration_cast<std::chrono::nanoseconds>(
            host_after - host_before).count();

        std::uint64_t dispatch_depth = 0;
        if (on_imu) {
            try {
                std::vector<ImuSample> converted;
                converted.reserve(samples.size());
                for (const auto& s : samples) {
                    // The tested X3 live GyroData timestamp unit is milliseconds.
                    const auto timestamp_us = std::llround(static_cast<long double>(s.timestamp) * 1000.0L);
                    converted.push_back({timestamp_us, received, received_unix,
                                         s.ax, s.ay, s.az, s.gx, s.gy, s.gz});
                }
                dispatch_depth = enqueue_imu_dispatch(std::move(converted));
            } catch (...) {
                ++imu_dispatch_enqueue_errors;
            }
        }
        enqueue_imu_log(samples, received, received_unix, host_before,
                        pair_bracket, dispatch_depth);
    }

    void OnExposureData(const ins_camera::ExposureData& data) override {
        if (!timing_enabled) return;
        TimingEvent event;
        event.kind = TimingEvent::Kind::Exposure;
        event.sequence = exposure_sequence.fetch_add(1);
        event.host_monotonic_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch()).count();
        event.exposure_timestamp_raw = data.timestamp;
        event.exposure_time = data.exposure_time;
        enqueue_timing(std::move(event));
    }

    void OnVideoData(const std::uint8_t* data, std::size_t size,
                     std::int64_t timestamp, std::uint8_t type, int index) override {
        const auto received = std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch()).count();
        if (timing_enabled) {
            TimingEvent event;
            event.kind = TimingEvent::Kind::Video;
            event.sequence = video_sequence.fetch_add(1);
            event.host_monotonic_ns = received;
            event.camera_timestamp = timestamp;
            event.stream_type = type;
            event.stream_index = index;
            event.size = size;
            enqueue_timing(std::move(event));
        }
        if (capacity == 0 || !data || size == 0) return;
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

private:
    std::uint64_t enqueue_imu_dispatch(std::vector<ImuSample>&& batch) noexcept {
        try {
            std::lock_guard<std::mutex> lock(imu_dispatch_mutex);
            imu_dispatch_queue.push_back(std::move(batch));
            const auto depth = static_cast<std::uint64_t>(imu_dispatch_queue.size());
            if (depth > imu_dispatch_queue_max) imu_dispatch_queue_max = depth;
            imu_dispatch_ready.notify_one();
            return depth;
        } catch (...) {
            ++imu_dispatch_enqueue_errors;
            return 0;
        }
    }

    void imu_dispatch_loop() noexcept {
        for (;;) {
            std::vector<ImuSample> batch;
            {
                std::unique_lock<std::mutex> lock(imu_dispatch_mutex);
                imu_dispatch_ready.wait(lock, [this] {
                    return imu_dispatch_stop || !imu_dispatch_queue.empty();
                });
                if (imu_dispatch_queue.empty() && imu_dispatch_stop) break;
                batch = std::move(imu_dispatch_queue.front());
                imu_dispatch_queue.pop_front();
            }
            ++imu_dispatch_batches_written;
            for (const auto& sample : batch) {
                try {
                    on_imu(sample);
                    ++imu_dispatch_samples_written;
                } catch (...) {
                    ++imu_callback_errors;
                }
            }
        }
    }

    void enqueue_imu_log(const std::vector<ins_camera::GyroData>& samples,
                         std::int64_t mono, std::int64_t unix_ns,
                         Clock::time_point callback_start, std::int64_t pair_bracket,
                         std::uint64_t dispatch_depth) noexcept {
        if (!timing_enabled) return;
        try {
            TimingEvent event;
            event.kind = TimingEvent::Kind::Imu;
            event.batch_id = imu_batch_sequence.fetch_add(1);
            event.host_monotonic_ns = mono;
            event.host_unix_ns = unix_ns;
            event.clock_pair_bracket_ns = pair_bracket;
            event.imu_dispatch_queue_depth = dispatch_depth;
            event.samples = samples;
            event.callback_processing_duration_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                Clock::now() - callback_start).count();
            enqueue_timing(std::move(event));
        } catch (...) {
            ++timing_enqueue_errors;
        }
    }

    void enqueue_timing(TimingEvent&& event) noexcept {
        try {
            std::lock_guard<std::mutex> lock(timing_mutex);
            timing_queue.push_back(std::move(event));
            const auto depth = static_cast<std::uint64_t>(timing_queue.size());
            if (depth > timing_queue_max) timing_queue_max = depth;
            if (!timing_queue.empty() && timing_queue.back().kind == TimingEvent::Kind::Imu)
                timing_queue.back().timing_queue_depth = depth;
            timing_ready.notify_one();
        } catch (...) {
            ++timing_enqueue_errors;
        }
    }

    void write_timing_event(const TimingEvent& event) {
        if (event.kind == TimingEvent::Kind::Imu) {
            if (log_raw_imu) {
                imu_batches << event.batch_id << ',' << event.samples.size() << ','
                            << event.host_monotonic_ns;
                if (separate_batch_receipt) {
                    imu_batches << ',' << event.host_unix_ns << ','
                                << event.callback_processing_duration_ns << ','
                                << event.clock_pair_bracket_ns << ','
                                << event.imu_dispatch_queue_depth << ','
                                << event.timing_queue_depth;
                }
                imu_batches << '\n';
            }
            std::size_t sample_index = 0;
            for (const auto& sample : event.samples) {
                imu_log << event.batch_id << ',' << sample_index++ << ','
                        << event.samples.size() << ',';
                if (log_raw_imu) {
                    imu_log << sample.timestamp;
                } else {
                    imu_log << std::llround(static_cast<long double>(sample.timestamp) * 1000000.0L);
                }
                if (!separate_batch_receipt) imu_log << ',' << event.host_monotonic_ns;
                imu_log << ',' << sample.ax << ',' << sample.ay << ',' << sample.az
                        << ',' << sample.gx << ',' << sample.gy << ',' << sample.gz << '\n';
            }
            ++timing_imu_batches_written;
            timing_imu_samples_written += event.samples.size();
        } else if (event.kind == TimingEvent::Kind::Exposure) {
            exposure_log << event.sequence << ',' << event.host_monotonic_ns << ','
                         << event.exposure_timestamp_raw << ',' << event.exposure_time << '\n';
            ++timing_exposure_events_written;
        } else if (event.kind == TimingEvent::Kind::Video) {
            video_log << event.sequence << ',' << event.camera_timestamp << ','
                      << event.host_monotonic_ns << ','
                      << static_cast<unsigned>(event.stream_type) << ','
                      << event.stream_index << ',' << event.size << '\n';
            ++timing_video_events_written;
        }
        if (!imu_log || (log_raw_imu && !imu_batches) || !exposure_log || !video_log)
            timing_write_failed = true;
    }

    void flush_timing_streams() noexcept {
        if (!timing_enabled) return;
        imu_log.flush();
        if (log_raw_imu) imu_batches.flush();
        exposure_log.flush();
        video_log.flush();
        if (!imu_log || (log_raw_imu && !imu_batches) || !exposure_log || !video_log)
            timing_write_failed = true;
    }

    void timing_writer_loop() noexcept {
        auto last_flush = Clock::now();
        for (;;) {
            TimingEvent event;
            bool have_event = false;
            {
                std::unique_lock<std::mutex> lock(timing_mutex);
                timing_ready.wait_for(lock, std::chrono::milliseconds(200), [this] {
                    return timing_stop || !timing_queue.empty();
                });
                if (!timing_queue.empty()) {
                    event = std::move(timing_queue.front());
                    timing_queue.pop_front();
                    have_event = true;
                } else if (timing_stop) {
                    break;
                }
            }
            if (have_event) {
                try { write_timing_event(event); }
                catch (...) { timing_write_failed = true; }
            }
            const auto now = Clock::now();
            if (now - last_flush >= std::chrono::milliseconds(250)) {
                flush_timing_streams();
                last_flush = now;
            }
        }
        flush_timing_streams();
        if (timing_write_failed) ++timing_write_errors;
    }

    bool timing_enabled = false;
    bool log_raw_imu = false;
    bool separate_batch_receipt = false;
    std::ofstream imu_log, imu_batches, exposure_log, video_log;

    std::mutex timing_mutex;
    std::condition_variable timing_ready;
    std::deque<TimingEvent> timing_queue;
    std::thread timing_writer;
    bool timing_stop = false;
    std::uint64_t timing_queue_max = 0;
    std::atomic<std::uint64_t> timing_enqueue_errors{0};
    std::uint64_t timing_write_errors = 0;
    bool timing_write_failed = false;
    std::uint64_t timing_imu_batches_written = 0;
    std::uint64_t timing_imu_samples_written = 0;
    std::uint64_t timing_video_events_written = 0;
    std::uint64_t timing_exposure_events_written = 0;

    std::mutex imu_dispatch_mutex;
    std::condition_variable imu_dispatch_ready;
    std::deque<std::vector<ImuSample>> imu_dispatch_queue;
    std::thread imu_dispatcher;
    bool imu_dispatch_stop = false;
    std::uint64_t imu_dispatch_queue_max = 0;
    std::atomic<std::uint64_t> imu_dispatch_enqueue_errors{0};
    std::uint64_t imu_dispatch_batches_written = 0;
    std::uint64_t imu_dispatch_samples_written = 0;
    std::uint64_t imu_callback_errors = 0;

    std::atomic<std::uint64_t> imu_batch_sequence{0};
    std::atomic<std::uint64_t> exposure_sequence{0};
    std::atomic<std::uint64_t> video_sequence{0};
};
struct Devices {
    ins_camera::DeviceDiscovery discovery;
    decltype(discovery.GetAvailableDevices()) entries;

    Devices() {
        SdkCall call("GetAvailableDevices");
        entries = discovery.GetAvailableDevices();
        call.log("return", "count=" + std::to_string(entries.size()));
    }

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
    SdkCall call("Open", "serial=" + device->serial_number);
    if (!call.result(camera->Open())) {
        close_camera(*camera);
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
        SdkCall call("StartLiveStreaming", "1920x960p30 bitrate=" + std::to_string(params.video_bitrate) +
                     " audio=0 lrv=0 gyro=1");
        if (!call.result(impl_->camera->StartLiveStreaming(params))) {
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
    SdkCall call("StartRecording");
    if (!call.result(impl_->camera->StartRecording()))
        throw std::runtime_error("X3 rejected card recording; check SD card and camera mode");
    impl_->recording = true;
}

std::vector<std::string> Driver::stop_card_recording() {
    if (!impl_->recording) throw std::logic_error("No active card recording");
    SdkCall call("StopRecording");
    auto result = impl_->camera->StopRecording();
    std::string urls;
    for (const auto& url : result.OriginUrls()) urls += " " + url;
    call.log("return", "urls=" + urls);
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
            SdkCall call("StopLiveStreaming");
            call.result(impl_->camera->StopLiveStreaming());
        } catch (...) {
            // Continue closing the USB connection even if preview stop fails.
        }
    }
    try {
        close_camera(*impl_->camera);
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
