#include "instax3/driver.hpp"

#include <charconv>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void stop_signal(int) { stop_requested = 1; }
}

int main(int argc, char** argv) {
    const bool card = argc > 1 && std::string_view(argv[1]) == "--card";
    if (card) { ++argv; --argc; }
    if (argc < 3 || argc > 4) {
        std::cerr << "Usage: instax3_sample NEW_OUTPUT_DIR SECONDS [SERIAL]\n";
        return 2;
    }
    const std::string_view duration_arg(argv[2]);
    int seconds = 0;
    const auto end = duration_arg.data() + duration_arg.size();
    const auto parsed = std::from_chars(duration_arg.data(), end, seconds);
    if (parsed.ec != std::errc{} || parsed.ptr != end || seconds <= 0) {
        std::cerr << "SECONDS must be a positive integer\n";
        return 2;
    }

    std::signal(SIGINT, stop_signal);
    std::signal(SIGTERM, stop_signal);
    try {
        using namespace std::chrono;
        const std::filesystem::path output(argv[1]);
        std::ofstream imu;
        std::mutex imu_mutex;
        std::uint64_t imu_count = 0;
        instax3::Driver camera;
        camera.open(argc == 4 ? argv[3] : "");
        if (!std::filesystem::create_directory(output)) {
            throw std::runtime_error("Output directory already exists");
        }
        const char* schema = std::getenv("X3_TIMING_LOG_SCHEMA");
        const bool raw_only = card && schema && std::string_view(schema) == "raw-v4.3";
        instax3::ImuCallback handle_imu;
        if (!raw_only) {
            imu.open(output / "imu.csv");
            imu << "camera_timestamp_us,host_monotonic_ns,batch_callback_host_unix_ns,ax,ay,az,gx,gy,gz\n"
                << std::fixed << std::setprecision(9);
            if (!imu) throw std::runtime_error("Cannot create imu.csv");
            handle_imu = [&](const instax3::ImuSample& s) {
                std::lock_guard<std::mutex> lock(imu_mutex);
                imu << s.camera_timestamp_us << ',' << s.host_monotonic_ns << ','
                    << s.host_unix_ns << ','<< s.ax << ',' << s.ay << ',' << s.az << ','
                    << s.gx << ',' << s.gy << ',' << s.gz << '\n';
                if (imu) ++imu_count;
            };
        }
        camera.start(handle_imu, true);
        if (card) {
            std::ofstream files;
            files.exceptions(std::ios::failbit | std::ios::badbit);
            files.open(output / "camera_files.txt");
            const auto cam_dir = output / "InstaX3";
            std::filesystem::create_directories(cam_dir);

            std::ofstream preview_index(cam_dir / "preview_packets.csv");
            std::ofstream preview_video(cam_dir / "preview_video.bin",
                                        std::ios::binary);

            if (!preview_index || !preview_video)
                throw std::runtime_error("Cannot create preview files");

            preview_index.exceptions(std::ios::failbit | std::ios::badbit);
            preview_video.exceptions(std::ios::failbit | std::ios::badbit);

            preview_index << "sequence,camera_timestamp,host_monotonic_ns,"
                             "stream_type,stream_index,offset,size\n";

            std::uint64_t preview_offset = 0;
            std::uint64_t preview_count = 0;

            camera.start_card_recording();
            std::uint64_t initial_count;
            {
                std::lock_guard<std::mutex> lock(imu_mutex);
                initial_count = imu_count;
            }
            std::cout << "X3 recording to SD card" << std::endl;
            const auto deadline = steady_clock::now() + std::chrono::seconds(seconds);
            while (!stop_requested && steady_clock::now() < deadline) {
                if (!camera.connected()) throw std::runtime_error("X3 disconnected during card recording");
                auto packet = camera.read(milliseconds(100));
                if (!packet) continue;

                preview_video.write(
                    reinterpret_cast<const char*>(packet->bytes.data()),
                    packet->bytes.size());

                preview_index << packet->sequence << ','
                    << packet->camera_timestamp << ','
                    << packet->host_monotonic_ns << ','
                    << static_cast<unsigned>(packet->stream_type) << ','
                    << packet->stream_index << ','
                    << preview_offset << ','
                    << packet->bytes.size() << '\n';

                preview_offset += packet->bytes.size();
                ++preview_count;
            }
            for (const auto& file : camera.stop_card_recording()) files << file << '\n';
            files.close();
            preview_index.close();
            preview_video.close();

            std::cout << "Preview packets: " << preview_count
                      << ", queue drops: " << camera.dropped_packets()
                      << std::endl;

            if (preview_count == 0)
                std::cerr << "WARNING: No preview packets during card recording\n";

            camera.close();
            bool received_during_recording;
            {
                std::lock_guard<std::mutex> lock(imu_mutex);
                received_during_recording = imu_count > initial_count;
            }
            if (!raw_only) {
                imu.close();
                if (!imu || !received_during_recording)
                    throw std::runtime_error("X3 card recording completed but IMU data is missing or incomplete");
                std::cout << "X3 IMU samples: " << imu_count << '\n';
            }
            if (raw_only && stop_requested) return 130;
            return 0;
        }
        std::ofstream video(output / "video.bin", std::ios::binary);
        std::ofstream index(output / "packets.csv");
        video.exceptions(std::ios::failbit | std::ios::badbit);
        index.exceptions(std::ios::failbit | std::ios::badbit);
        index << "sequence,camera_timestamp,host_monotonic_ns,stream_type,stream_index,offset,size\n";
        const int encoding = camera.video_encode_type();
        const auto start = steady_clock::now();
        const auto deadline = start + std::chrono::seconds(seconds);
        auto last_packet = start;
        std::uint64_t offset = 0;
        std::uint64_t count = 0;
        while (!stop_requested && steady_clock::now() < deadline) {
            auto packet = camera.read(milliseconds(100));
            if (!packet) {
                if (steady_clock::now() - last_packet >= std::chrono::seconds(3)) {
                    throw std::runtime_error(camera.connected() ? "Video preview timed out" : "Camera disconnected");
                }
                continue;
            }
            last_packet = steady_clock::now();
            video.write(reinterpret_cast<const char*>(packet->bytes.data()), packet->bytes.size());
            index << packet->sequence << ',' << packet->camera_timestamp << ','
                  << packet->host_monotonic_ns << ',' << static_cast<unsigned>(packet->stream_type)
                  << ',' << packet->stream_index << ',' << offset << ',' << packet->bytes.size() << '\n';
            offset += packet->bytes.size();
            ++count;
        }
        const auto dropped = camera.dropped_packets();
        camera.close();
        imu.close();
        if (!imu) throw std::runtime_error("Failed writing imu.csv");
        std::cout << "X3 IMU samples: " << imu_count << '\n';
        if (!imu_count) std::cerr << "X3 returned no IMU samples\n";
        index.close();
        video.close();
        std::cout << "SDK encoding ID: " << encoding << ", packets: " << count
                  << ", queue drops: " << dropped << '\n';
        if (count == 0 || dropped != 0) {
            std::cerr << "Capture is incomplete\n";
            return 1;
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
