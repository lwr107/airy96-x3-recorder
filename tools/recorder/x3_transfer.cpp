#include <camera/camera.h>
#include <camera/device_discovery.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;

bool download(ins_camera::Camera& camera, const char* remote,
              const char* local, const char* evidence) {
    std::mutex mutex;
    std::condition_variable changed;
    auto last_progress = Clock::now();
    std::int64_t total = -1;
    std::int64_t current = -1;
    bool inconsistent = false;
    bool done = false;
    bool stalled = false;
    std::thread watchdog([&] {
        std::unique_lock<std::mutex> lock(mutex);
        while (!done) {
            const auto deadline = last_progress + std::chrono::seconds(60);
            changed.wait_until(lock, deadline);
            if (!done && Clock::now() >= last_progress + std::chrono::seconds(60)) {
                stalled = true;
                lock.unlock();
                try {
                    camera.CancelDownload();
                } catch (const std::exception& error) {
                    std::cerr << "CancelDownload failed: " << error.what() << '\n';
                } catch (...) {
                    std::cerr << "CancelDownload failed\n";
                }
                return;
            }
        }
    });

    bool ok = false;
    try {
        ok = camera.DownloadCameraFile(remote, local,
            [&](std::int64_t bytes, std::int64_t expected) {
                std::lock_guard<std::mutex> lock(mutex);
                if (expected > 0) {
                    if (total > 0 && total != expected) inconsistent = true;
                    total = expected;
                }
                if (bytes < 0 || (total > 0 && bytes > total)) inconsistent = true;
                if (bytes > current) last_progress = Clock::now();
                current = bytes;
                changed.notify_one();
            });
    } catch (const std::exception& error) {
        std::cerr << "DownloadCameraFile failed: " << error.what() << '\n';
    } catch (...) {
        std::cerr << "DownloadCameraFile failed\n";
    }
    {
        std::lock_guard<std::mutex> lock(mutex);
        done = true;
        changed.notify_one();
    }
    watchdog.join();

    std::ifstream input(local, std::ios::binary | std::ios::ate);
    const auto actual = input ? static_cast<std::int64_t>(input.tellg()) : -1;
    const bool complete = !stalled && !inconsistent && total > 0 && current == total;
    std::ofstream report(evidence);
    report << std::boolalpha << "{\"sdk_return\":" << ok
           << ",\"progress_complete\":" << complete << ",\"size_bytes\":" << actual
           << ",\"sdk_total_bytes\":" << total << ",\"sdk_current_bytes\":" << current
           << ",\"stalled\":" << stalled << ",\"inconsistent_progress\":" << inconsistent << "}\n";
    report.close();
    return report && ok && complete && total == actual;
}
}  // namespace

int main(int argc, char** argv) {
    const bool list = argc == 3 && std::string(argv[1]) == "list";
    const bool transfer = argc == 5 && std::string(argv[1]) == "download";
    if (!list && !transfer) {
        std::cerr << "usage: x3_transfer list OUTPUT | download REMOTE LOCAL EVIDENCE\n";
        return 2;
    }
    try {
        ins_camera::DeviceDiscovery discovery;
        const auto devices = discovery.GetAvailableDevices();
        if (devices.size() != 1 || devices.front().camera_type != ins_camera::CameraType::Insta360X3) {
            std::cerr << "Expected one connected Insta360 X3\n";
            return 3;
        }
        ins_camera::Camera camera(devices.front().info);
        if (!camera.Open()) return 4;
        bool ok;
        if (list) {
            std::ofstream file(argv[2]);
            for (const auto& item : camera.GetCameraFilesList()) file << item << '\n';
            file.close();
            ok = static_cast<bool>(file);
        } else {
            const auto files = camera.GetCameraFilesList();
            ok = std::find(files.begin(), files.end(), argv[2]) != files.end();
            if (ok) {
                ok = download(camera, argv[2], argv[3], argv[4]);
            } else {
                std::cerr << "Requested recording is absent from the SD card list: " << argv[2] << '\n';
            }
        }
        camera.Close();
        return ok ? 0 : 5;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 6;
    }
}
