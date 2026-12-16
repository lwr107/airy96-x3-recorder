#include <camera/camera.h>
#include <camera/device_discovery.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;

bool download(ins_camera::Camera& camera, const char* remote,
              const char* local, const char* evidence, const std::string& serial) {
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
           << ",\"stalled\":" << stalled << ",\"inconsistent_progress\":" << inconsistent
           << ",\"camera_serial\":" << std::quoted(serial) << "}\n";
    report.close();
    return report && ok && complete && total == actual;
}

bool is_insv(const std::string& path) {
    if (path.size() < 6) return false;
    auto ext = path.substr(path.size() - 5);
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".insv";
}

std::vector<std::string> card_list(ins_camera::Camera& camera) {
    int count = 0;
    if (!camera.GetCameraFilesCount(count) || count < 0)
        throw std::runtime_error("Cannot read the camera file count");
    auto paths = camera.GetCameraFilesList();
    if (count > 0 && paths.empty())
        throw std::runtime_error("Camera inventory unexpectedly empty");
    return paths;
}

bool erase(ins_camera::Camera& camera, std::vector<std::string> paths, bool all_insv) {
    auto live = card_list(camera);
    if (all_insv) {
        std::copy_if(live.begin(), live.end(), std::back_inserter(paths), is_insv);
    }
    if (!std::all_of(paths.begin(), paths.end(), is_insv))
        throw std::runtime_error("Expected exact INSV paths");
    size_t removed = 0;
    for (const auto& path : paths) {
        if (std::find(live.begin(), live.end(), path) == live.end()) continue;
        std::cout << "Deleting camera INSV: " << path << std::endl;
        const bool ok = camera.DeleteCameraFile(path);
        live = card_list(camera);  // Some cameras remove the companion lens as well.
        if (!ok || std::find(live.begin(), live.end(), path) != live.end()) {
            std::cerr << "Deletion unconfirmed: " << path << std::endl;
            return false;
        }
        ++removed;
    }
    for (const auto& path : paths) {
        if (std::find(live.begin(), live.end(), path) != live.end()) return false;
    }
    std::cout << "Confirmed absent: " << paths.size() << " targeted INSV(s); "
              << removed << " successful delete call(s)." << std::endl;
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    const bool list = argc == 3 && std::string(argv[1]) == "list";
    const bool transfer = argc == 5 && std::string(argv[1]) == "download";
    const bool pair = argc == 5 && std::string(argv[1]) == "delete-pair";
    const bool clear = argc == 2 && std::string(argv[1]) == "clear-camera-insv";
    if (!list && !transfer && !pair && !clear) {
        std::cerr << "usage: x3_transfer list OUTPUT | download REMOTE LOCAL EVIDENCE | "
                     "delete-pair SERIAL REMOTE00 REMOTE10 | clear-camera-insv\n";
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
        } else if (clear) {
            ok = erase(camera, {}, true);
        } else if (pair) {
            if (devices.front().serial_number.empty() || devices.front().serial_number != argv[2])
                throw std::runtime_error("Connected X3 differs from the download camera");
            ok = erase(camera, {argv[3], argv[4]}, false);
        } else {
            const auto files = camera.GetCameraFilesList();
            ok = std::find(files.begin(), files.end(), argv[2]) != files.end();
            if (ok) {
                ok = download(camera, argv[2], argv[3], argv[4], devices.front().serial_number);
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
