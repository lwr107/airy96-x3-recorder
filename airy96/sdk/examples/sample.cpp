#include "airy96/driver.hpp"

#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>

namespace {
volatile std::sig_atomic_t done = 0;
void stop_signal(int) { done = 1; }
}

int main(int argc, char** argv) {
  if (argc > 2) {
    std::cerr << "Usage: airy96_sample [capture.pcap]\n";
    return 2;
  }
  airy96::Config config;
  if (argc == 2) {
    config.input = airy96::Input::pcap;
    config.pcap_path = argv[1];
  }
  std::signal(SIGINT, stop_signal);
  std::signal(SIGTERM, stop_signal);
  try {
    airy96::Driver driver;
    driver.start(config, {
        [](const airy96::Frame& frame) {
          std::cout << frame.sequence << " " << std::fixed << std::setprecision(6)
                    << frame.timestamp << " " << frame.points.size() << " points\n";
        },
        {},
        [](const std::string& message) { std::cerr << message << '\n'; }});
    while (!done) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

