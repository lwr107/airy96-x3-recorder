cmake_minimum_required(VERSION 3.22)
project(airy96_sdk VERSION 0.1.0 LANGUAGES CXX)

include(FetchContent)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Threads REQUIRED)
find_path(PCAP_INCLUDE_DIR pcap.h REQUIRED)
find_library(PCAP_LIBRARY pcap REQUIRED)

FetchContent_Declare(rs_driver
  GIT_REPOSITORY https://github.com/RoboSense-LiDAR/rs_driver.git
  GIT_TAG 897b14d3bdb6186a75df27ba51b65b5bd5557723
  SOURCE_SUBDIR src)
FetchContent_MakeAvailable(rs_driver)

# Generate the only configured header required by the upstream header-only API.
function(configure_rs_driver_version)
  set(PROJECT_VERSION_MAJOR 1)
  set(PROJECT_VERSION_MINOR 5)
  set(PROJECT_VERSION_PATCH 20)
  configure_file("${rs_driver_SOURCE_DIR}/src/rs_driver/macro/version.hpp.in"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/rs_driver/macro/version.hpp" @ONLY)
endfunction()
configure_rs_driver_version()

add_library(airy96_sdk SHARED src/driver.cpp)
add_library(airy96::sdk ALIAS airy96_sdk)
set_target_properties(airy96_sdk PROPERTIES EXPORT_NAME sdk SOVERSION 0)
target_compile_features(airy96_sdk PUBLIC cxx_std_17)
target_include_directories(airy96_sdk PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_include_directories(airy96_sdk SYSTEM PRIVATE
  "${rs_driver_SOURCE_DIR}/src" "${CMAKE_CURRENT_BINARY_DIR}/generated" "${PCAP_INCLUDE_DIR}")
target_link_libraries(airy96_sdk PRIVATE Threads::Threads "${PCAP_LIBRARY}")

option(AIRY96_BUILD_EXAMPLES "Build standalone SDK example" ${PROJECT_IS_TOP_LEVEL})
if(AIRY96_BUILD_EXAMPLES)
  add_executable(airy96_sample examples/sample.cpp)
  target_link_libraries(airy96_sample PRIVATE airy96::sdk)
endif()

install(TARGETS airy96_sdk EXPORT airy96_sdkTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES "${rs_driver_SOURCE_DIR}/LICENSE" DESTINATION ${CMAKE_INSTALL_DATADIR}/airy96_sdk
  RENAME RoboSense-LICENSE)
set(package_dir "${CMAKE_INSTALL_LIBDIR}/cmake/airy96_sdk")
install(EXPORT airy96_sdkTargets NAMESPACE airy96:: DESTINATION "${package_dir}")
configure_package_config_file(cmake/airy96_sdkConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/airy96_sdkConfig.cmake" INSTALL_DESTINATION "${package_dir}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/airy96_sdkConfig.cmake" DESTINATION "${package_dir}")

