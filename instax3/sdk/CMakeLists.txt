cmake_minimum_required(VERSION 3.16)
project(instax3_sdk LANGUAGES CXX)

set(INSTA360_SDK_ROOT "" CACHE PATH "Extracted Insta360 Desktop Camera SDK")
find_path(INSTA360_INCLUDE_DIR camera/camera.h
  HINTS "${INSTA360_SDK_ROOT}/include" NO_DEFAULT_PATH)
find_library(INSTA360_CAMERA_LIBRARY NAMES CameraSDK
  HINTS "${INSTA360_SDK_ROOT}/lib" NO_DEFAULT_PATH)
if(NOT INSTA360_INCLUDE_DIR OR NOT INSTA360_CAMERA_LIBRARY)
  message(FATAL_ERROR "Set INSTA360_SDK_ROOT to the Insta360 Camera SDK with include/ and lib/.")
endif()
find_package(Threads REQUIRED)

add_library(instax3_sdk STATIC src/driver.cpp)
add_library(instax3::sdk ALIAS instax3_sdk)
target_compile_features(instax3_sdk PUBLIC cxx_std_17)
target_include_directories(instax3_sdk PUBLIC include)
target_include_directories(instax3_sdk SYSTEM PRIVATE "${INSTA360_INCLUDE_DIR}")
target_link_libraries(instax3_sdk PRIVATE Threads::Threads "${INSTA360_CAMERA_LIBRARY}")

add_executable(instax3_sample examples/sample.cpp)
target_link_libraries(instax3_sample PRIVATE instax3::sdk)
