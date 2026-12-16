cmake_minimum_required(VERSION 3.16)
project(airy96_x3_recorder LANGUAGES CXX)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
add_subdirectory("../../instax3/sdk" instax3)

find_package(Threads REQUIRED)
add_executable(x3_transfer x3_transfer.cpp)
target_compile_features(x3_transfer PRIVATE cxx_std_17)
target_include_directories(x3_transfer SYSTEM PRIVATE "${INSTA360_INCLUDE_DIR}")
target_link_libraries(x3_transfer PRIVATE "${INSTA360_CAMERA_LIBRARY}" Threads::Threads)
