cmake_minimum_required(VERSION 3.22)
project(airy96_ros VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

add_subdirectory(../sdk sdk)
add_executable(airy96_node src/node.cpp)
target_link_libraries(airy96_node PRIVATE airy96::sdk)
ament_target_dependencies(airy96_node PUBLIC rclcpp sensor_msgs rcl_interfaces)
set_target_properties(airy96_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")

install(TARGETS airy96_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()

