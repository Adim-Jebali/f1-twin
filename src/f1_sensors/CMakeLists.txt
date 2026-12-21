cmake_minimum_required(VERSION 3.8)
project(f1_sensors)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(f1_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(sensors_component SHARED src/proprio_sensors_node.cpp)
target_include_directories(sensors_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sensors_component rclcpp rclcpp_components f1_msgs sensor_msgs nav_msgs std_msgs geometry_msgs)
rclcpp_components_register_node(sensors_component
  PLUGIN "f1_sensors::ProprioSensorsNode" EXECUTABLE proprio_sensors_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS sensors_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_noise test/test_noise.cpp)
  target_include_directories(test_noise PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
