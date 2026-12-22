cmake_minimum_required(VERSION 3.8)
project(f1_localization)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(ekf SHARED src/ekf.cpp src/scan_matcher.cpp)
target_include_directories(ekf PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> ${EIGEN3_INCLUDE_DIR})

add_library(ekf_component SHARED src/ekf_node.cpp)
target_link_libraries(ekf_component ekf)
ament_target_dependencies(ekf_component rclcpp rclcpp_components sensor_msgs nav_msgs std_msgs)
rclcpp_components_register_node(ekf_component PLUGIN "f1_localization::EkfNode" EXECUTABLE ekf_node)

add_library(lidar_localizer_component SHARED src/lidar_localizer_node.cpp)
target_link_libraries(lidar_localizer_component ekf)
ament_target_dependencies(lidar_localizer_component rclcpp rclcpp_components sensor_msgs nav_msgs std_msgs geometry_msgs)
rclcpp_components_register_node(lidar_localizer_component
  PLUGIN "f1_localization::LidarLocalizerNode" EXECUTABLE lidar_localizer_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ekf ekf_component lidar_localizer_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ekf test/test_ekf.cpp)
  target_link_libraries(test_ekf ekf)
  ament_add_gtest(test_scan_matcher test/test_scan_matcher.cpp)
  target_link_libraries(test_scan_matcher ekf)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
