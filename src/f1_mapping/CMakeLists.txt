cmake_minimum_required(VERSION 3.8)
project(f1_mapping)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -O2)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(voxel_map SHARED src/voxel_map.cpp)
target_include_directories(voxel_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

add_library(lidar_mapper_component SHARED src/lidar_mapper_node.cpp)
target_link_libraries(lidar_mapper_component voxel_map)
ament_target_dependencies(lidar_mapper_component rclcpp rclcpp_components nav_msgs sensor_msgs)
rclcpp_components_register_node(lidar_mapper_component
  PLUGIN "f1_mapping::LidarMapperNode" EXECUTABLE lidar_mapper_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS voxel_map lidar_mapper_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_voxel_map test/test_voxel_map.cpp)
  target_link_libraries(test_voxel_map voxel_map)
endif()
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
