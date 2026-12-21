cmake_minimum_required(VERSION 3.8)
project(f1_track)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(f1_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(track SHARED src/track.cpp)
target_include_directories(track PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(track_server_component SHARED src/track_server_node.cpp)
target_link_libraries(track_server_component track)
ament_target_dependencies(track_server_component
  rclcpp rclcpp_components ament_index_cpp f1_msgs nav_msgs geometry_msgs)
rclcpp_components_register_node(track_server_component
  PLUGIN "f1_track::TrackServerNode"
  EXECUTABLE track_server_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS track track_server_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY data DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_track test/test_track.cpp)
  target_link_libraries(test_track track)
  target_compile_definitions(test_track PRIVATE TRACK_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
