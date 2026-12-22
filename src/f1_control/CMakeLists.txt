cmake_minimum_required(VERSION 3.8)
project(f1_control)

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
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_package(Eigen3 REQUIRED)
add_library(pure_pursuit SHARED src/pure_pursuit.cpp src/mpc.cpp)
target_link_libraries(pure_pursuit Eigen3::Eigen)
target_include_directories(pure_pursuit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(controller_component SHARED src/controller_node.cpp)
target_link_libraries(controller_component pure_pursuit)
ament_target_dependencies(controller_component
  rclcpp rclcpp_components ament_index_cpp f1_msgs geometry_msgs std_msgs)
rclcpp_components_register_node(controller_component
  PLUGIN "f1_control::ControllerNode"
  EXECUTABLE controller_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS pure_pursuit controller_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(f1_dynamics REQUIRED)
  ament_add_gtest(test_closed_loop test/test_closed_loop.cpp)
  target_link_libraries(test_closed_loop pure_pursuit f1_dynamics::vehicle_model)
  target_compile_definitions(test_closed_loop PRIVATE
    RACELINE_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../f1_track/data/raceline.csv"
    RACELINE_MINTIME_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../f1_track/data/raceline_mintime.csv")
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
