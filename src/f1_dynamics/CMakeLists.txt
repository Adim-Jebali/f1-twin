cmake_minimum_required(VERSION 3.8)
project(f1_dynamics)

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
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# Bibliothèque du modèle, sans dépendance ROS
add_library(vehicle_model SHARED src/vehicle_model.cpp)
target_include_directories(vehicle_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Nœud en composant (chargeable dans un container, zéro copie) + exécutable
add_library(f1_dynamics_component SHARED src/f1_dynamics_node.cpp)
target_link_libraries(f1_dynamics_component vehicle_model)
ament_target_dependencies(f1_dynamics_component
  rclcpp rclcpp_components f1_msgs nav_msgs geometry_msgs std_srvs tf2_ros)
rclcpp_components_register_node(f1_dynamics_component
  PLUGIN "f1_dynamics::F1DynamicsNode"
  EXECUTABLE f1_dynamics_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS vehicle_model f1_dynamics_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vehicle_model test/test_vehicle_model.cpp)
  target_link_libraries(test_vehicle_model vehicle_model)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
