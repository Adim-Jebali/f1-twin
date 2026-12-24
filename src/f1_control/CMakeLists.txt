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
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_package(Eigen3 REQUIRED)
add_library(pure_pursuit SHARED src/pure_pursuit.cpp src/mpc.cpp)
target_link_libraries(pure_pursuit Eigen3::Eigen)
target_include_directories(pure_pursuit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(controller_component SHARED src/controller_node.cpp)
target_link_libraries(controller_component pure_pursuit)
ament_target_dependencies(controller_component nav_msgs
  rclcpp rclcpp_components ament_index_cpp f1_msgs geometry_msgs std_msgs)
rclcpp_components_register_node(controller_component
  PLUGIN "f1_control::ControllerNode"
  EXECUTABLE controller_node)

# Environnement d'apprentissage (C, ctypes) sur le même modèle et le même MPC que le jumeau
find_package(f1_dynamics REQUIRED)
add_library(f1_gym SHARED src/f1_gym.cpp)
target_link_libraries(f1_gym pure_pursuit f1_dynamics::vehicle_model)

# Inférence de la politique RL (optionnelle) : ONNX Runtime C++ précompilé dans third_party/
get_filename_component(WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ORT_ROOT "${WS_ROOT}/third_party/onnxruntime-linux-x64-1.20.1" CACHE PATH "ONNX Runtime")
if(EXISTS "${ORT_ROOT}/include/onnxruntime_cxx_api.h")
  add_library(policy SHARED src/policy.cpp)
  target_include_directories(policy PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
    $<BUILD_INTERFACE:${ORT_ROOT}/include>)
  target_link_libraries(policy pure_pursuit ${ORT_ROOT}/lib/libonnxruntime.so)
  set_target_properties(policy PROPERTIES INSTALL_RPATH "${ORT_ROOT}/lib" BUILD_RPATH "${ORT_ROOT}/lib")
  target_compile_definitions(controller_component PRIVATE F1_HAS_POLICY=1)
  target_link_libraries(controller_component policy)
  set_target_properties(controller_component PROPERTIES INSTALL_RPATH "${ORT_ROOT}/lib" BUILD_RPATH "${ORT_ROOT}/lib")
  install(TARGETS policy EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
  message(STATUS "ONNX Runtime trouvé : contrôleur 'policy' disponible")
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS pure_pursuit controller_component f1_gym EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(f1_dynamics REQUIRED)
  ament_add_gtest(test_closed_loop test/test_closed_loop.cpp)
  target_link_libraries(test_closed_loop pure_pursuit f1_dynamics::vehicle_model)
  target_compile_definitions(test_closed_loop PRIVATE
    RACELINE_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../f1_track/data/raceline.csv"
    RACELINE_MINTIME_CSV="${CMAKE_CURRENT_SOURCE_DIR}/../f1_track/data/raceline_mintime.csv"
    POLICY_ONNX_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/../../models/policy_bc.onnx")
  if(TARGET policy)
    target_link_libraries(test_closed_loop policy)
    target_compile_definitions(test_closed_loop PRIVATE F1_HAS_POLICY=1)
  endif()
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
