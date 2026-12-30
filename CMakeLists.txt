cmake_minimum_required(VERSION 3.16)
project(humanoid_motion_server LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Pin system Python 3.10 (ROS 2 Humble ABI) before pinocchio/pybind11 search.
set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "System Python3")
set(Python3_FIND_STRATEGY LOCATION)
set(Python3_ROOT_DIR "/usr")

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(humanoid_motion_interfaces REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(BULLET REQUIRED bullet-float64)
find_package(urdfdom REQUIRED)
find_package(urdfdom_headers REQUIRED)

# 1. Core C++17 Pinocchio + Eigen differential IK & URDF kinematics library
add_library(hc_pinocchio_ik STATIC
  src/pinocchio_ik_core.cpp
  src/pinocchio_kinematics_model.cpp
)
target_include_directories(hc_pinocchio_ik PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${urdfdom_INCLUDE_DIRS}
  ${urdfdom_headers_INCLUDE_DIRS}
)
target_link_libraries(hc_pinocchio_ik PUBLIC
  pinocchio::pinocchio_default
  pinocchio::pinocchio_parsers
  ${urdfdom_LIBRARIES}
  yaml-cpp
)
target_compile_options(hc_pinocchio_ik PRIVATE -O3 -Wall -Wextra)

# 2. Core C++17 Pinocchio + Bullet3 (float64) self-collision guard library
add_library(hc_collision_guard STATIC
  src/collision_guard_core.cpp
)
target_compile_definitions(hc_collision_guard PUBLIC BT_USE_DOUBLE_PRECISION)
target_include_directories(hc_collision_guard PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${BULLET_INCLUDE_DIRS}
  ${urdfdom_INCLUDE_DIRS}
  ${urdfdom_headers_INCLUDE_DIRS}
)
target_link_libraries(hc_collision_guard PUBLIC
  pinocchio::pinocchio_default
  pinocchio::pinocchio_parsers
  pinocchio::pinocchio_collision
  ${urdfdom_LIBRARIES}
  BulletCollision-float64
  LinearMath-float64
)
target_compile_options(hc_collision_guard PRIVATE -O3 -Wall -Wextra)

# 3. Motion server domain helpers (channel/sdk/robot_api config, quintic/SLERP trajectory, DAgger wire)
add_library(hc_motion_runtime STATIC
  src/channel_config.cpp
  src/trajectory.cpp
  src/ownership_wire.cpp
)
target_include_directories(hc_motion_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(hc_motion_runtime PUBLIC
  hc_pinocchio_ik
  yaml-cpp
)
target_compile_options(hc_motion_runtime PRIVATE -O3 -Wall -Wextra)

# 4. Unified C++17 ROS 2 executable: supports standard Motion Server mode AND `--v23-config <yaml>` mode
add_executable(humanoid_motion_control_node
  src/motion_control_node.cpp
  src/v23_solver_node.cpp
  src/main_motion_control.cpp
)
target_include_directories(humanoid_motion_control_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(humanoid_motion_control_node PRIVATE
  hc_motion_runtime
  hc_collision_guard
  hc_pinocchio_ik
  yaml-cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  ${humanoid_motion_interfaces_TARGETS}
)
target_compile_options(humanoid_motion_control_node PRIVATE -O3 -Wall -Wextra)

add_executable(hc_pinocchio_sim_node
  src/pinocchio_sim_node.cpp
)
target_include_directories(hc_pinocchio_sim_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(hc_pinocchio_sim_node PRIVATE
  hc_pinocchio_ik
  yaml-cpp
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)
target_compile_options(hc_pinocchio_sim_node PRIVATE -O3 -Wall -Wextra)

install(TARGETS
  humanoid_motion_control_node
  hc_pinocchio_sim_node
  DESTINATION lib/${PROJECT_NAME}
)

# 5. Python package (ServoJServer compatibility) + optional C++17 pybind11 extensions
ament_python_install_package(${PROJECT_NAME})

option(BUILD_PYBIND_MODULES "Build pybind11 Python extensions for IK and collision guard" ON)
if(BUILD_PYBIND_MODULES)
  find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
  find_package(pybind11 REQUIRED)

  pybind11_add_module(_v23_ik_cpp MODULE src/pybind_ik.cpp)
  target_link_libraries(_v23_ik_cpp PRIVATE hc_pinocchio_ik)
  target_compile_options(_v23_ik_cpp PRIVATE -O3 -Wall -Wextra)

  pybind11_add_module(_collision_guard_cpp MODULE src/pybind_collision.cpp)
  target_link_libraries(_collision_guard_cpp PRIVATE hc_collision_guard)
  target_compile_options(_collision_guard_cpp PRIVATE -O3 -Wall -Wextra)

  install(TARGETS
    _v23_ik_cpp
    _collision_guard_cpp
    LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
  )
endif()

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ik_and_collision
    test/test_ik_and_collision.cpp
    test/test_permit_lease.cpp
    test/test_v23_feedback.cpp
  )
  target_include_directories(test_ik_and_collision PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
  )
  target_link_libraries(test_ik_and_collision
    hc_motion_runtime
    hc_collision_guard
    hc_pinocchio_ik
  )
endif()

ament_package()

