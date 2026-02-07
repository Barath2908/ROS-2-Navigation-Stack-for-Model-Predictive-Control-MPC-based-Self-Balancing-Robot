cmake_minimum_required(VERSION 3.8)
project(balance_mpc)

# C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

# Find OSQP
find_package(osqp QUIET)
if(NOT osqp_FOUND)
  find_library(OSQP_LIB osqp)
  find_path(OSQP_INCLUDE osqp/osqp.h)
  if(OSQP_LIB AND OSQP_INCLUDE)
    set(OSQP_FOUND TRUE)
  endif()
endif()

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${OSQP_INCLUDE}
)

# MPC Controller library
add_library(mpc_controller SHARED
  src/mpc_controller.cpp
)
target_include_directories(mpc_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mpc_controller
  Eigen3::Eigen
  ${OSQP_LIB}
)

# Balance node executable
add_executable(balance_node
  src/balance_node.cpp
)
target_link_libraries(balance_node
  mpc_controller
)
ament_target_dependencies(balance_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
)

# Install targets
install(TARGETS
  mpc_controller
  balance_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Export
ament_export_include_directories(include)
ament_export_libraries(mpc_controller)
ament_export_dependencies(
  rclcpp
  std_msgs
  sensor_msgs
  Eigen3
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
