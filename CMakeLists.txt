cmake_minimum_required(VERSION 3.10)
project(three_dof_ros2_control_hw)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++20 (OK on Humble)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)

# If you actually use these headers in your plugin code, keep them:
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# ---- Internal libs ----
add_library(motor_lib SHARED
  include/can_motor_handler/can_motor_handler.cpp
)
target_include_directories(motor_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(serial_to_can_lib SHARED
  include/serial_to_can/serial_to_can.cpp
)
target_include_directories(serial_to_can_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(utils_lib SHARED
  include/utils/utils.cpp
)
target_include_directories(utils_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ---- Main ros2_control plugin lib ----
add_library(${PROJECT_NAME} SHARED
  src/plugin.cpp
  src/three_dof_robot_hw.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  Eigen3
  sensor_msgs
  std_msgs
  geometry_msgs
)

# Link your internal libs into the plugin
target_link_libraries(${PROJECT_NAME}
  motor_lib
  serial_to_can_lib
  utils_lib
)

# ---- pluginlib export ----
pluginlib_export_plugin_description_file(hardware_interface three_dof_system_interface_plugins.xml)

# ---- Install ----
install(TARGETS
  ${PROJECT_NAME}
  motor_lib
  serial_to_can_lib
  utils_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY meshes/
  DESTINATION share/${PROJECT_NAME}/meshes
)

install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

# IMPORTANT: install plugin xml
install(FILES three_dof_system_interface_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
