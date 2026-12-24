
cmake_minimum_required(VERSION 3.16)
project(avp_rviz_plugins)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(vehicle_state_panel SHARED
  src/vehicle_state_panel.cpp
  src/planning_control_panel.cpp
)

target_compile_features(vehicle_state_panel PUBLIC cxx_std_17)

ament_target_dependencies(vehicle_state_panel
  rclcpp
  rviz_common
  pluginlib
  std_msgs
  std_srvs
)

target_link_libraries(vehicle_state_panel Qt5::Widgets)

pluginlib_export_plugin_description_file(
  rviz_common plugin_description.xml
)

install(TARGETS vehicle_state_panel
  LIBRARY DESTINATION lib
)

ament_package()
