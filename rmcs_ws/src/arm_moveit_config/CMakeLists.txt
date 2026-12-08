cmake_minimum_required(VERSION 3.22)
project(arm_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(jgarm_kinematics SHARED src/jgarm_kinematics.cpp)
target_compile_features(jgarm_kinematics PRIVATE cxx_std_20)
target_compile_definitions(jgarm_kinematics PRIVATE SEVEN_DOF_IK_SCALAR=double)
# Reuse the header-only solver without linking the RMCS hardware components.
target_include_directories(jgarm_kinematics PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../rmcs_core/src")
target_link_libraries(jgarm_kinematics PRIVATE
  moveit_core::moveit_kinematics_base
  moveit_core::moveit_robot_state
  pluginlib::pluginlib
  rclcpp::rclcpp)

pluginlib_export_plugin_description_file(moveit_core kinematics_plugin.xml)

add_library(jgarm_planning_adapters SHARED src/validate_trajectory.cpp)
target_compile_features(jgarm_planning_adapters PRIVATE cxx_std_20)
target_link_libraries(jgarm_planning_adapters PRIVATE
  moveit_core::moveit_planning_interface
  moveit_core::moveit_planning_scene
  pluginlib::pluginlib
  rclcpp::rclcpp)
pluginlib_export_plugin_description_file(moveit_core planning_adapters_plugin.xml)

install(TARGETS jgarm_kinematics jgarm_planning_adapters LIBRARY DESTINATION lib)

ament_package()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
