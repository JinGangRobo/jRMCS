cmake_minimum_required(VERSION 3.12)
project(arm_description)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c11")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++20")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies(REQUIRED xacro)

# Keep the installed model readable by plain URDF parsers.
xacro_add_xacro_file(urdf/JGarm.urdf JGarm.urdf)
add_custom_target(jgarm_urdf ALL DEPENDS "${XACRO_OUTPUT_FILE}")
install(FILES "${XACRO_OUTPUT_FILE}" DESTINATION share/${PROJECT_NAME}/urdf)

install(
  DIRECTORY launch meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
