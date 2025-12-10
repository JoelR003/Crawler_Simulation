cmake_minimum_required(VERSION 3.8)
project(simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(geometry_msgs REQUIRED)

find_package(ignition-cmake2 REQUIRED)

find_package(ignition-plugin1 REQUIRED COMPONENTS register)
set(IGN_PLUGIN_VER ${ignition-plugin1_VERSION_MAJOR})

find_package(ignition-gazebo6 REQUIRED)
set(IGN_GAZEBO_VER ${ignition-gazebo6_VERSION_MAJOR})

find_package(ignition-common4 REQUIRED)
set(IGN_COMMON_VER ${ignition-common4_VERSION_MAJOR})


add_executable(controller src/controller.cpp)
ament_target_dependencies(controller rclcpp tf2_ros geometry_msgs)

install(TARGETS
  controller
  DESTINATION lib/${PROJECT_NAME})


# Define the plugin library
add_library(AdhesionForce SHARED
  src/AdhesionForce.cc
)
target_include_directories(
  AdhesionForce PRIVATE include
)
set_property(TARGET AdhesionForce PROPERTY CXX_STANDARD 17)

target_link_libraries(AdhesionForce PRIVATE
  ignition-common${IGN_COMMON_VER}::ignition-common${IGN_COMMON_VER}
  ignition-plugin${IGN_PLUGIN_VER}::ignition-plugin${IGN_PLUGIN_VER}
  ignition-gazebo${IGN_GAZEBO_VER}::ignition-gazebo${IGN_GAZEBO_VER}
)

# Install the plugin
install(TARGETS AdhesionForce
  DESTINATION lib/${PROJECT_NAME}
)

# Defining the CinematicMotion plugin library
add_library(CinematicMotion SHARED
  src/CinematicMotion.cc
)
target_include_directories(
  CinematicMotion PRIVATE include
)
set_property(TARGET CinematicMotion PROPERTY CXX_STANDARD 17)

target_link_libraries(CinematicMotion PRIVATE
  ignition-common${IGN_COMMON_VER}::ignition-common${IGN_COMMON_VER}
  ignition-plugin${IGN_PLUGIN_VER}::ignition-plugin${IGN_PLUGIN_VER}
  ignition-gazebo${IGN_GAZEBO_VER}::ignition-gazebo${IGN_GAZEBO_VER}
)

install(TARGETS CinematicMotion
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files (Matches setup.py)
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install world files (Matches setup.py)
install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
  FILES_MATCHING PATTERN "*.sdf"
)

# Install model files
install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

ament_package()

