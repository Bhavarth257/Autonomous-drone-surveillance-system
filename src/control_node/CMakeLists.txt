cmake_minimum_required(VERSION 3.8)
project(control_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# If testing, enable linting and testing options
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # The following line skips the linter which checks for copyrights
  # Comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # The following line skips cpplint (only works in a git repo)
  # Comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Declare executables
add_executable(control_node src/control_node.cpp)
add_executable(command_node src/command_node.cpp)

# Link dependencies
ament_target_dependencies(control_node rclcpp px4_msgs std_msgs sensor_msgs geometry_msgs)
ament_target_dependencies(command_node rclcpp px4_msgs std_msgs)

# Install executables
install(TARGETS  
  control_node
  command_node
  DESTINATION lib/${PROJECT_NAME})

# Install other necessary files
ament_package()