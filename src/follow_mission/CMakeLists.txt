cmake_minimum_required(VERSION 3.8)
project(follow_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(follow_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(mission_manager src/mission_manager.cpp)
target_include_directories(mission_manager PRIVATE include)
ament_target_dependencies(mission_manager rclcpp px4_msgs follow_msgs std_msgs std_srvs)

install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion test/test_motion.cpp)
  target_include_directories(test_motion PRIVATE include)
endif()

ament_package()
