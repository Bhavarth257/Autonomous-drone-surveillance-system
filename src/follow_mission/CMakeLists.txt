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
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# Planning core: no ROS, unit-tested on its own
add_library(follow_planning src/occupancy_map.cpp src/planner.cpp src/city_map.cpp src/depth_mapper.cpp)
target_include_directories(follow_planning PUBLIC include)
target_link_libraries(follow_planning yaml-cpp)
target_compile_options(follow_planning PRIVATE -O2)

add_executable(mission_manager src/mission_manager.cpp)
target_link_libraries(mission_manager follow_planning)
ament_target_dependencies(mission_manager rclcpp px4_msgs follow_msgs std_msgs std_srvs sensor_msgs nav_msgs geometry_msgs)

install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion test/test_motion.cpp)
  target_include_directories(test_motion PRIVATE include)
  ament_add_gtest(test_camera test/test_camera.cpp)
  target_link_libraries(test_camera follow_planning)
  ament_add_gtest(test_planning test/test_planning.cpp)
  target_link_libraries(test_planning follow_planning)
  target_compile_definitions(test_planning PRIVATE
    CITY_MAP_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../follow_sim/config/city_map.yaml")
endif()

ament_package()
