cmake_minimum_required(VERSION 3.8)
project(follow_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(follow_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(XWIN REQUIRED x11 xft)

# Key window: real key press/release from X11 (a terminal only sends auto-repeat).
add_executable(key_flight src/key_flight.cpp)
target_include_directories(key_flight PRIVATE include ${XWIN_INCLUDE_DIRS})
target_link_libraries(key_flight ${XWIN_LIBRARIES})
ament_target_dependencies(key_flight rclcpp geometry_msgs std_srvs follow_msgs)

install(TARGETS key_flight DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_keymap test/test_keymap.cpp)
  target_include_directories(test_keymap PRIVATE include)
endif()

ament_package()
