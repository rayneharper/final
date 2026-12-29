cmake_minimum_required(VERSION 3.8)
project(explore_ros)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(explore_core REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(e3_replay_rviz src/e3_replay_rviz.cpp)
target_link_libraries(e3_replay_rviz explore_core::explore_core Eigen3::Eigen)
ament_target_dependencies(e3_replay_rviz rclcpp geometry_msgs nav_msgs visualization_msgs std_msgs)
install(TARGETS e3_replay_rviz DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
