cmake_minimum_required(VERSION 3.8)
project(explore_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(explore_core SHARED
  src/grid_map.cpp
  src/random_state.cpp
  src/astar.cpp
  src/path_utils.cpp
  src/map_generator.cpp
  src/known_map.cpp
  src/simulator.cpp
  src/frontier.cpp
  src/goal_selector.cpp
  src/plant.cpp
  src/minco_s3.cpp
  src/sdf.cpp
  src/minco_cost.cpp
  src/optimizer.cpp
  src/traj_check.cpp
  src/mpc.cpp
  src/explore_loop.cpp
)
target_include_directories(explore_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(explore_core PUBLIC Eigen3::Eigen)

install(TARGETS explore_core
  EXPORT export_explore_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_explore_core HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_cmake)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
