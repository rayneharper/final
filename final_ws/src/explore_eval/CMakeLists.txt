cmake_minimum_required(VERSION 3.8)
project(explore_eval)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(explore_core REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(e0_check src/e0_check.cpp)
target_link_libraries(e0_check explore_core::explore_core Eigen3::Eigen)
install(TARGETS e0_check DESTINATION lib/${PROJECT_NAME})

add_executable(e1_check src/e1_check.cpp)
target_link_libraries(e1_check explore_core::explore_core Eigen3::Eigen)
install(TARGETS e1_check DESTINATION lib/${PROJECT_NAME})

add_executable(e2_check src/e2_check.cpp)
target_link_libraries(e2_check explore_core::explore_core Eigen3::Eigen)
install(TARGETS e2_check DESTINATION lib/${PROJECT_NAME})

add_executable(e3_check src/e3_check.cpp)
target_link_libraries(e3_check explore_core::explore_core Eigen3::Eigen)
install(TARGETS e3_check DESTINATION lib/${PROJECT_NAME})

add_executable(e4_batch src/e4_batch.cpp)
target_link_libraries(e4_batch explore_core::explore_core Eigen3::Eigen)
install(TARGETS e4_batch DESTINATION lib/${PROJECT_NAME})

add_executable(e5_figs src/e5_figs.cpp)
target_link_libraries(e5_figs explore_core::explore_core Eigen3::Eigen)
install(TARGETS e5_figs DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
