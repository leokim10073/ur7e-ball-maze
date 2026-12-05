cmake_minimum_required(VERSION 3.8)
project(maze_perception_cpp)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d aruco)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# the perception algorithms, free of ROS so they can be tested on their own
add_library(maze_perception_cpp_core STATIC
  src/config.cpp
  src/ball_filter.cpp
  src/markers.cpp
  src/board_pose.cpp
  src/ball.cpp
)
target_compile_features(maze_perception_cpp_core PUBLIC cxx_std_17)
set_target_properties(maze_perception_cpp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(maze_perception_cpp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR})
target_link_libraries(maze_perception_cpp_core PUBLIC ${OpenCV_LIBS} yaml-cpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS maze_perception_cpp_core EXPORT export_maze_perception_cpp
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_maze_perception_cpp HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV yaml_cpp_vendor eigen3_cmake_module Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # the config the tests read is the Python package's, which stays the single copy
  set(defs
    MAZE_PERCEPTION_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../maze_perception/config/perception.yaml")
  ament_add_gtest(test_config test/test_config.cpp)
  target_link_libraries(test_config maze_perception_cpp_core)
  target_compile_definitions(test_config PRIVATE ${defs})

  # the Python modules' outputs (src/maze_perception/test/make_golden.py), compared against
  ament_add_gtest(test_board_pose test/test_board_pose.cpp)
  target_link_libraries(test_board_pose maze_perception_cpp_core)
  target_include_directories(test_board_pose PRIVATE test)
  target_compile_definitions(test_board_pose PRIVATE ${defs}
    MAZE_PERCEPTION_CPP_GOLDEN="${CMAKE_CURRENT_SOURCE_DIR}/test/data/golden")

  ament_add_gtest(test_ball_filter test/test_ball_filter.cpp)
  target_link_libraries(test_ball_filter maze_perception_cpp_core)
  target_include_directories(test_ball_filter PRIVATE test)
  target_compile_definitions(test_ball_filter PRIVATE ${defs}
    MAZE_PERCEPTION_CPP_GOLDEN="${CMAKE_CURRENT_SOURCE_DIR}/test/data/golden")

  ament_add_gtest(test_ball test/test_ball.cpp)
  target_link_libraries(test_ball maze_perception_cpp_core)
  target_include_directories(test_ball PRIVATE test)
  target_compile_definitions(test_ball PRIVATE ${defs}
    MAZE_PERCEPTION_CPP_GOLDEN="${CMAKE_CURRENT_SOURCE_DIR}/test/data/golden")
endif()

ament_package()
