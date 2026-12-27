# graph/ — step-8: a 2D pose graph in GTSAM with and without a loop edge
# (pose_graph), marginalisation by Schur complement by hand (schur), their
# GoogleTest suites, and pose_graph_run / schur_check (JSON).
# Built by scripts/build_graph.sh into build/graph.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_graph CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTSAM 4.3 REQUIRED)  # third_party/install (scripts/setup_third_party.sh gtsam)
find_package(GTest REQUIRED)      # apt libgtest-dev (scripts/ros2-jazzy.apt)

add_library(learn_slam_schur src/schur.cpp)
target_include_directories(learn_slam_schur PUBLIC include)
target_link_libraries(learn_slam_schur PUBLIC Eigen3::Eigen)
target_compile_options(learn_slam_schur PRIVATE -Wall -Wextra -Werror)

add_library(learn_slam_pose_graph src/pose_graph.cpp)
target_include_directories(learn_slam_pose_graph PUBLIC include)
target_link_libraries(learn_slam_pose_graph PUBLIC gtsam Eigen3::Eigen)
target_compile_options(learn_slam_pose_graph PRIVATE -Wall -Wextra -Werror)

add_executable(graph_tests tests/test_pose_graph.cpp tests/test_schur.cpp)
target_link_libraries(graph_tests PRIVATE learn_slam_pose_graph learn_slam_schur gtsam GTest::gtest_main)

add_executable(pose_graph_run tools/pose_graph_run.cpp)
target_link_libraries(pose_graph_run PRIVATE learn_slam_pose_graph)

add_executable(schur_check tools/schur_check.cpp)
target_link_libraries(schur_check PRIVATE learn_slam_schur gtsam)
