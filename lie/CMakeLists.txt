# lie/ — step-6: SO(3)/SE(3) by hand (library), its GoogleTest suite against
# Sophus, lie_check (the acceptance numbers as JSON) and lie_naive (why the
# near-0 / near-pi branches exist; numbers for the chapter).
# Built by scripts/build_lie.sh into build/lie.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_lie CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# no -ffast-math: it would break the near-0 and near-pi branches
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(Sophus REQUIRED)       # third_party/install (scripts/setup_third_party.sh sophus)
find_package(GTest REQUIRED)        # apt libgtest-dev (scripts/ros2-jazzy.apt)

add_library(learn_slam_lie src/lie.cpp)
target_include_directories(learn_slam_lie PUBLIC include)
target_link_libraries(learn_slam_lie PUBLIC Eigen3::Eigen)
target_compile_options(learn_slam_lie PRIVATE -Wall -Wextra -Werror)

add_executable(lie_tests tests/test_lie.cpp)
target_include_directories(lie_tests PRIVATE tests)
target_link_libraries(lie_tests PRIVATE learn_slam_lie Sophus::Sophus GTest::gtest_main)

add_executable(lie_check tools/lie_check.cpp)
target_include_directories(lie_check PRIVATE tests)
target_link_libraries(lie_check PRIVATE learn_slam_lie Sophus::Sophus)

add_executable(lie_naive tools/lie_naive.cpp)
target_link_libraries(lie_naive PRIVATE learn_slam_lie)
