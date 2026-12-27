# imu/ — step-10: IMU strapdown integration and preintegration by hand
# (both of GTSAM's rotation schemes), the GoogleTest suite against GTSAM, and
# imu_integrate_run / preint_run (JSON). Built by scripts/build_imu.sh into build/imu.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_imu CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTSAM 4.3 REQUIRED)  # third_party/install (scripts/setup_third_party.sh gtsam)
find_package(GTest REQUIRED)      # apt libgtest-dev (scripts/ros2-jazzy.apt)

# SO(3) Exp / Log / Jr^-1 come from step-6's lie/ (compiled in, no GTSAM in the library)
add_library(learn_slam_imu src/imu.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../lie/src/lie.cpp)
target_include_directories(learn_slam_imu PUBLIC include ${CMAKE_CURRENT_SOURCE_DIR}/../lie/include)
target_link_libraries(learn_slam_imu PUBLIC Eigen3::Eigen)
target_compile_options(learn_slam_imu PRIVATE -Wall -Wextra -Werror)

add_executable(imu_tests tests/test_imu.cpp)
target_link_libraries(imu_tests PRIVATE learn_slam_imu gtsam GTest::gtest_main)

foreach(t imu_integrate_run preint_run)
  add_executable(${t} tools/${t}.cpp)
  target_link_libraries(${t} PRIVATE learn_slam_imu gtsam)
endforeach()
