# vo/ — step-11: a stereo visual odometry front end (ORB or KLT tracking,
# PnP, keyframes) on rectified EuRoC images; its GoogleTest suite on rendered
# synthetic scenes; vo_run (one sequence -> TUM trajectory + JSON summary).
# Built by scripts/build_vo.sh into build/vo. The camera model and the EuRoC
# readers are step-9's vision/ (camera.cpp, euroc.cpp compiled in).
cmake_minimum_required(VERSION 3.22)
project(learn_slam_vo CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d video)  # apt libopencv-dev
find_package(GTest REQUIRED)
find_package(Ceres 2.2 REQUIRED)  # step-13: local BA; third_party/install (scripts/setup_third_party.sh ceres)

set(VISION ${CMAKE_CURRENT_SOURCE_DIR}/../vision)
add_library(learn_slam_vo src/vo.cpp src/mono.cpp src/ba.cpp ${VISION}/src/camera.cpp ${VISION}/src/euroc.cpp)
target_include_directories(learn_slam_vo PUBLIC include ${VISION}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(learn_slam_vo PUBLIC Eigen3::Eigen ${OpenCV_LIBS} Ceres::ceres)
target_compile_options(learn_slam_vo PRIVATE -Wall -Wextra -Werror)

add_executable(vo_tests tests/test_vo.cpp tests/test_mono.cpp tests/test_ba.cpp)
target_link_libraries(vo_tests PRIVATE learn_slam_vo GTest::gtest_main)

add_executable(vo_run tools/vo_run.cpp)
target_link_libraries(vo_run PRIVATE learn_slam_vo)

add_executable(mono_run tools/mono_run.cpp)  # step-12
target_link_libraries(mono_run PRIVATE learn_slam_vo)
