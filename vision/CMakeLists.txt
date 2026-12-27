# vision/ — step-9: camera model by hand (camera), EuRoC files (euroc),
# two-view pieces by hand (geometry), checkerboard calibration (calib) and
# two-view geometry on real and degenerate scenes (two_view) with OpenCV;
# their GoogleTest suite; calib_run, two_view_run, degeneracy_run (JSON).
# Built by scripts/build_vision.sh into build/vision.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_vision CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d)  # apt libopencv-dev
find_package(GTest REQUIRED)

add_library(learn_slam_vision src/camera.cpp src/euroc.cpp src/geometry.cpp src/calib.cpp src/two_view.cpp)
target_include_directories(learn_slam_vision PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(learn_slam_vision PUBLIC Eigen3::Eigen ${OpenCV_LIBS})
target_compile_options(learn_slam_vision PRIVATE -Wall -Wextra -Werror)

add_executable(vision_tests tests/test_camera.cpp tests/test_euroc.cpp tests/test_geometry.cpp tests/test_calib.cpp
                            tests/test_two_view.cpp)
target_link_libraries(vision_tests PRIVATE learn_slam_vision GTest::gtest_main)

foreach(t calib_run two_view_run degeneracy_run)
  add_executable(${t} tools/${t}.cpp)
  target_link_libraries(${t} PRIVATE learn_slam_vision)
endforeach()
