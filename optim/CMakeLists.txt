# optim/ — step-7: Gauss-Newton / Levenberg-Marquardt by hand (curve_fit), and
# BAL bundle adjustment with Ceres (bal); their GoogleTest suites against
# Ceres; curve_fit_run and bal_solve print the acceptance numbers as JSON.
# Built by scripts/build_optim.sh into build/optim.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_optim CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(Ceres 2.2 REQUIRED)  # third_party/install (scripts/setup_third_party.sh ceres)
find_package(GTest REQUIRED)      # apt libgtest-dev (scripts/ros2-jazzy.apt)
# Ceres' own BAL residual, used by the tests as the other side's specification
set(CERES_EXAMPLES "" CACHE PATH "ceres-solver/examples of the pinned source")
if(NOT EXISTS "${CERES_EXAMPLES}/snavely_reprojection_error.h")
  message(FATAL_ERROR "snavely_reprojection_error.h not in CERES_EXAMPLES=${CERES_EXAMPLES}")
endif()

add_library(learn_slam_curve_fit src/curve_fit.cpp)
target_include_directories(learn_slam_curve_fit PUBLIC include)
target_link_libraries(learn_slam_curve_fit PUBLIC Eigen3::Eigen)
target_compile_options(learn_slam_curve_fit PRIVATE -Wall -Wextra -Werror)

add_library(learn_slam_bal src/bal.cpp)
target_include_directories(learn_slam_bal PUBLIC include)
target_link_libraries(learn_slam_bal PUBLIC Eigen3::Eigen Ceres::ceres)
target_compile_options(learn_slam_bal PRIVATE -Wall -Wextra -Werror)

# step-6's SO(3) (tested against Sophus) as the reference for the rotation
# derivative; compiled here rather than through lie/, which needs Sophus
add_library(learn_slam_lie_ref STATIC ../lie/src/lie.cpp)
target_include_directories(learn_slam_lie_ref PUBLIC ../lie/include)
target_link_libraries(learn_slam_lie_ref PUBLIC Eigen3::Eigen)

add_executable(optim_tests tests/test_curve_fit.cpp tests/test_bal.cpp)
target_include_directories(optim_tests PRIVATE "${CERES_EXAMPLES}")
target_link_libraries(optim_tests PRIVATE learn_slam_curve_fit learn_slam_bal learn_slam_lie_ref Ceres::ceres
                      GTest::gtest_main)

add_executable(curve_fit_run tools/curve_fit_run.cpp)
target_link_libraries(curve_fit_run PRIVATE learn_slam_curve_fit Ceres::ceres)

add_executable(bal_solve tools/bal_solve.cpp)
target_link_libraries(bal_solve PRIVATE learn_slam_bal)
