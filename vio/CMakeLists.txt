# vio/ — step-15: OpenVINS (third_party/opt/openvins, built by
# scripts/setup_third_party.sh openvins, GPLv3) on EuRoC from disk, without
# ROS. learn_slam_vio (reading EuRoC, when a frame may be fed, pose
# conversion) and its GoogleTest suite; openvins_euroc, the runner, links
# OpenVINS, so the GPLv3 applies to that binary. Built by scripts/build_vio.sh.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_vio CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED)
find_package(GTest REQUIRED)
find_package(Ceres 2.2 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem thread date_time)
set(OPENVINS ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/opt/openvins CACHE PATH "OpenVINS install prefix")
find_library(OV_MSCKF ov_msckf_lib PATHS ${OPENVINS}/lib NO_DEFAULT_PATH REQUIRED)
add_library(openvins SHARED IMPORTED)
set_target_properties(openvins PROPERTIES IMPORTED_LOCATION ${OV_MSCKF})
target_include_directories(openvins SYSTEM INTERFACE ${OPENVINS}/include/open_vins)  # its warnings are not ours
target_link_libraries(openvins INTERFACE Eigen3::Eigen ${OpenCV_LIBS} Ceres::ceres Boost::system Boost::filesystem Boost::thread Boost::date_time)
target_compile_definitions(openvins INTERFACE ROS_AVAILABLE=0)

add_library(learn_slam_vio src/vio_euroc.cpp)
target_include_directories(learn_slam_vio PUBLIC include)
target_link_libraries(learn_slam_vio PUBLIC Eigen3::Eigen)
target_compile_options(learn_slam_vio PRIVATE -Wall -Wextra -Werror)

add_executable(vio_tests tests/test_vio.cpp)
target_link_libraries(vio_tests PRIVATE learn_slam_vio openvins GTest::gtest_main)

add_executable(openvins_euroc tools/openvins_euroc.cpp)
target_link_libraries(openvins_euroc PRIVATE learn_slam_vio openvins)
target_include_directories(openvins_euroc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../vo/tools)
set_target_properties(openvins_euroc PROPERTIES BUILD_RPATH ${OPENVINS}/lib)
set_target_properties(vio_tests PROPERTIES BUILD_RPATH ${OPENVINS}/lib)
