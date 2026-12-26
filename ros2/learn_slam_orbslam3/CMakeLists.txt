# learn_slam_orbslam3 — ROADMAP step-3. Built by scripts/build_ros2_pkgs.sh
# (plain CMake against the ROS 2 Jazzy archive, no colcon needed).
#   fake_slam_node   always: the node with a scripted engine, for the tests
#   orbslam3_node    with -DORBSLAM3_DIR=<third_party/src/orbslam3>: the node
#                    with ORB-SLAM3 v1.0 (GPLv3 applies to this binary)
cmake_minimum_required(VERSION 3.16)
project(learn_slam_orbslam3 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

set(ORBSLAM3_DIR "" CACHE PATH "ORB-SLAM3 source tree built by setup_third_party.sh (empty: fake node only)")

function(learn_slam_node name engine_src)
  add_executable(${name} src/node.cpp ${engine_src})
  target_include_directories(${name} PRIVATE include)
  target_link_libraries(${name} rclcpp::rclcpp ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
                        ${OpenCV_LIBS} Eigen3::Eigen)
endfunction()

learn_slam_node(fake_slam_node src/fake_engine.cpp)

if(ORBSLAM3_DIR)
  find_package(Pangolin REQUIRED)
  learn_slam_node(orbslam3_node src/orbslam3_engine.cpp)
  # Same flags as ORB-SLAM3's own CMakeLists (-O3 -march=native): Eigen's
  # alignment and vectorisation must match the library the objects are
  # passed to, or fixed-size Eigen members end up at different offsets.
  target_compile_options(orbslam3_node PRIVATE -O3 -march=native)
  target_compile_definitions(orbslam3_node PRIVATE COMPILEDWITHC11)
  target_include_directories(orbslam3_node PRIVATE
    ${ORBSLAM3_DIR} ${ORBSLAM3_DIR}/include ${ORBSLAM3_DIR}/include/CameraModels
    ${ORBSLAM3_DIR}/Thirdparty/Sophus ${Pangolin_INCLUDE_DIRS})
  target_link_libraries(orbslam3_node
    ${ORBSLAM3_DIR}/lib/libORB_SLAM3.so
    ${ORBSLAM3_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so
    ${ORBSLAM3_DIR}/Thirdparty/g2o/lib/libg2o.so
    ${Pangolin_LIBRARIES})
endif()

ament_package()
