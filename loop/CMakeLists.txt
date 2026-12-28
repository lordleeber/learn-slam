# loop/ — step-14: bag-of-words loop closing (DBoW2 with ORB-SLAM's ORBvoc.txt),
# a GTSAM Pose3 pose graph and relocalisation in a saved map, on top of vo/;
# its GoogleTest suite on rendered synthetic scenes; loop_run (one sequence:
# VO, loops, corrected trajectory, the map) and reloc_run (a sequence against
# a saved map). Built by scripts/build_loop.sh into build/loop.
# DBoW2 and DUtils are compiled from ORB-SLAM3's copy (third_party/src/orbslam3/
# Thirdparty/DBoW2, BSD), the vocabulary is read from its Vocabulary/ORBvoc.txt.
cmake_minimum_required(VERSION 3.22)
project(learn_slam_loop CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d video)
find_package(GTest REQUIRED)
find_package(Ceres 2.2 REQUIRED)
find_package(GTSAM 4.3 REQUIRED)

set(ORB3 ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/src/orbslam3)
set(VOCAB ${ORB3}/Vocabulary/ORBvoc.txt)
set(D ${ORB3}/Thirdparty/DBoW2)
add_library(dbow2_orbslam3 STATIC ${D}/DBoW2/BowVector.cpp ${D}/DBoW2/FORB.cpp ${D}/DBoW2/FeatureVector.cpp
            ${D}/DBoW2/ScoringObject.cpp ${D}/DUtils/Random.cpp ${D}/DUtils/Timestamp.cpp)
target_include_directories(dbow2_orbslam3 SYSTEM PUBLIC ${D} ${OpenCV_INCLUDE_DIRS})  # its warnings are not ours
target_link_libraries(dbow2_orbslam3 PUBLIC ${OpenCV_LIBS})
target_compile_options(dbow2_orbslam3 PRIVATE -w)
set_target_properties(dbow2_orbslam3 PROPERTIES POSITION_INDEPENDENT_CODE ON)

# vo/ (step-11, 13) compiled in, as vo/ compiles vision/
set(VO ${CMAKE_CURRENT_SOURCE_DIR}/../vo)
set(VISION ${CMAKE_CURRENT_SOURCE_DIR}/../vision)
add_library(learn_slam_vo_for_loop STATIC ${VO}/src/vo.cpp ${VO}/src/ba.cpp ${VISION}/src/camera.cpp ${VISION}/src/euroc.cpp)
target_include_directories(learn_slam_vo_for_loop PUBLIC ${VO}/include ${VISION}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(learn_slam_vo_for_loop PUBLIC Eigen3::Eigen ${OpenCV_LIBS} Ceres::ceres)

add_library(learn_slam_loop src/loop.cpp)
target_include_directories(learn_slam_loop PUBLIC include)
target_link_libraries(learn_slam_loop PUBLIC learn_slam_vo_for_loop dbow2_orbslam3 gtsam)
target_compile_options(learn_slam_loop PRIVATE -Wall -Wextra -Werror)

add_executable(loop_tests tests/test_loop.cpp)
target_link_libraries(loop_tests PRIVATE learn_slam_loop GTest::gtest_main)
target_compile_definitions(loop_tests PRIVATE LOOP_VOCAB="${VOCAB}")

add_executable(loop_run tools/loop_run.cpp)
target_link_libraries(loop_run PRIVATE learn_slam_loop)
target_include_directories(loop_run PRIVATE ${VO}/tools)
add_executable(reloc_run tools/reloc_run.cpp)
target_link_libraries(reloc_run PRIVATE learn_slam_loop)
target_include_directories(reloc_run PRIVATE ${VO}/tools)
