cmake_minimum_required(VERSION 3.14)
project(SLAM VERSION 1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(slam
    src/main.cpp
    src/landmark.cpp
    src/robot.cpp
    src/ekf_slam.cpp
    src/map_builder.cpp
    src/utils.cpp
)
target_include_directories(slam PRIVATE src)

add_executable(test_slam tests/test_slam.cpp src/landmark.cpp src/robot.cpp src/ekf_slam.cpp src/map_builder.cpp src/utils.cpp)
target_include_directories(test_slam PRIVATE src)

add_executable(test_robot tests/test_robot.cpp src/robot.cpp src/utils.cpp)
target_include_directories(test_robot PRIVATE src)
