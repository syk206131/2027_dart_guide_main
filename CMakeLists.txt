cmake_minimum_required(VERSION 3.16.3)

project(dart_guide)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Debug)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})


add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/light_detect)
add_subdirectory(tasks/stereo)
add_subdirectory(tasks/dart)
add_subdirectory(calibration)


####################src###################
add_executable(standard src/main.cpp)


target_link_libraries(standard ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io light_detect stereo dart)

add_executable(standard_single src/src_main_single.cpp)
target_link_libraries(standard_single ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io light_detect)

# calib_capture: 轻量标定采集工具，直调海康 SDK，io 传递 MvCameraControl 依赖
add_executable(calib_capture tools/calib_capture.cpp)
target_link_libraries(calib_capture ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

# dual_view: 双视图测试（calib 标定视图 + detect 检测视图并排），支持单机/双机
add_executable(dual_view tools/dual_view.cpp)
target_link_libraries(dual_view ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io light_detect)
