cmake_minimum_required(VERSION 3.0.0)
set(CMAKE_BUILD_TYPE "")

project(yolov5 VERSION 0.1.0)

set(OpenCV_DIR "/usr/local/opencv/opencv4.5.3/lib/cmake/opencv4")  # 请替换为 OpenCV 4.5.3 的实际安装路径

find_package(OpenCV 4.5.3 REQUIRED)

add_executable(main yolov5.cpp)

include_directories(${OpenCV_INCLUDE_DIRS})
target_link_libraries(main ${OpenCV_LIBS} ${CMAKE_THREAD_LIBS_INIT})
