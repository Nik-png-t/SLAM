cmake_minimum_required(VERSION 3.0.2)
project(SLAM)
set(CMAKE_CXX_STANDARD_VERSION 17)

set(OpenCV_DIR /home/nikita/Документы/opencv/build)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

find_package(catkin REQUIRED COMPONENTS
    visualization_msgs
    sensor_msgs
    roscpp
    std_msgs
    pcl_ros
    cv_bridge
)

find_package(PythonLibs REQUIRED)

include_directories(
    include
    /home/nikita/Libraries/numpy/numpy/_core/include/numpy/
    lib
    ${PYTHON_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
)

add_library(slam STATIC src/slam.cpp)

add_executable(slam_node src/slam_node.cpp)

target_link_libraries(slam_node slam ${PYTHON_LIBRARIES}  ${OpenCV_LIBS} ${catkin_LIBRARIES})