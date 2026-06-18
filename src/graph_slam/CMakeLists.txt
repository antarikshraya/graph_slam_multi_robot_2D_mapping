cmake_minimum_required(VERSION 3.8)

project(graph_slam CXX)

# get dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

# ICP lib
add_library(icp STATIC)
target_sources(icp
    PRIVATE
        src/icp.cpp
)
target_include_directories(icp
    PUBLIC
        include
)
target_link_libraries(icp
    PUBLIC
        Eigen3::Eigen
)

# test executable
add_executable(testing
    src/test.cpp
)
target_link_libraries(testing icp)

install(TARGETS testing
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()