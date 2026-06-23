cmake_minimum_required(VERSION 3.8)

project(graph_slam CXX)

# get dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ros_gz_bridge REQUIRED)

# 3rd party libs
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

set(CMAKE_CXX_STANDARD 17)

# ICP library
add_library(icp STATIC src/icp.cpp)
target_include_directories(icp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(icp PUBLIC Eigen3::Eigen yaml-cpp::yaml-cpp)

# nodes
add_executable(icp_scan_matcher_node nodes/icp_scan_matcher_node.cpp)
ament_target_dependencies(icp_scan_matcher_node rclcpp sensor_msgs ros_gz_bridge)
target_link_libraries(icp_scan_matcher_node icp)

# Install targets
install(TARGETS
    icp
    icp_scan_matcher_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install headers for other packages to use
install(DIRECTORY include/ DESTINATION include)

# optional test executable that links against the icp library
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/test.cpp)
    add_executable(testing src/test.cpp)
    target_link_libraries(testing PRIVATE icp)
    install(TARGETS testing RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

ament_package(
    CONFIG_EXTRAS
)
