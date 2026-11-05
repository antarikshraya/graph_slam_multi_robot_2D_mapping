cmake_minimum_required(VERSION 3.8)

project(graph_slam CXX)

# get dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)

# 3rd party libs
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

set(CMAKE_CXX_STANDARD 17)

# compile commands for intellisense
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# kernels library
add_library(kernels STATIC src/kernel.cpp)
target_include_directories(kernels PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(kernels PUBLIC Eigen3::Eigen)

# ICP library
add_library(icp STATIC src/icp.cpp)
target_include_directories(icp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(icp PUBLIC Eigen3::Eigen kernels yaml-cpp::yaml-cpp ${nav_msgs_TARGETS} ${rclcpp_TARGETS})
# ament_target_dependencies(icp rclcpp)

# utils library
add_library(utils STATIC src/utils.cpp)
target_include_directories(utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(utils PUBLIC Eigen3::Eigen icp)

# Motion Model library
add_library(motion_model STATIC src/motion_model.cpp)
target_include_directories(motion_model PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(motion_model PUBLIC Eigen3::Eigen yaml-cpp::yaml-cpp ${nav_msgs_TARGETS} ${rclcpp_TARGETS})

# Graph SLAM library
add_library(graph_slam STATIC src/graph_slam.cpp src/map.cpp)
target_include_directories(graph_slam PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(graph_slam PUBLIC Eigen3::Eigen yaml-cpp::yaml-cpp ${nav_msgs_TARGETS} ${rclcpp_TARGETS})

# nodes
add_executable(icp_scan_matcher_node nodes/icp_scan_matcher_node.cpp)
ament_target_dependencies(icp_scan_matcher_node rclcpp sensor_msgs ros_gz_bridge)
target_link_libraries(icp_scan_matcher_node icp motion_model graph_slam utils ${tf2_ros_TARGETS}
    ${tf2_eigen_TARGETS}
    ${nav_msgs_TARGETS}
    ${geometry_msgs_TARGETS})


# test for icp
add_executable(icp_test)
target_sources(icp_test PRIVATE src/icp_test.cpp)
target_compile_features(icp_test PRIVATE cxx_std_17)
target_link_libraries(icp_test PRIVATE icp utils)

# icp experiment 1
add_executable(e1)
target_sources(e1 PRIVATE experiments/icp_e1.cpp)
target_compile_features(e1 PRIVATE cxx_std_17)
target_link_libraries(e1 PRIVATE icp utils)

# icp experiment 2
add_executable(e2)
target_sources(e2 PRIVATE experiments/icp_e2.cpp)
target_compile_features(e2 PRIVATE cxx_std_17)
target_link_libraries(e2 PRIVATE icp utils)

# icp experiment 3
add_executable(e3)
target_sources(e3 PRIVATE experiments/icp_e3.cpp)
target_compile_features(e3 PRIVATE cxx_std_17)
target_link_libraries(e3 PRIVATE icp utils)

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
