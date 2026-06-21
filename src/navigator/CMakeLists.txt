cmake_minimum_required(VERSION 3.8)
project(navigator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

#utils library creation
# add_library(navigator SHARED
#   src/utils/wetnjoy.cpp
#   # add future utils here
# )

# target_include_directories(navigator PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   $<INSTALL_INTERFACE:include>
# )

# ament_target_dependencies(navigator
#   rclcpp
#   sensor_msgs
#   geometry_msgs
# )

#teleop node
# add_executable(joy_teleop_node nodes/joy_teleop_node.cpp)
# target_link_libraries(joy_teleop_node navigator)
# ament_target_dependencies(joy_teleop_node rclcpp sensor_msgs)

#INSTALL
# install(TARGETS navigator joy_teleop_node
#   EXPORT navigator
#   ARCHIVE DESTINATION lib
#   LIBRARY DESTINATION lib
#   RUNTIME DESTINATION lib/${PROJECT_NAME}
# )

# install(DIRECTORY include/
#   DESTINATION include
# )

# ament_export_targets(navigator HAS_LIBRARY_TARGET)
# ament_export_dependencies(rclcpp sensor_msgs geometry_msgs)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

#Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
