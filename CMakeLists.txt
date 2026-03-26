cmake_minimum_required(VERSION 3.8)
project(vsa_teleoperation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

include_directories(include)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(pcl_conversions REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Sbus.msg"
  DEPENDENCIES std_msgs
 )

 rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
 ament_export_dependencies(rosidl_default_runtime)

 find_package(PCL REQUIRED)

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

add_executable(vsa_teleoperation_node src/vsa_teleoperation_node.cpp
                                      src/sbus_serial/sbus_serial_driver.cpp)

ament_export_targets()
ament_target_dependencies(vsa_teleoperation_node 
                          ${dependencies}
                          rclcpp
                          tf2
                          std_msgs
                          sensor_msgs
                          nav_msgs)
target_link_libraries(vsa_teleoperation_node "${cpp_typesupport_target}")

install(
  DIRECTORY include
  DESTINATION include
)

install(TARGETS
  vsa_teleoperation_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
