cmake_minimum_required(VERSION 3.8)
project(taobotics_imu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(serial_driver REQUIRED)
find_package(sensor_msgs REQUIRED)

# create ament index resource which references the libraries in the binary dir
set(node_plugins "")

# Create SHARED library
add_library(hfi_a9 SHARED src/hfi_a9.cpp) #add hfi_a9 as library
target_include_directories(hfi_a9
  PRIVATE
  include 
  ${rclcpp_INCLUDE_DIRS}
)

target_compile_definitions(hfi_a9 PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(
  hfi_a9
  rclcpp
  rclcpp_components
  serial_driver
  sensor_msgs
)

# Create components and executable from library using macros
rclcpp_components_register_node(
  hfi_a9
  PLUGIN "taobotics_imu::IMUNode"
  EXECUTABLE "hfi_a9_node"
)
set(node_plugins "${node_plugins}taobotics_imu::IMUNode;$<TARGET_FILE:hfi_a9>\n")

install(
  TARGETS
  hfi_a9
  hfi_a9_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

add_library(hfi_b9 SHARED src/hfi_b9.cpp)

target_include_directories(hfi_b9
  PRIVATE
  include
  ${rclcpp_INCLUDE_DIRS}
)

target_compile_definitions(hfi_b9 PRIVATE "COMPOSITION_BUILDING_DLL")

ament_target_dependencies(
  hfi_b9
  rclcpp
  rclcpp_components
  serial_driver
  sensor_msgs
)

rclcpp_components_register_node(
  hfi_b9
  PLUGIN "taobotics_imu::IMUNode"
  EXECUTABLE "hfi_b9_node"
)

install(
  TARGETS
  hfi_b9
  hfi_b9_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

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
