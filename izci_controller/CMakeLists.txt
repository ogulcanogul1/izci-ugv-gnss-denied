cmake_minimum_required(VERSION 3.8)
project(izci_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_executable(system_heartbeat_node src/system_heartbeat_node.cpp)
ament_target_dependencies(system_heartbeat_node rclcpp std_msgs)

add_executable(wheel_odometry_node src/wheel_odometry_node.cpp) 
ament_target_dependencies(wheel_odometry_node                                                                                         
      rclcpp                                                                                                                              
      sensor_msgs                                                                                                                         
      nav_msgs                                                                                                                            
      tf2                                                                                                                                 
      tf2_geometry_msgs                                                                                                                   
)

add_executable(differential_controller_node src/differential_controller.cpp)
ament_target_dependencies(differential_controller_node
  rclcpp
  std_msgs
  geometry_msgs
  rcl_interfaces
)
target_link_libraries(differential_controller_node Eigen3::Eigen)

install(TARGETS
  system_heartbeat_node
  wheel_odometry_node
  differential_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

# config/ (YAML) ve launch/ dosyalarını paket share dizinine kur
install(DIRECTORY config launch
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
