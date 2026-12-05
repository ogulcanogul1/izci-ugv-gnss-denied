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

# Yeniden kullanılabilir ve GTest ile doğrudan test edilebilir kinematik + odometri kütüphanesi
add_library(differential_controller_lib src/differential_controller.cpp)
ament_target_dependencies(differential_controller_lib
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  rcl_interfaces
)
target_link_libraries(differential_controller_lib Eigen3::Eigen)

add_executable(differential_controller_node src/differential_controller_main.cpp)
target_link_libraries(differential_controller_node differential_controller_lib)

# Arazi kayması ve kalibrasyon sapması simülatörü kütüphanesi + çalıştırılabilir düğümü
add_library(noisy_odometry_lib src/noisy_odometry_node.cpp)
ament_target_dependencies(noisy_odometry_lib
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(noisy_odometry_node src/noisy_odometry_main.cpp)
target_link_libraries(noisy_odometry_node noisy_odometry_lib)

install(TARGETS
  system_heartbeat_node
  wheel_odometry_node
  differential_controller_node
  noisy_odometry_node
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
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_differential_controller test/test_differential_controller.cpp)
  target_link_libraries(test_differential_controller differential_controller_lib)
  ament_target_dependencies(test_differential_controller
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
  )

  ament_add_gtest(test_noisy_odometry test/test_noisy_odometry.cpp)
  target_link_libraries(test_noisy_odometry noisy_odometry_lib)
  ament_target_dependencies(test_noisy_odometry
    rclcpp
    geometry_msgs
    sensor_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
  )
endif()

ament_package()
