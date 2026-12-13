cmake_minimum_required(VERSION 3.8)
project(izci_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

# 1B Bayes / Kalman Yaw Hızı Filtresi kütüphanesi ve çalıştırılabilir düğümü
add_library(kalman_yaw_filter_lib src/kalman_yaw_filter.cpp)
ament_target_dependencies(kalman_yaw_filter_lib
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
)

add_executable(kalman_yaw_filter_node src/kalman_yaw_filter_main.cpp)
target_link_libraries(kalman_yaw_filter_node kalman_yaw_filter_lib)

# IMU frame & kovaryans standartlaştırıcı düğüm (/imu/out -> /imu/ekf)
add_executable(imu_republisher_node src/imu_republisher.cpp)
ament_target_dependencies(imu_republisher_node
  rclcpp
  sensor_msgs
)

# REP-105 SE(2) çözücüsü ve alpha1..alpha4 odometri hareket modeli örnekleyicisi
add_library(motion_model_sampler_lib src/motion_model_sampler.cpp)
ament_target_dependencies(motion_model_sampler_lib
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
)

add_executable(motion_model_sampler_node src/motion_model_sampler_main.cpp)
target_link_libraries(motion_model_sampler_node motion_model_sampler_lib)

install(TARGETS
  kalman_yaw_filter_node
  imu_republisher_node
  motion_model_sampler_node
  DESTINATION lib/${PROJECT_NAME}
)

# EKF YAML konfigürasyonu ve launch dosyalarını paket share dizinine kur
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_kalman_yaw_filter test/test_kalman_yaw_filter.cpp)
  target_link_libraries(test_kalman_yaw_filter kalman_yaw_filter_lib)
  ament_target_dependencies(test_kalman_yaw_filter
    rclcpp
    std_msgs
    sensor_msgs
    nav_msgs
  )

  ament_add_gtest(test_motion_model test/test_motion_model.cpp)
  target_link_libraries(test_motion_model motion_model_sampler_lib)
endif()

ament_package()
