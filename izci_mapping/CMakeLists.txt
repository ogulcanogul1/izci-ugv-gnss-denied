cmake_minimum_required(VERSION 3.8)
project(izci_mapping)

# Sıkı derleyici uyarıları ile erken hata yakalama
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Modern C++17 standardı zorunluluğu
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Paket bağımlılıkları
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# C++17 ComposableNode Log-Odds Occupancy Grid Mapper
add_library(occupancy_grid_mapper_component SHARED
  src/occupancy_grid_mapper.cpp
)
target_include_directories(occupancy_grid_mapper_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(occupancy_grid_mapper_component
  rclcpp
  rclcpp_components
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)
rclcpp_components_register_node(occupancy_grid_mapper_component
  PLUGIN "izci_mapping::OccupancyGridMapperNode"
  EXECUTABLE occupancy_grid_mapper_node
)

install(TARGETS occupancy_grid_mapper_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# YAML konfigürasyon, launch ve harita klasörlerini paket share dizinine kur
install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_occupancy_mapper test/test_occupancy_mapper.cpp)
  target_link_libraries(test_occupancy_mapper occupancy_grid_mapper_component)
endif()

ament_package()
