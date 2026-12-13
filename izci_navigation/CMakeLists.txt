cmake_minimum_required(VERSION 3.8)
project(izci_navigation)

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
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(pluginlib REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(izci_msgs REQUIRED)

# C++17 Lifecycle + ComposableNode Emniyet Kalkanı
add_library(safety_monitor_component SHARED
  src/safety_monitor_node.cpp
)
target_include_directories(safety_monitor_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(safety_monitor_component
  rclcpp
  rclcpp_components
  rclcpp_lifecycle
  lifecycle_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
)
rclcpp_components_register_node(safety_monitor_component
  PLUGIN "izci_navigation::SafetyMonitorNode"
  EXECUTABLE safety_monitor_node
)

# C++17 nav2_core::GlobalPlanner Plugin (BFS / Dijkstra / A*)
add_library(izci_grid_search_planner_plugin SHARED
  src/grid_search_planner.cpp
)
target_include_directories(izci_grid_search_planner_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(izci_grid_search_planner_plugin
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  pluginlib
  tf2
  tf2_ros
)

# C++17 nav2_core::Controller Plugin (TacticalPurePursuitController)
add_library(izci_tactical_pure_pursuit_plugin SHARED
  src/tactical_pure_pursuit_controller.cpp
)
target_include_directories(izci_tactical_pure_pursuit_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(izci_tactical_pure_pursuit_plugin
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  visualization_msgs
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# C++17 BehaviorTree.CPP v4.5+ Özel Gözetleme ve Patinaj Düğümleri
add_library(izci_bt_mast_inspect_node SHARED
  src/bt_mast_inspect_node.cpp
)
target_compile_definitions(izci_bt_mast_inspect_node PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(izci_bt_mast_inspect_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(izci_bt_mast_inspect_node
  rclcpp
  behaviortree_cpp
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  izci_msgs
)

pluginlib_export_plugin_description_file(nav2_core planner_plugins.xml)
pluginlib_export_plugin_description_file(nav2_core controller_plugins.xml)

install(TARGETS
  safety_monitor_component
  izci_grid_search_planner_plugin
  izci_tactical_pure_pursuit_plugin
  izci_bt_mast_inspect_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# YAML konfigürasyon, launch ve Behavior Tree XML klasörlerini paket share dizinine kur
install(DIRECTORY config launch behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_monitor test/test_safety_monitor.cpp)
  target_link_libraries(test_safety_monitor safety_monitor_component)

  ament_add_gtest(test_grid_search_planner test/test_grid_search_planner.cpp)
  target_link_libraries(test_grid_search_planner izci_grid_search_planner_plugin)

  ament_add_gtest(test_tactical_pure_pursuit test/test_tactical_pure_pursuit.cpp)
  target_link_libraries(test_tactical_pure_pursuit izci_tactical_pure_pursuit_plugin)

  ament_add_gtest(test_bt_nodes test/test_bt_nodes.cpp)
  target_link_libraries(test_bt_nodes izci_bt_mast_inspect_node)
endif()

ament_package()
