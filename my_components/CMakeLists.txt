cmake_minimum_required(VERSION 3.8)
project(my_components)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
#   add_compile_options(-Wall -Wextra -Wpedantic  -Wno-unused-variable -Wno-unused-but-set-variable)
  add_compile_options(-w)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(composition REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GoToLoading.srv"
)

# Link the custom service to the executables
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

include_directories(include)

# run-time composition --------------------
add_library(pre_approach_component SHARED src/pre_approach.cpp)
target_compile_definitions(pre_approach_component PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(pre_approach_component
  "rclcpp"
  "rclcpp_components"
  "geometry_msgs"
  "std_msgs"
  "sensor_msgs" 
  "nav_msgs" 
  "tf2" 
  "tf2_ros" 
  "tf2_geometry_msgs" )
target_link_libraries(pre_approach_component "${cpp_typesupport_target}")
rclcpp_components_register_nodes(pre_approach_component "my_components::PreApproach")
set(node_plugins "${node_plugins}my_components::PreApproach;$<TARGET_FILE:pre_approach>\n")

add_library(attach_client_component SHARED src/attach_client.cpp)
target_compile_definitions(attach_client_component PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(attach_client_component
  "rclcpp"
  "rclcpp_components"
  "geometry_msgs"
  "sensor_msgs"
  "std_msgs" )
target_link_libraries(attach_client_component "${cpp_typesupport_target}")
rclcpp_components_register_nodes(attach_client_component "my_components::AttachClient")
set(node_plugins "${node_plugins}my_components::AttachClient;$<TARGET_FILE:attach_client>\n")

# manual composition -------------------
# add_library(laser_scan_component SHARED src/laser_scan.cpp)
# target_compile_definitions(laser_scan_component PRIVATE "COMPOSITION_BUILDING_DLL")
# ament_target_dependencies(laser_scan_component
#   "rclcpp"
#   "rclcpp_components"
#   "sensor_msgs")
# target_link_libraries(laser_scan_component "${cpp_typesupport_target}")
# # rclcpp_components_register_nodes(laser_scan_component "my_components::LaserScan")

add_library(read_odom_component SHARED src/read_odom.cpp)
target_compile_definitions(read_odom_component PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(read_odom_component
  "rclcpp"
  "rclcpp_components"
  "nav_msgs"
  "tf2"
  "tf2_geometry_msgs")
target_link_libraries(read_odom_component "${cpp_typesupport_target}")
# rclcpp_components_register_nodes(read_odom_component "my_components::OdomSubscriber")

add_library(attach_server_component SHARED src/attach_server.cpp)
target_compile_definitions(attach_server_component PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(attach_server_component
  "rclcpp"
  "rclcpp_components"
  "geometry_msgs"
  "std_msgs"
  "sensor_msgs" 
  "nav_msgs" 
  "tf2" 
  "tf2_ros" 
  "tf2_geometry_msgs" )
target_link_libraries(attach_server_component "${cpp_typesupport_target}")
# rclcpp_components_register_nodes(attach_server_component "my_components::AttachServer")
set(node_plugins "${node_plugins}my_components::AttachServer;$<TARGET_FILE:attach_server>\n")

# manual composition ---------------------
add_executable(manual_composition src/manual_composition.cpp)
ament_target_dependencies(manual_composition
  "rclcpp"
  "sensor_msgs"
  "tf2_geometry_msgs")
target_link_libraries(manual_composition
  # laser_scan_component
  read_odom_component
  attach_server_component
  "${cpp_typesupport_target}")


install(TARGETS
  pre_approach_component
  # laser_scan_component
  read_odom_component
  attach_server_component
  attach_client_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS
  manual_composition
  DESTINATION lib/${PROJECT_NAME})

# Install launch files.
install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
