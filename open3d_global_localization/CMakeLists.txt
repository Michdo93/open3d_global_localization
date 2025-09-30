cmake_minimum_required(VERSION 3.10)
project(open3d_global_localization)

# C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Open3D REQUIRED)
find_package(open3d_conversions REQUIRED)
find_package(open3d_registration REQUIRED)

add_executable(global_localization_node src/global_localization_node.cpp)
target_include_directories(global_localization_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(global_localization_node
  rclcpp nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_eigen
  open3d_conversions open3d_registration)
target_link_libraries(global_localization_node
  Eigen3::Eigen
  Open3D::Open3D)

install(TARGETS global_localization_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
