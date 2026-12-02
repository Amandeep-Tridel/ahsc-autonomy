cmake_minimum_required(VERSION 3.8)
project(usv_sensors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(usv_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(sensor_sim_node
  src/sensor_sim_node.cpp
  src/sensor_simulators.cpp
)

target_include_directories(sensor_sim_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(sensor_sim_node
  rclcpp sensor_msgs geometry_msgs nav_msgs usv_msgs tf2_ros tf2 visualization_msgs
)

install(TARGETS sensor_sim_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

foreach(_dir launch config)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    install(DIRECTORY ${_dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
