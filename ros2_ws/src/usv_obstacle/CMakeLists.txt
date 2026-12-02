cmake_minimum_required(VERSION 3.8)
project(usv_obstacle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(usv_msgs REQUIRED)

add_executable(obstacle_avoidance_node
  src/obstacle_avoidance.cpp
)

target_include_directories(obstacle_avoidance_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(obstacle_avoidance_node
  rclcpp sensor_msgs geometry_msgs nav_msgs usv_msgs
)

install(TARGETS obstacle_avoidance_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

foreach(_dir launch)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    install(DIRECTORY ${_dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
