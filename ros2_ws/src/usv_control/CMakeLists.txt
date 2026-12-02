cmake_minimum_required(VERSION 3.8)
project(usv_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(usv_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(thruster_controller
  src/thruster_controller.cpp
  src/thruster_controller_node.cpp
)

target_include_directories(thruster_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(thruster_controller
  rclcpp std_msgs geometry_msgs nav_msgs usv_msgs tf2 tf2_ros
)

add_executable(survey_controller
  src/survey_controller.cpp
)

ament_target_dependencies(survey_controller
  rclcpp geometry_msgs nav_msgs usv_msgs
)

install(TARGETS thruster_controller survey_controller
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

foreach(_dir launch config include)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    install(DIRECTORY ${_dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
