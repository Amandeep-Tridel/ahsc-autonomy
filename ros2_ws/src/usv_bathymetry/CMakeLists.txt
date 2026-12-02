cmake_minimum_required(VERSION 3.8)
project(usv_bathymetry)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(usv_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)

set(CUDA_FOUND FALSE)

set(CPP_SOURCES
  src/bathymetry_processor.cpp
  src/grid_builder.cpp
)

add_library(usv_bathymetry_core ${CPP_SOURCES})
target_include_directories(usv_bathymetry_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(usv_bathymetry_core rclcpp sensor_msgs geometry_msgs nav_msgs usv_msgs pcl_conversions)
target_link_libraries(usv_bathymetry_core ${PCL_LIBRARIES})

add_executable(bathymetry_node src/bathymetry_node.cpp)
target_link_libraries(bathymetry_node usv_bathymetry_core)
ament_target_dependencies(bathymetry_node rclcpp sensor_msgs nav_msgs usv_msgs)

install(TARGETS usv_bathymetry_core bathymetry_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

foreach(_dir launch config)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    install(DIRECTORY ${_dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()
