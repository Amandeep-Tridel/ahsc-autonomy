cmake_minimum_required(VERSION 3.8)
project(usv_bathymetry)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>")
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

include(CheckLanguage)
check_language(CUDA)

set(CPP_SOURCES
  src/bathymetry_processor.cpp
  src/grid_builder.cpp
)

if(CMAKE_CUDA_COMPILER)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR "${CMAKE_CUDA_ARCHITECTURES}" STREQUAL "")
    set(CMAKE_CUDA_ARCHITECTURES "75;80;86;89;90")
  endif()
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  list(APPEND CPP_SOURCES cuda/bathymetry_kernels.cu)
  message(STATUS "[usv_bathymetry] CUDA enabled (${CMAKE_CUDA_COMPILER})")
else()
  message(STATUS "[usv_bathymetry] CUDA compiler not found; building CPU-only backend")
endif()

add_library(usv_bathymetry_core ${CPP_SOURCES})
target_include_directories(usv_bathymetry_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(usv_bathymetry_core rclcpp sensor_msgs geometry_msgs nav_msgs usv_msgs pcl_conversions)
target_link_libraries(usv_bathymetry_core ${PCL_LIBRARIES})
if(CMAKE_CUDA_COMPILER)
  target_compile_definitions(usv_bathymetry_core PUBLIC WITH_CUDA)
  target_link_libraries(usv_bathymetry_core CUDA::cudart)
endif()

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
