cmake_minimum_required(VERSION 3.8)
project(benchmark_publisher)

# ROS2 (ament_cmake) migration of VINS-Mono benchmark_publisher
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-O3 -Wall -DEIGEN_DONT_PARALLELIZE)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(src ${EIGEN3_INCLUDE_DIRS})

add_executable(benchmark_publisher
    src/benchmark_publisher_node.cpp
    )

ament_target_dependencies(benchmark_publisher
    rclcpp
    nav_msgs
    geometry_msgs
    )

install(TARGETS benchmark_publisher
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

ament_package()
