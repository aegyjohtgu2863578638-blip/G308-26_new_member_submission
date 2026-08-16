cmake_minimum_required(VERSION 3.8)
project(feature_tracker)

# ROS2 (ament_cmake) migration of VINS-Mono feature_tracker
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-O3 -Wall)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem program_options system)
find_package(camera_model REQUIRED)

include_directories(src)

add_executable(feature_tracker
    src/feature_tracker_node.cpp
    src/parameters.cpp
    src/feature_tracker.cpp
    )

ament_target_dependencies(feature_tracker
    rclcpp
    std_msgs
    sensor_msgs
    cv_bridge
    )

target_link_libraries(feature_tracker
    ${OpenCV_LIBS}
    Eigen3::Eigen
    camera_model::camera_model
    )

install(TARGETS feature_tracker
  DESTINATION lib/${PROJECT_NAME})

ament_package()
