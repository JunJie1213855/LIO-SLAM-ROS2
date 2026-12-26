cmake_minimum_required(VERSION 3.8)
project(freedom)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
    include
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)
link_directories(${PCL_LIBRARY_DIRS})

add_library( freedom_core STATIC
  src/freedom.cpp
  src/map.cpp
  src/scanmap.cpp
  src/mrmap.cpp
  src/raycast.cpp
  src/depth_image.cpp
)
target_include_directories( freedom_core PUBLIC
    include
    ${Eigen3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies( freedom_core
    rclcpp
    geometry_msgs
    pcl_conversions
)
target_link_libraries( freedom_core
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
)

add_executable( freedom_node
  src/node.cpp
  src/freenode.cpp
  src/visualization.cpp
)
ament_target_dependencies( freedom_node
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    visualization_msgs
    tf2
    tf2_ros
    pcl_conversions
    cv_bridge
)
target_link_libraries( freedom_node
    freedom_core
)

add_executable( ground_truth_generate
  src/evaluate_tools/ground_truth_generate.cpp
)
ament_target_dependencies( ground_truth_generate
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    tf2
    tf2_ros
    pcl_conversions
)
target_link_libraries( ground_truth_generate
    ${PCL_LIBRARIES}
)

add_executable( static_map_evaluate
  src/evaluate_tools/static_map_evaluate.cpp
)
ament_target_dependencies( static_map_evaluate
    rclcpp
    geometry_msgs
)
target_link_libraries( static_map_evaluate
    ${PCL_LIBRARIES}
)

add_executable( freedom_offline
  src/apps/freedom_offline.cpp
)
ament_target_dependencies( freedom_offline
    rclcpp
    ament_index_cpp
    geometry_msgs
    pcl_conversions
)
target_link_libraries( freedom_offline
    freedom_core
    yaml-cpp
)

install(TARGETS
    freedom_node
    ground_truth_generate
    static_map_evaluate
    freedom_offline
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
    launch
    config
    generated_pcd
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
