cmake_minimum_required(VERSION 3.16)
project(navmap_ros)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(octomap_ros REQUIRED)
find_package(mapconversion_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# OccMap2D conversion and LIO/RPGO input now share one ROS package.
add_library(map_conversion_class STATIC src/MapConverter.cpp)
target_include_directories(map_conversion_class PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(map_conversion_class PUBLIC Eigen3::Eigen)

add_executable(map_conversion_oct_node src/map_conversion_oct_node.cpp)
target_include_directories(map_conversion_oct_node PRIVATE ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(map_conversion_oct_node map_conversion_class ${OCTOMAP_LIBRARIES})
ament_target_dependencies(map_conversion_oct_node
  rclcpp std_msgs nav_msgs geometry_msgs mapconversion_msgs octomap_msgs octomap_ros)

add_executable(path_converter_node src/path_converter_node.cpp)
target_include_directories(path_converter_node PRIVATE include)
target_link_libraries(path_converter_node Eigen3::Eigen)
ament_target_dependencies(path_converter_node
  rclcpp std_msgs nav_msgs geometry_msgs mapconversion_msgs)

add_executable(navmap_octomap_node src/navmap_octomap_node.cpp)
target_include_directories(navmap_octomap_node PRIVATE ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(navmap_octomap_node Eigen3::Eigen ${OCTOMAP_LIBRARIES})
ament_target_dependencies(navmap_octomap_node rclcpp sensor_msgs nav_msgs geometry_msgs octomap_msgs)
install(TARGETS navmap_octomap_node map_conversion_oct_node path_converter_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(navmap_pipeline
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pipeline.py
    TIMEOUT 90 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()
ament_package()
