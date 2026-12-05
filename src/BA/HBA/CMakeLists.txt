cmake_minimum_required(VERSION 3.16)
project(hba LANGUAGES C CXX)

# Use dependency-provided Boost configs with newer CMake, while retaining
# compatibility with the CMake shipped on Ubuntu 22.04.
foreach(policy CMP0144 CMP0167)
  if(POLICY ${policy})
    cmake_policy(SET ${policy} NEW)
    # PCL resets its own policy version to 3.10; provide defaults for that scope.
    set(CMAKE_POLICY_DEFAULT_${policy} NEW)
  endif()
endforeach()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search)
find_package(Eigen3 REQUIRED)
# GTSAM's legacy include variable is cached independently of GTSAM_DIR.
# Clear it when reconfiguring so switching installations cannot retain headers
# from the previous installation. Use the imported target for actual includes.
unset(GTSAM_INCLUDE_DIR CACHE)
find_package(GTSAM REQUIRED CONFIG)
find_package(Threads REQUIRED)

option(HBA_ENABLE_RVIZ "Publish BA residual and plane debug data" OFF)
add_executable(hba source/hba.cpp)
add_executable(visualize_map source/visualize.cpp)
add_executable(calculate_MME source/calculate_MME.cpp)
foreach(target hba visualize_map calculate_MME)
  target_include_directories(${target} PRIVATE include ../common ${PCL_INCLUDE_DIRS})
  target_link_libraries(${target} Eigen3::Eigen ${PCL_LIBRARIES} Threads::Threads)
  ament_target_dependencies(${target} rclcpp sensor_msgs geometry_msgs visualization_msgs pcl_conversions)
  if(HBA_ENABLE_RVIZ)
    target_compile_definitions(${target} PRIVATE ENABLE_RVIZ)
  endif()
endforeach()
target_link_libraries(hba gtsam)
install(TARGETS hba visualize_map calculate_MME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz_cfg DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
