cmake_minimum_required(VERSION 3.16)
project(terrain_slam_ros)
find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/terrain_scan_node DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/terrain.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(terrain_projection
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_terrain.py
    TIMEOUT 30 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()
ament_package()
