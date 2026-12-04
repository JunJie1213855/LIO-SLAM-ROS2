cmake_minimum_required(VERSION 3.16)
project(elite)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/elite_node DESTINATION lib/${PROJECT_NAME})
install(FILES run_elite.py DESTINATION share/${PROJECT_NAME}/runtime)
install(DIRECTORY alignment dynamic_removal map_update utils
  DESTINATION share/${PROJECT_NAME}/runtime
  PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

ament_package()
