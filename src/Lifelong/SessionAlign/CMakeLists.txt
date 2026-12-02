cmake_minimum_required(VERSION 3.16)
project(session_align)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/session_align scripts/session_align_gui DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/view_ltmapper.py"
  DESTINATION lib/${PROJECT_NAME} RENAME session_align_viewer)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()
