cmake_minimum_required(VERSION 3.18)
project(rpgo VERSION 0.1.0 LANGUAGES C CXX)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration features search)
find_package(GTSAM REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED)
option(RPGO_WITH_TEASERPP "Build optional FPFH/TEASER++ loop coarse registration" OFF)
if(RPGO_WITH_TEASERPP)
  find_package(teaserpp REQUIRED CONFIG HINTS "${CMAKE_CURRENT_SOURCE_DIR}/../../install/teaserpp")
endif()

get_filename_component(RPGO_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(RPGO_SHARED_THIRD_PARTY_DIR "${RPGO_SOURCE_ROOT}/../../thirdparty" ABSOLUTE)
get_filename_component(RPGO_LEGACY_THIRD_PARTY_DIR "${RPGO_SOURCE_ROOT}/../Location/SuperLIO/third_party" ABSOLUTE)

# Upgrade the old defaults in existing build trees and retain custom paths.
get_filename_component(RPGO_CACHED_THIRD_PARTY_DIR "${RPGO_THIRD_PARTY_DIR}" ABSOLUTE)
if(RPGO_CACHED_THIRD_PARTY_DIR STREQUAL RPGO_LEGACY_THIRD_PARTY_DIR)
  set(RPGO_THIRD_PARTY_DIR "${RPGO_SHARED_THIRD_PARTY_DIR}" CACHE PATH "Third-party source root" FORCE)
endif()
set(RPGO_THIRD_PARTY_DIR "${RPGO_SHARED_THIRD_PARTY_DIR}" CACHE PATH "Third-party source root")

get_filename_component(RPGO_CACHED_FAST_GICP_DIR "${RPGO_FAST_GICP_DIR}" ABSOLUTE)
if(RPGO_CACHED_FAST_GICP_DIR STREQUAL "${RPGO_LEGACY_THIRD_PARTY_DIR}/fast_gicp")
  set(RPGO_FAST_GICP_DIR "${RPGO_THIRD_PARTY_DIR}/fast_gicp" CACHE PATH "fast_gicp source root" FORCE)
endif()
set(RPGO_FAST_GICP_DIR "${RPGO_THIRD_PARTY_DIR}/fast_gicp" CACHE PATH "fast_gicp source root")

option(RPGO_WITH_KISS_MATCHER "Build optional KISS-Matcher coarse registration" OFF)
set(RPGO_KISS_MATCHER_DIR "${RPGO_THIRD_PARTY_DIR}/kiss-matcher-simplify"
    CACHE PATH "Shared KISS-Matcher source root")
if(RPGO_WITH_KISS_MATCHER)
  add_subdirectory("${RPGO_KISS_MATCHER_DIR}/cpp/kiss_matcher"
                   "${CMAKE_CURRENT_BINARY_DIR}/kiss_matcher" EXCLUDE_FROM_ALL)
endif()
set(RPGO_SCAN_CONTEXT_DIR "${RPGO_SOURCE_ROOT}/../Descriptor/SC/cpp/module/Scancontext" CACHE PATH "Scan Context core sources")
set(RPGO_SOLID_DIR "${RPGO_SOURCE_ROOT}/../Descriptor/SOLID/cpp" CACHE PATH "SOLiD core sources")
set(RPGO_WITH_CUDA AUTO CACHE STRING "CUDA support: AUTO, ON, OFF (runtime default is CPU)")
set_property(CACHE RPGO_WITH_CUDA PROPERTY STRINGS AUTO ON OFF)
string(TOUPPER "${RPGO_WITH_CUDA}" RPGO_WITH_CUDA)
if(NOT RPGO_WITH_CUDA MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "RPGO_WITH_CUDA must be AUTO, ON or OFF")
endif()
foreach(required "${RPGO_SCAN_CONTEXT_DIR}/Scancontext.cpp" "${RPGO_FAST_GICP_DIR}/include/fast_gicp/gicp/fast_gicp.hpp")
  if(NOT EXISTS "${required}")
    message(FATAL_ERROR "Missing RPGO dependency: ${required}")
  endif()
endforeach()
set(RPGO_HAS_CUDA OFF)
if(NOT RPGO_WITH_CUDA STREQUAL "OFF")
  include(CheckLanguage)
  if(NOT CMAKE_CUDA_COMPILER)
    find_program(RPGO_NVCC nvcc HINTS /usr/local/cuda/bin)
    if(RPGO_NVCC)
      set(CMAKE_CUDA_COMPILER "${RPGO_NVCC}" CACHE FILEPATH "CUDA compiler")
    endif()
  endif()
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER AND NOT CUDAToolkit_ROOT)
    get_filename_component(rpgo_cuda_bin "${CMAKE_CUDA_COMPILER}" DIRECTORY)
    get_filename_component(CUDAToolkit_ROOT "${rpgo_cuda_bin}" DIRECTORY)
  endif()
  find_package(CUDAToolkit QUIET)
  if(CMAKE_CUDA_COMPILER AND CUDAToolkit_FOUND AND
      EXISTS "${RPGO_FAST_GICP_DIR}/thirdparty/nvbio/nvbio/basic/vector_view.h")
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
      set(CMAKE_CUDA_ARCHITECTURES 75)
    endif()
    enable_language(CUDA)
    set(RPGO_HAS_CUDA ON)
  elseif(RPGO_WITH_CUDA STREQUAL "ON")
    message(FATAL_ERROR "CUDA requested but nvcc, toolkit or fast_gicp/thirdparty/nvbio is missing; use AUTO/OFF for CPU-only")
  else()
    message(STATUS "RPGO: CUDA compiler/toolkit/nvbio unavailable; building CPU-only")
  endif()
endif()
message(STATUS "RPGO: CPU enabled (OpenMP); CUDA compiled=${RPGO_HAS_CUDA}; runtime default=cpu")

# Build unmodified vendor sources without their ROS package discovery/install logic.
add_library(rpgo_fast_gicp SHARED
  ${RPGO_FAST_GICP_DIR}/src/fast_gicp/gicp/lsq_registration.cpp
  ${RPGO_FAST_GICP_DIR}/src/fast_gicp/gicp/fast_gicp.cpp
  ${RPGO_FAST_GICP_DIR}/src/fast_gicp/gicp/fast_gicp_st.cpp
  ${RPGO_FAST_GICP_DIR}/src/fast_gicp/gicp/fast_vgicp.cpp)
target_compile_features(rpgo_fast_gicp PRIVATE cxx_std_17)
target_include_directories(rpgo_fast_gicp PUBLIC $<BUILD_INTERFACE:${RPGO_FAST_GICP_DIR}/include> ${PCL_INCLUDE_DIRS})
target_link_libraries(rpgo_fast_gicp PRIVATE ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX)
set_target_properties(rpgo_fast_gicp PROPERTIES INSTALL_RPATH "$ORIGIN")
if(RPGO_HAS_CUDA)
  file(GLOB rpgo_cuda_sources CONFIGURE_DEPENDS "${RPGO_FAST_GICP_DIR}/src/fast_gicp/cuda/*.cu")
  add_library(rpgo_fast_gicp_cuda SHARED ${rpgo_cuda_sources})
  target_include_directories(rpgo_fast_gicp_cuda PRIVATE
    ${RPGO_FAST_GICP_DIR}/include ${RPGO_FAST_GICP_DIR}/thirdparty/nvbio)
  target_link_libraries(rpgo_fast_gicp_cuda PRIVATE Eigen3::Eigen CUDA::cudart CUDA::cublas)
  target_compile_options(rpgo_fast_gicp_cuda PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>)
  set_target_properties(rpgo_fast_gicp_cuda PROPERTIES CUDA_STANDARD 14 CUDA_STANDARD_REQUIRED ON INSTALL_RPATH "$ORIGIN")
  target_sources(rpgo_fast_gicp PRIVATE
    ${RPGO_FAST_GICP_DIR}/src/fast_gicp/gicp/fast_vgicp_cuda.cpp
    ${RPGO_FAST_GICP_DIR}/src/fast_gicp/ndt/ndt_cuda.cpp)
  target_link_libraries(rpgo_fast_gicp PRIVATE rpgo_fast_gicp_cuda CUDA::cudart)
  install(TARGETS rpgo_fast_gicp_cuda EXPORT rpgoTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
endif()

# PCM, graph solvers and clique search are native RPGO sources. No external
# Kimera project or separate runtime library is required.
add_library(rpgo_core SHARED
  src/core/Backend.cpp
  src/core/SessionRecorder.cpp
  src/core/GraphOptimizer.cpp
  src/core/GenericSolver.cpp
  src/core/RobustSolver.cpp
  src/core/Devices.cpp
  src/core/GicpRegistration.cpp
  src/core/CoarseRegistration.cpp
  src/core/KissMatcherRegistration.cpp
  src/core/TeaserRegistration.cpp
  src/core/LoopRegistration.cpp
  src/core/SubmapWindow.cpp
  src/core/MapWriter.cpp
  src/utils/Logger.cpp
  src/utils/RegistrationLog.cpp
  src/utils/GraphUtils.cpp
  src/max_clique_finder/findClique.cpp
  src/max_clique_finder/findCliqueHeu.cpp
  src/max_clique_finder/graphIO.cpp
  src/max_clique_finder/utils.cpp
  ${RPGO_SCAN_CONTEXT_DIR}/Scancontext.cpp
  ${RPGO_SOLID_DIR}/src/extractor.cpp)
set_source_files_properties(${RPGO_SOLID_DIR}/src/extractor.cpp PROPERTIES COMPILE_DEFINITIONS SOLID_USE_PCL)
install(DIRECTORY licenses/ DESTINATION share/${PROJECT_NAME}/licenses)

add_library(rpgo::rpgo ALIAS rpgo_core)
target_compile_features(rpgo_core PUBLIC cxx_std_20)
target_include_directories(rpgo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  ${PCL_INCLUDE_DIRS})
target_include_directories(rpgo_core PRIVATE ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
target_link_libraries(rpgo_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES}
  PRIVATE gtsam rpgo_fast_gicp Threads::Threads OpenMP::OpenMP_CXX)
if(RPGO_WITH_TEASERPP)
  target_compile_definitions(rpgo_core PRIVATE RPGO_HAS_TEASERPP)
  target_link_libraries(rpgo_core PRIVATE teaserpp::teaser_registration)
endif()
if(RPGO_WITH_KISS_MATCHER)
  target_compile_definitions(rpgo_core PRIVATE RPGO_HAS_KISS_MATCHER)
  target_link_libraries(rpgo_core PRIVATE kiss_matcher::kiss_matcher_core)
endif()
if(RPGO_HAS_CUDA)
  target_compile_definitions(rpgo_core PRIVATE RPGO_HAS_CUDA)
  target_link_libraries(rpgo_core PRIVATE CUDA::cudart)
endif()
set_target_properties(rpgo_core PROPERTIES OUTPUT_NAME rpgo EXPORT_NAME rpgo INSTALL_RPATH "$ORIGIN;$<TARGET_FILE_DIR:gtsam>")
if(RPGO_WITH_TEASERPP)
  set_property(TARGET rpgo_core APPEND PROPERTY INSTALL_RPATH "$<TARGET_FILE_DIR:teaserpp::teaser_registration>")
endif()
install(TARGETS rpgo_core EXPORT rpgoTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS rpgo_fast_gicp EXPORT rpgoTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
configure_package_config_file(cmake/rpgoConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/rpgoConfigVersion.cmake VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(EXPORT rpgoTargets NAMESPACE rpgo:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfigVersion.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  set(rpgo_tests_default ON)
else()
  set(rpgo_tests_default OFF)
endif()
option(RPGO_BUILD_TESTING "Build standalone RPGO integration tests" ${rpgo_tests_default})
if(RPGO_BUILD_TESTING)
  enable_testing()
  add_executable(rpgo_registration_log_test test/registration_log_test.cpp)
  target_link_libraries(rpgo_registration_log_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_registration_log_test COMMAND rpgo_registration_log_test)
  add_executable(rpgo_pcm3d_util_test test/pcm3d_util_test.cpp)
  target_link_libraries(rpgo_pcm3d_util_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_pcm3d_util_test COMMAND rpgo_pcm3d_util_test)
  add_executable(rpgo_pcm_test test/pcm_test.cpp)
  target_link_libraries(rpgo_pcm_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_pcm_test COMMAND rpgo_pcm_test)
  add_executable(rpgo_backend_test test/backend_test.cpp)
  target_link_libraries(rpgo_backend_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_backend_test COMMAND rpgo_backend_test)
  set_tests_properties(rpgo_backend_test PROPERTIES TIMEOUT 120)
  add_executable(rpgo_odom_covariance_test test/odom_covariance_test.cpp)
  target_link_libraries(rpgo_odom_covariance_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_odom_covariance_test COMMAND rpgo_odom_covariance_test)
  add_executable(rpgo_descriptor_config_test test/descriptor_config_test.cpp)
  target_include_directories(rpgo_descriptor_config_test PRIVATE
    ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
  target_link_libraries(rpgo_descriptor_config_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_descriptor_config_test COMMAND rpgo_descriptor_config_test)
  set_tests_properties(rpgo_descriptor_config_test PROPERTIES TIMEOUT 120)
  add_executable(rpgo_map_writer_test test/map_writer_test.cpp)
  target_link_libraries(rpgo_map_writer_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_map_writer_test COMMAND rpgo_map_writer_test)
  add_executable(rpgo_submap_registration_test test/submap_registration_test.cpp)
  target_link_libraries(rpgo_submap_registration_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_submap_registration_test COMMAND rpgo_submap_registration_test)
  add_executable(rpgo_teaser_registration_test test/teaser_registration_test.cpp)
  target_link_libraries(rpgo_teaser_registration_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_teaser_registration_test COMMAND rpgo_teaser_registration_test)
endif()

# ROS is optional; ordinary CMake consumers can force OFF even in a sourced shell.
set(rpgo_ros_default OFF)
if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(rpgo_ros_default ON)
endif()
option(RPGO_BUILD_ROS2 "Build the independent ROS 2 adapter and interfaces" ${rpgo_ros_default})
if(RPGO_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  set(rpgo_ros_dependencies rclcpp std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs tf2_ros pcl_conversions)
  foreach(dependency IN LISTS rpgo_ros_dependencies)
    find_package(${dependency} REQUIRED)
  endforeach()
  rosidl_generate_interfaces(${PROJECT_NAME} "ros2/msg/KeyFrame.msg"
    DEPENDENCIES std_msgs geometry_msgs sensor_msgs)
  rosidl_get_typesupport_target(rpgo_cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
  add_executable(rpgo_backend_node ros2/src/backend_node.cpp ros2/src/LoopBackendNode.cpp ros2/src/GenericLioInput.cpp)
  target_compile_features(rpgo_backend_node PRIVATE cxx_std_20)
  target_include_directories(rpgo_backend_node PRIVATE ros2/include)
  ament_target_dependencies(rpgo_backend_node ${rpgo_ros_dependencies})
  target_link_libraries(rpgo_backend_node rpgo::rpgo ${rpgo_cpp_typesupport})
  option(WITH_JEMALLOC "Link algorithm executables with jemalloc" OFF)
  if(WITH_JEMALLOC)
    find_library(JEMALLOC_LIBRARY NAMES jemalloc REQUIRED)
    target_link_libraries(rpgo_backend_node "-Wl,--push-state,--no-as-needed" ${JEMALLOC_LIBRARY} "-Wl,--pop-state")
  endif()
  set(rpgo_runtime_dirs "$<TARGET_FILE_DIR:gtsam>\n$<TARGET_FILE_DIR:rpgo_core>\n")
  if(RPGO_WITH_TEASERPP)
    string(APPEND rpgo_runtime_dirs "$<TARGET_FILE_DIR:teaserpp::teaser_registration>\n")
  endif()
  file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/loop_runtime_library_dirs.txt" CONTENT "${rpgo_runtime_dirs}")
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/loop_runtime_library_dirs.txt DESTINATION share/${PROJECT_NAME}/config)
  install(TARGETS rpgo_backend_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY ros2/launch/ DESTINATION share/${PROJECT_NAME}/launch)
  install(DIRECTORY ros2/rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
  # Retire exact filenames formerly installed at the config root. Other user
  # configuration files and the runtime-library manifest remain untouched.
  install(CODE [[
    foreach(legacy IN ITEMS slam.yaml unitree_slam.yaml adapter.yaml
        loop_indoor_gicp.yaml loop_outdoor_gicp.yaml se3_lio.yaml
        se3_lio_avia.yaml se3_lio_nclt.yaml se3_lio_unitree.yaml
        superlio_unitree.yaml superlio_urbannav.yaml)
      file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/rpgo/config/${legacy}")
    endforeach()
  ]])
  install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
  ament_export_targets(rpgoTargets HAS_LIBRARY_TARGET NAMESPACE rpgo::)
  ament_export_dependencies(Eigen3 PCL GTSAM Threads OpenMP rosidl_default_runtime)
  ament_package()
endif()

option(RPGO_BUILD_SESSION_RECHECK "Build offline cached-session correction tool" ON)
if(RPGO_BUILD_SESSION_RECHECK)
  find_package(yaml-cpp REQUIRED)
  add_executable(rpgo_session_recheck tools/session_recheck.cpp)
  target_include_directories(rpgo_session_recheck PRIVATE ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
  target_link_libraries(rpgo_session_recheck PRIVATE rpgo::rpgo gtsam yaml-cpp)
  set_target_properties(rpgo_session_recheck PROPERTIES INSTALL_RPATH "$ORIGIN/..;$ORIGIN/../${CMAKE_INSTALL_LIBDIR};$<TARGET_FILE_DIR:gtsam>")
  if(RPGO_BUILD_ROS2)
    install(TARGETS rpgo_session_recheck DESTINATION lib/${PROJECT_NAME})
  else()
    install(TARGETS rpgo_session_recheck DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()
endif()
