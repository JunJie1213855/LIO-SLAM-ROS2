# SOLiD ROS 2 workspace guidance

This checkout is maintained as a ROS 2 Humble component of the parent workspace.
Keep the C++ algorithms under cpp/ and the solid_ros / solid_multi_session ROS 2
packages. Do not restore ROS 1, macOS frontends, or pip/pybind11 packaging.
Keep the generic ROS 2 solid.launch.py and multi-session align.launch.py.
Do not restore optional thirdparty odometries, their platform launch wrappers,
or their Docker images. The only bundled third-party code is nanoflann.hpp in
cpp/third_party/. Eigen, PCL, GTSAM and yaml-cpp remain system dependencies.

Build from the parent workspace root with colcon build --executor sequential.
colcon_defaults.yaml selects the shared GTSAM ABI and installed runtime paths.
cpp/COLCON_IGNORE prevents duplicate package discovery; the ROS 2 CMakeLists
still compile cpp/ with add_subdirectory().

Never overwrite recorded sessions. Do not launch bag playback or optimization
when the user requests commands only. A session must be stopped normally to
finish its graph. Preserve local changes to loop factors in cpp/src/backend/aligner.cpp.
