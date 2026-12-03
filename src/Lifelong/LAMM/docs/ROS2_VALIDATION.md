# ROS 2 validation

The supported build surface is `btc_loop` and `m_detector`, with the three
offline executables listed in the [README](../README.md). The source cleanup
removes historical files without changing their launch interfaces.

## Checks after source cleanup

- Package discovery must find `btc_loop` and `m_detector`.
- Both ROS 2 packages must configure, compile and install.
- `lamm_geometry_regression` checks NMS, exact-match descriptor retrieval,
  frame composition and loop-cluster statistics.
- All three installed launch descriptions must load with `--show-args`.
- `m_detector/msg/States` must resolve to ROS 2 messages.
- Archived data must match their pre-move SHA-256 hashes.

See [cleanup details](CLEANUP.md) for retained modules and archived data paths.
Use the ordinary workspace build command in the README, then run:

```bash
ctest --test-dir "$WS/build/btc_loop" \
  -R lamm_geometry_regression --output-on-failure
ros2 launch btc_loop rgb_multi_mapping.launch.py --show-args
ros2 launch btc_loop load_cloud.launch.py --show-args
ros2 launch m_detector load_cloud_rgb.launch.py --show-args
ros2 interface show m_detector/msg/States
```

The geometry test requires a build configured with `BUILD_TESTING=ON`.
The disposable `tests/ros2_smoke.py` and unregistered historical test programs
were removed. Earlier migration checks exercised synthetic two-session file
handling and both detector passes; those historical results are not a fresh
real-dataset validation of this cleanup.

These checks do not establish real-scene registration or dynamic-removal
accuracy. Run the actual recordings and inspect accepted constraints, session
connectivity and shared geometry separately. Launch argument checks do not
inspect the interactive RViz appearance.
