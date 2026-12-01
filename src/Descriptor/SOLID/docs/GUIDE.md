# ROS 2 run guide

Start your odometry first, then subscribe to its deskewed cloud and continuous pose:

```bash
ros2 launch solid_ros solid.launch.py config:=/absolute/profile.yaml cloud_topic:=/lio/cloud_world_dense odom_topic:=/lio/odom save_dir:=/absolute/new_session
```

`config` accepts a built-in profile name or absolute YAML path. Set
`input.cloud_in_world: true` for world-frame clouds, and set `input.extrinsic`
to the sensor pose in the odometry body frame. Match vertical FOV to the sensor.

`loop_closing.enable: false` disables single-session GICP/iSAM2 optimization
while keeping keyframes, descriptors and session recording. Each recording
needs a new output directory and fresh algorithm nodes. Stop input, let the
nodes drain, then stop SOLiD with Ctrl-C to save the graph and poses.

Merge two recorded sessions:

```bash
ros2 launch solid_multi_session align.launch.py sessions:="/absolute/first /absolute/second" save_dir:=/absolute/new_alignment rviz:=true
```

The first session is the reference. Check both the ALIGNED log and geometry.
Saved aligned poses refer to the original local Scans/ clouds. The default map
publisher displays the merged map; it does not save a PCD automatically.
