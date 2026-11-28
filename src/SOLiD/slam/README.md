# SOLiD ROS 2 front-end

`common/ros2/` provides the `solid_ros` package. `config/` holds shared sensor
profiles. Start SuperLIO (or another external ROS 2 odometry) independently and
connect its deskewed cloud and continuous odometry topics to the generic node.
Optional odometry implementations and their platform launch wrappers are not
bundled. Build from the parent workspace root.

```bash
ros2 launch solid_ros solid.launch.py config:=kitti cloud_topic:=/cloud odom_topic:=/odom save_dir:=/absolute/session
```

See [the ROS 2 guide](../docs/GUIDE.md) for coordinate and session contracts.
