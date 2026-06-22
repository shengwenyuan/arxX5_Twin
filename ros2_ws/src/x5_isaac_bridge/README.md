# x5_isaac_bridge

First read-only ROS2 mirror for the X5-2023 Isaac Sim digital twin.

The node subscribes to `arx5_arm_msg/msg/RobotStatus` on `/arm_status`, maps
`joint_pos[0:6]` to `joint1..joint6`, and records `joint_pos[6]` as raw gripper
telemetry. It never publishes `/arm_cmd`.

Dry-run ROS validation:

```bash
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
source /home/yanziwei/swy/arx_twin/ros2_ws/install/setup.bash
ros2 run x5_isaac_bridge x5_isaac_mirror --ros-args -p backend:=dry-run
```

Isaac-driven mirror:

```bash
cd /home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/run_x5_isaac_mirror.py
```

Use the dry-run backend first whenever the real arm is publishing status but
the Isaac scene has not been visually checked yet.
