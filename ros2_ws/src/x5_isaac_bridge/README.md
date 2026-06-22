# x5_isaac_bridge

First read-only ROS2 mirror for the X5-2023 Isaac Sim digital twin.

The node subscribes to `arx5_arm_msg/msg/RobotStatus` on `/arm_status` and maps
only `joint_pos[0:6]` to Isaac `joint1..joint6` by default. It records
`joint_pos[6]` as raw gripper telemetry and never publishes `/arm_cmd`.

Important: X5-2023 gripper aperture feedback is not proven. Live tests on
2026-06-22 showed negative gripper raw changes behaving like release/reduced
holding force, with physical opening tied to arm/controller relaxation rather
than reliable active opening. For that reason, Isaac gripper actuation is
disabled by default. Use `--enable-gripper-mirror` only for isolated, clearly
marked gripper mapping experiments.

Dry-run ROS validation:

```bash
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
source /home/yanziwei/swy/arx_twin/ros2_ws/install/setup.bash
ros2 run x5_isaac_bridge x5_isaac_mirror --ros-args -p backend:=dry-run
```

Direct ROS-in-Isaac mirror, only for Python-compatible ROS installs:

```bash
cd /home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/run_x5_isaac_mirror.py --transport ros
```

Do not use this direct mode on the current Isaac Sim 5.1 / ROS Humble setup;
it mixes Isaac Python 3.11 with ROS Python 3.10 and can fail with
`rclpy._rclpy_pybind11`.

Use the dry-run backend first whenever the real arm is publishing status but
the Isaac scene has not been visually checked yet.

Live Isaac mirror on this machine:

Isaac Sim 5.1 uses Python 3.11, while the local ROS Humble and ARX message
workspace use Python 3.10. For the live mirror, keep ROS and Isaac in separate
processes and forward only localhost UDP joint packets.

ROS-side bridge:

```bash
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
source /home/yanziwei/swy/arx_twin/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=90
ros2 run x5_isaac_bridge x5_status_udp_bridge --ros-args -p udp_port:=5095
```

Isaac-side mirror:

```bash
cd /home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/run_x5_isaac_mirror.py --transport udp --udp-port 5095
```

To temporarily apply the provisional `joint7`/`joint8` mapping in Isaac:

```bash
./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/run_x5_isaac_mirror.py --transport udp --udp-port 5095 --enable-gripper-mirror
```

That flag can make Isaac open when raw gripper status goes negative even if the
real gripper is only releasing or relaxing. Do not use it for normal live twin
milestones.

Full terminal-by-terminal live verification steps are in
`/home/yanziwei/swy/arx_twin/scripts/x5_isaac_live_verification.md`.
