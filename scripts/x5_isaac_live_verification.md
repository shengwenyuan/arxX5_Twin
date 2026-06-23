# X5 Isaac Live Mirror Verification

This procedure uses a two-process mirror because Isaac Sim 5.1 runs Python 3.11,
while the local ROS Humble and ARX message workspace use Python 3.10. ROS reads
`/arm_status`; Isaac receives only localhost UDP joint packets.

Use `ROS_DOMAIN_ID=90` in every ROS terminal.

## Scripted launcher

Use this wrapper to avoid repeating terminal setup. Each command writes stdout
and stderr to `data/live_verification_logs/current/*.log`.

Recommended D435/mount preview flow:

```zsh
cd /home/yanziwei/swy/arx_twin

# Terminal A: CAN + ROS controller + /arm_status verification + ROS-to-UDP bridge.
scripts/x5_isaac_live_verification.sh bringup

# Terminal B: refresh D435 mount/camera prims, then open the Isaac UDP mirror.
scripts/x5_isaac_live_verification.sh isaac

# Terminal C, optional and only after the mirror is healthy.
scripts/x5_isaac_live_verification.sh gravity
```

`bringup` keeps supervising CAN, the ROS controller, and the UDP bridge until
you stop it with `Ctrl-C`. It asks `sudo` once before starting CAN because the
CAN helper manages `slcand` and `can1`.

`isaac` runs `sim/x5_worktable/scripts/add_x5_d435_sensor.py --headless` before
launching the mirror, so the D435 mount visual in
`UMI-3D-Hardware/3d_print_STL/arx/arx_d435_45mm_4height.STL` is refreshed in
`sim/x5_worktable/scenes/x5_worktable.usd`. Calibration YAMLs can stay missing;
the script derives the color optical frame from the rendered D435 body transform
in `sim/x5_worktable/config/x5_worktable.json`.
The mount panel is rotated `-90 deg` around Z to face the gripper direction.
Its current translation starts from the mount/link6 mesh hole centers and then
keeps the visually verified manual adjustment from the real mounted frame.
The camera body uses `assets/x5/meshes/realsense/d435.dae` with the inspected
local transform that puts the lens toward the gripper ends and seats the body
on the middle screw-hole pair. The fallback color optical frame uses the
official RealSense D435 visual origin and color offset, so the USD camera follows
that same visible body pose until real calibration extrinsics are provided.
Use `scripts/x5_isaac_live_verification.sh patch_d435` when you only want to
refresh the USD without opening Isaac.

The older split-terminal commands are still available:

```zsh
cd /home/yanziwei/swy/arx_twin

scripts/x5_isaac_live_verification.sh can
scripts/x5_isaac_live_verification.sh controller
scripts/x5_isaac_live_verification.sh status 10
scripts/x5_isaac_live_verification.sh udp_bridge
scripts/x5_isaac_live_verification.sh isaac
scripts/x5_isaac_live_verification.sh gravity
```

`bringup` options:

```zsh
scripts/x5_isaac_live_verification.sh bringup --status-seconds 15
scripts/x5_isaac_live_verification.sh bringup --controller-wait 12
scripts/x5_isaac_live_verification.sh bringup --no-can
```

`gravity` asks for `RUN` before publishing `/arx_joy`. Isaac is launched without
sourcing ROS, which avoids the Python 3.11 / Python 3.10 `rclpy` mismatch.
By default, Isaac mirrors only the six arm joints. Gripper application is
disabled because `/arm_status.joint_pos[6]` is not reliable aperture ground
truth on the X5-2023 classic gripper. Current tests show `+0.05` closes, while
negative targets such as `-0.05` and `-0.10` look like release/reduced holding
force; visible opening appears after arm/controller relaxation.

Gripper diagnostics use the same wrapper and log directory:

```zsh
scripts/x5_isaac_live_verification.sh gripper_monitor --duration 30
scripts/x5_isaac_live_verification.sh gripper_probe --target -0.10 --hold 0.5 --before 1.0 --after 5.0
scripts/x5_isaac_live_verification.sh sdk_gripper_probe --type 0 --target 0.10 --hold 0.3
```

`gripper_probe` publishes `/arm_cmd` through the ROS controller. `sdk_gripper_probe`
uses `SingleArm.set_gripper_pos()` directly and should be used only after the ROS
path is shown to be ambiguous. Both are real gripper action commands and must be
approved per run.

For isolated Isaac gripper mapping experiments only, add:

```zsh
scripts/x5_isaac_live_verification.sh isaac --enable-gripper-mirror
```

Do not use that flag for the normal live digital-twin milestone. It can make
Isaac open immediately from negative raw gripper values even when the real
gripper is only releasing and opens later, after arm/controller relaxation.

## T0 - CAN

```zsh
cd /home/yanziwei/swy/arx_twin/ARX_X5/ARX_CAN/arx_can
./arx_can1.sh
```

## T1 - Real Arm ROS Controller

```zsh
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.zsh
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.zsh
export ROS_DOMAIN_ID=90

ros2 launch arx_x5_controller open_single_arm.launch.py
```

## T2 - Confirm Status Broadcast

```zsh
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.zsh
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.zsh
export ROS_DOMAIN_ID=90

ros2 topic hz /arm_status
ros2 topic echo /arm_status --once
```

Expected: `/arm_status.joint_pos` has 7 finite values.

## T3 - ROS to UDP Bridge

```zsh
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.zsh
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.zsh
source /home/yanziwei/swy/arx_twin/ros2_ws/install/setup.zsh
export ROS_DOMAIN_ID=90

ros2 run x5_isaac_bridge x5_status_udp_bridge --ros-args \
  -p status_topic:=/arm_status \
  -p udp_host:=127.0.0.1 \
  -p udp_port:=5095 \
  -p log_every_n:=100
```

Expected: the node reports that it is forwarding `/arm_status` to
`udp://127.0.0.1:5095`.

## T4 - Isaac Sim UDP Mirror

Do not source `/opt/ros/humble` in this terminal.

```zsh
conda deactivate 2>/dev/null || true
cd /home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64

./python.sh /home/yanziwei/swy/arx_twin/sim/x5_worktable/scripts/run_x5_isaac_mirror.py \
  --transport udp \
  --udp-bind-host 127.0.0.1 \
  --udp-port 5095 \
  --log-every-n 100
```

Expected: Isaac opens the worktable scene and prints that the UDP mirror is
listening. The old `rclpy._rclpy_pybind11` Python-version error should not
appear. The default mirror applies only `joint1..joint6`; `joint7/joint8` are
left untouched unless `--enable-gripper-mirror` is passed. Logs report raw
gripper telemetry, but raw telemetry is not applied to the Isaac gripper by
default.

## T5 - Switch to Gravity Compensation for Manual Motion

Run only after T1-T4 are healthy and the arm workspace is clear.

```zsh
conda deactivate 2>/dev/null || true
source /opt/ros/humble/setup.zsh
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.zsh
export ROS_DOMAIN_ID=90

ros2 topic pub --once /arx_joy std_msgs/msg/Int32MultiArray "{data: [1, 0]}"
```

Expected: the real arm enters gravity compensation. Move it gently by hand; the
Isaac arm should follow through `/arm_status -> UDP -> Isaac`.

## Stop Conditions

Stop and power off if the arm drops, lifts unexpectedly, jitters, moves too
fast, makes unusual sound, smells hot, or if `/arm_status` stops updating.

To exit the verification, stop T5 if it is still running, close Isaac, stop the
UDP bridge, stop the ROS controller, then power down the arm.
