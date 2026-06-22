# X5 单臂第二阶段 SDK 与小幅运动验证计划

## 0. 阶段入口

本计划只在首次上电只读验证通过后执行。

已确认的上一阶段信号：

- `can1` 已可用。
- ROS2 launch 能启动并输出 `/arm_status`。
- `/arm_status` 能稳定输出。
- 机械臂没有自发运动、异响、焦味、异常发热。
- 不存在持续刷屏错误。

版本修正：

- 根据真实夹爪类型和命令尺度，当前机械臂按 X5-2023 分支处理。
- Python SDK 使用 `type: 0`。
- ROS2 使用 `arm_end_type: 0`、`single_arm.yaml`、`x5_v1/open_single_arm.launch.py`。
- 不再假设夹爪是简单 `0..5` 绝对位置；当前以实测 `/arm_status` 和小幅 signed command 为准。

历史日志检查结果：

- 最新 ROS2 launch 日志：`ARX_X5/ROS2/X5_ws/logs/ros2_launch/2026-06-18-19-31-52-638086-robotic-3760887/launch.log`
- 控制器日志：`ARX_X5/ROS2/X5_ws/logs/ros2_launch/X5Controller_3761081_1781782312685.log`
- 这些日志来自更正分支前的 bringup；日志显示控制器正常初始化并进入常规模式。
- 退出时由 Ctrl-C 触发；随后进程记录 `exit code -11`。先作为 shutdown cleanup 问题观察，不作为 bringup 失败处理。

## 1. 目标

第二阶段目标：

1. Python SDK 只读读取真实臂状态。
2. 验证 SDK 读取值与 ROS2 `/arm_status` 大体一致。
3. 验证重力补偿模式是否能稳定保持。
4. 做单关节小幅运动验证，单次不超过 `0.1 rad`。
5. 做夹爪小幅开合验证。
6. 记录第二阶段结果，作为 Isaac Sim mirror 和后续数据采集的入口条件。

本阶段仍然不是任务执行阶段，不做 pick-and-place，不加相机负载，不跑 VR，不跑双臂。

## 2. 立刻停止条件

出现任一情况，立即断开机械臂电源：

- 机械臂开始非预期运动。
- 运动方向与命令明显相反。
- 单关节运动超过预期幅度。
- 关节速度明显过快。
- 异响、焦味、冒烟、异常发热。
- 夹爪持续顶死或卡滞。
- SDK/ROS 持续报错，同时机械臂有异常表现。

停止后保存终端输出，不继续尝试控制。

## 3. 执行前固定规则

- 只使用单臂 `can1`。
- 只使用 X5-2023 配置：Python SDK `type: 0`。
- 不启动 `can3`、`can6`。
- 不运行双臂脚本。
- 不运行 `test_AC_one.py`，它会初始化 `can1` 和 `can3` 两条臂。
- 不直接运行原始 `test_single_arm.py` 做验证；该脚本默认无限循环，且动作代码虽然注释了，但不适合作为阶段记录脚本。
- ROS2 controller 和 Python SDK 不同时占用真实臂控制链路；需要对比状态时分开运行。

zsh 环境使用：

```zsh
source /opt/ros/humble/setup.zsh
```

bash 环境使用：

```bash
source /opt/ros/humble/setup.bash
```

## 4. 终端布局

终端 A：CAN 常驻。

```bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ARX_CAN/arx_can
./arx_can1.sh
```

终端 B：只读观察 CAN 或系统状态。

```bash
ip link show can1
```

可选：

```bash
candump can1
```

终端 C：Python SDK 验证。

```bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/py/arx_x5_python
source /opt/ros/humble/setup.bash
source ./setup.sh
cd /home/yanziwei/swy/arx_twin
```

后续本计划里的 SDK 脚本命令都默认在这个已准备好的终端 C 里执行，不重复写 `cd` 和 `source`。

若当前 shell 是 zsh，先进入 bash，或改用对应 zsh setup 文件。注意 `/opt/ros/humble/setup.bash` 只给 bash 用。

终端 D：记录阶段结果。

```bash
mkdir -p /home/yanziwei/swy/arx_twin/data/bringup_logs
```

## 5. Stage A：Python SDK 只读

目标：只读读取关节、速度、电流、末端位姿，不发送运动或重力补偿命令。

启动命令：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_readonly.py --type 0 --samples 100 --dt 0.1
```

输出日志默认写入 `data/bringup_logs/*_sdk_readonly.jsonl`。

通过标准：

- 脚本能初始化 `SingleArm`。
- 10 秒内稳定输出。
- 位置、速度、电流、末端位姿没有 `nan`、`inf` 或离谱大数。
- 静止状态下关节位置不快速跳变。
- 机械臂无运动和异常声音。

## 6. Stage B：ROS2 与 SDK 状态对照

目标：确认 ROS2 `/arm_status` 和 Python SDK 读数来自同一真实状态。

执行方式：

1. 停止 Python SDK 脚本。
2. 启动 ROS2 `x5_v1/open_single_arm.launch.py`。
3. `ros2 topic echo /arm_status` 观察 10 秒。
4. 停止 ROS2 launch。
5. 重新运行 SDK 只读脚本。
6. 对比 `joint_pos` 数值量级和稳定性。

ROS2 启动命令：

```bash
export ROS_LOG_DIR=/home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/logs/ros2_launch
source /opt/ros/humble/setup.bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws
source install/setup.bash
ros2 launch arx_x5_controller x5_v1/open_single_arm.launch.py
```

ROS2 只读 echo 命令：

```bash
source /opt/ros/humble/setup.bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws
source install/setup.bash
ros2 topic echo /arm_status
```

SDK 复查命令：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_readonly.py --type 0 --samples 30 --dt 0.1
```

通过标准：

- 两边关节数组长度和数值量级一致。
- 夹爪字段范围符合 X5-2023 分支预期。
- 无持续错误。

## 7. Stage C：重力补偿验证

目标：验证 `gravity_compensation()` 能稳定进入保持状态。

执行前：

- 清空工作空间。
- 手离开机械臂。
- 准备随时断电。
- 不加腕部相机或额外负载。

启动命令：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_gravity_comp.py --type 0 --duration 3.0 --dt 0.01
```

脚本会在发送命令前要求输入 `RUN`。3 秒通过后，再执行：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_gravity_comp.py --type 0 --duration 10.0 --dt 0.01
```

输出日志默认写入 `data/bringup_logs/*_gravity_comp.jsonl`。

通过标准：

- 机械臂不突然下坠、不上抬冲击。
- 关节没有持续抖动。
- 电流没有异常飙升。
- 能保持 3 秒，再逐步延长到 10 秒。

失败记录：

- 若末端明显下垂，记录姿态和方向，后续可能需要调整 `x5.urdf` 的末端质量参数。
- 若末端明显上抬，也记录方向，后续反向修正质量。

## 8. Stage D：单关节小幅运动

目标：只验证最小闭环运动能力。

原则：

- 一次只动一个关节。
- 单次目标变化不超过 `0.1 rad`。
- 第一次建议 `0.03 rad`。
- 每次命令后回到观察，不连续扫动。
- 优先选择离桌面和线缆风险最低的关节。

执行方式：

1. SDK 只读记录当前 `joint_pos`。
2. 复制当前 6 个主关节位置作为目标。
3. 只修改一个关节：`target[joint_index] += 0.03`。
4. 发送目标。
5. 观察真实运动方向、幅度、速度。
6. 回到原位置或停止继续测试。

启动命令：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_joint_nudge.py --type 0 --joint 0 --delta 0.03 --duration 1.0
```

脚本会先打印当前 6 个主关节和目标值，并在发送命令前要求输入 `RUN`。

反方向小幅确认命令：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_joint_nudge.py --type 0 --joint 0 --delta -0.03 --duration 1.0
```

输出日志默认写入 `data/bringup_logs/*_joint_nudge.jsonl`。

通过标准：

- 运动方向合理。
- 幅度小且可控。
- 无异常声音、电流、抖动。
- 状态读取仍稳定。

禁止：

- 不做多关节同时运动。
- 不做末端位姿大步进。
- 不循环发送轨迹。
- 不靠近机械限位。

## 9. Stage E：夹爪 ROS2 诊断

当前目标：不再盲发夹爪命令；每次触发前后都用 ROS2 `/arm_status` 记录真实夹爪状态。

已实测现象：

- 夹爪类型表明真实臂是 X5-2023，而不是 X5-2025 / AC one。
- 之前 `type: 2` 下的夹爪异常不再作为 2023 分支判断依据。
- 直接 SDK `set_gripper_pos()` 表现为会保持最后一次夹爪命令；只退出脚本不会取消动作。
- `target = 0.15` 基本无变化；`1.45`、`2.25`、`3.25` 都会走向紧闭限位。
- 后续 pulse 模式发送 `0`、`-0.3`、`0.3`，并自动补发多次中性 `0`，均没有产生可见运动。
- 日志显示这些 SDK 调用都正常返回，说明问题不是 Python 阻塞，而是夹爪底层状态、命令语义或恢复流程未确认。
- ROS2 探针显示 `/arm_cmd.gripper=0.0` 会把 `/arm_status.joint_pos[6]` 带到约 `0.270` 或回到接近 `-0.028`，不是保持当前位置。
- ROS2 探针显示 `/arm_cmd.gripper=-0.3` 会让 `/arm_status.joint_pos[6]` 向负方向移动，物理上应作为打开方向继续验证。
- 因此不要把 `0.0` 当作 neutral stop；只在需要回到闭合/近零状态时才发送。

诊断原则：

- 每次只触发一个命令。
- 每次触发都需要人工单独确认。
- 每次触发都记录 `/arm_status.joint_pos[6]`、`joint_vel[6]`、`joint_cur[6]`。
- 若夹爪持续顶限位、发热、异响或电流异常，立即停止并断电。
- 若多次触发后状态字段没有变化，标记为 blocked，不继续扩大命令。

先启动 ROS2 X5-2023 单臂节点：

```bash
export ROS_LOG_DIR=/home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/logs/ros2_launch
source /opt/ros/humble/setup.bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws
source install/setup.bash
ros2 launch arx_x5_controller x5_v1/open_single_arm.launch.py
```

只读监视命令：

```bash
source /opt/ros/humble/setup.bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws
source install/setup.bash
cd /home/yanziwei/swy/arx_twin
/usr/bin/python3.10 scripts/x5_stage2/x5_ros_gripper_monitor.py --duration 30
```

输出日志默认写入 `data/bringup_logs/*_ros_gripper_monitor.jsonl`。

ROS2 触发探针命令：

```bash
source /opt/ros/humble/setup.bash
cd /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws
source install/setup.bash
cd /home/yanziwei/swy/arx_twin
/usr/bin/python3.10 scripts/x5_stage2/x5_ros_gripper_probe.py --target -0.2 --hold 0.4 --before 1.0 --after 2.0
```

说明：

- `x5_ros_gripper_probe.py` 会先等待 `/arm_status`。
- 它会打印触发前夹爪状态。
- 它会要求输入 `RUN`，否则不会发布 `/arm_cmd`。
- 它会用最新 `/arm_status` 的 `end_pos` 和前 6 个 `joint_pos` 组成 `/arm_cmd`，只改变 `gripper` 字段。
- 默认使用 `mode=5`，用当前关节位置做 position hold，避免为了夹爪测试切到重力补偿。
- 它会触发一次，并持续记录 `/arm_status`。
- 默认不再补发 `gripper=0`，因为实测 `0.0` 不是 neutral stop。
- 输出日志默认写入 `data/bringup_logs/*_ros_gripper_probe.jsonl`。

后续触发策略：

1. 每次由人工批准一个具体 target。
2. 优先在 `[-0.5, 0.5]` 内尝试，不直接扩大。
3. 若夹爪已经紧闭，优先尝试负向 target 打开。
4. 默认不发送 follow-up `0.0`，避免又回到闭合/近零状态。
5. 每次触发后先读日志，再决定下一次 target。

SDK 触发脚本：

```bash
/usr/bin/python3.10 scripts/x5_stage2/x5_sdk_gripper_step.py --type 0 --target -0.2 --hold 0.4
```

该脚本已恢复为上一版 pulse 模式，但诊断优先使用 ROS2 探针，因为 ROS2 探针能把真实 `/arm_status` 一起写进同一份日志。

恢复建议：

1. 停止所有 SDK/ROS2 控制进程。
2. 若夹爪仍处于紧闭或不响应状态，断开机械臂电源，等待底层控制器完全掉电后再上电。
3. 重新上电后只运行 CAN 和只读状态检查。
4. arm-only 测试和 Isaac mirror 可以继续推进；夹爪若仍无响应则标记为 blocked。

## 10. Stage F：进入 Isaac Mirror 前准备

第二阶段通过后，进入 Isaac Sim mirror 准备：

1. 固化一份真实臂状态读取记录。
2. 记录每个关节 home/静止角度。
3. 明确 `joint_pos[7]` 中第 7 个字段对应夹爪还是额外状态。
4. Isaac 导入测试改用 `assets/x5/urdf/x5_2023_real_mesh.urdf`，该文件已连接 `ARX_Model/X5/X5A/meshes/*.STL`。
5. 建立 ROS2 mirror 节点，只订阅 `/arm_status`，不发布 `/arm_cmd`。
6. 将 `/arm_status.joint_pos` 映射到 Isaac articulation joint positions。

## 11. 阶段成功记录模板

```text
日期时间：
机械臂版本：
Python SDK type：
CAN 名称：
SDK 只读是否通过：
ROS2 /arm_status 对照是否通过：
重力补偿是否通过：
小幅运动关节编号：
小幅运动幅度：
夹爪测试范围：
异常现象：
是否允许进入 Isaac mirror：
```

## 12. 当前建议顺序

下一次实际执行按这个顺序：

1. 复查 `can1`。
2. 运行 `scripts/x5_stage2/x5_sdk_readonly.py --type 0` 10 秒。
3. 停止 SDK，只运行 ROS2 `/arm_status` 对照 10 秒。
4. 停止 ROS2，运行 `scripts/x5_stage2/x5_sdk_gravity_comp.py --type 0` 3 秒。
5. 若稳定，延长重力补偿到 10 秒。
6. 运行 `scripts/x5_stage2/x5_sdk_joint_nudge.py --type 0`，做一个关节 `0.03 rad` 小幅运动。
7. 只在单独批准后运行 ROS2 gripper probe；每次触发后先读日志。
8. 写阶段记录。
9. 再开始 Isaac Sim mirror，不在同一天顺手进入真实任务轨迹。
