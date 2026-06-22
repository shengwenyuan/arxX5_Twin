# X5 Isaac Sim 数字孪生实施计划

## 0. 当前结论

- 实物机械臂：确认按 `X5-2023` 单臂处理。
- 真实控制分支：Python SDK `type: 0`；ROS2 `arm_end_type: 0`；URDF `x5.urdf`；launch `open_single_arm.launch.py`。
- 当前真实臂状态：arm joints 已小幅测试通过；夹爪仍在测试中，实际运动和命令预期还没对齐。
- 当前工作重心：暂停扩大真实臂控制测试，优先完成基础 Isaac Sim 环境。
- 仿真资产：使用 `ARX_Model/X5/X5A/` 中已下载的 X5 STL/URDF/STEP 资产。
- Isaac 导入 URDF：`assets/x5/urdf/x5_2023_real_mesh.urdf`。

## 1. 本阶段范围

现在只做四件事：

1. 导入 X5 到 Isaac Sim 5.1.0。
2. 核对关节轴、home pose、mesh scale 和夹爪模型方向。
3. 保存基础 USD，并建立最小桌面场景。
4. 建立只读 ROS2 mirror 骨架：订阅 `/arm_status`，不发布 `/arm_cmd`。

暂不做：

- 真实臂新动作测试。
- 真实夹爪控制扩展。
- 双臂、VR、`can3`、`can6`。
- Isaac Sim 6.0 迁移。
- 真实 pick-and-place 复现。

## 2. 项目路径

```text
/home/yanziwei/swy/arx_twin/
  ARX_X5/                  # 官方 X5 repo，只作 SDK/ROS2 对照
  ARX_Model/X5/            # 已下载 X5 CAD/mesh/URDF
  assets/x5/               # 仿真用 URDF、USD、资产副本
  ros2_ws/src/             # 后续 x5_isaac_bridge
  sim/x5_worktable/        # Isaac Sim 桌面场景
  data/                    # bringup logs、episodes、rosbag
  utils/                   # 计划和操作记录
```

规则：

- 仿真工作优先放在 `assets/`、`sim/`、`ros2_ws/`。
- 不为了仿真实验修改官方 SDK/ROS2 文件。
- 真实控制相关内容只保留为背景和后续接口约束。

## 3. X5-2023 真实分支事实

| 项 | 当前值 |
|---|---|
| Python SDK `type` | `0` |
| ROS2 `arm_end_type` | `0` |
| ROS2 launch | `arx_x5_controller open_single_arm.launch.py` |
| 官方 URDF | `x5.urdf` |
| CAN | `can1` / `/dev/arxcan1` |
| USB2CAN serial | `206935BA4831` |
| 双臂/VR | 不进入当前主线 |

真实臂现状：

- `/dev/arxcan1 -> ttyACM0` 已配置。
- ROS2 workspace 已能离线编译。
- arm joints 小幅运动验证已通过。
- 夹爪命令尺度仍需继续实测；不要在仿真计划里假设夹爪控制已经可靠。

## 4. 仿真资产

已下载 X5 资产：

```text
ARX_Model/X5/X5A/urdf/X5A.urdf
ARX_Model/X5/X5A/meshes/base_link.STL
ARX_Model/X5/X5A/meshes/link1.STL ... link8.STL
```

STEP/CAD 源文件：

```text
ARX_Model/X5/底座.STEP
ARX_Model/X5/末端.STEP
ARX_Model/X5/gripper-1.STEP
ARX_Model/X5/gripper-2.STEP
```

仿真 URDF：

```text
assets/x5/urdf/x5_2023_real_mesh.urdf
```

说明：

- `x5_2023_real_mesh.urdf` 从 `ARX_Model/X5/X5A/urdf/X5A.urdf` 派生。
- 该文件已把 mesh URI 改为绝对 `file://` 路径，指向 `ARX_Model/X5/X5A/meshes/*.STL`。
- STEP 文件作为 CAD 源参考保留；URDF/Isaac 导入使用 STL mesh。
- `link7`、`link8` 是夹爪 prismatic links；先在仿真里核对模型开合方向，不把它等同于真实夹爪命令已经解决。

## 5. Isaac Sim 导入

Isaac Sim 路径：

```bash
cd /home/yanziwei/software/isaac-sim-standalone-5.1.0-linux-x86_64
source /opt/ros/humble/setup.bash
./isaac-sim.sh
```

导入目标：

```text
assets/x5/urdf/x5_2023_real_mesh.urdf
```

导入后检查：

1. mesh 尺寸、朝向、基座位置是否合理。
2. `joint1..joint6` 轴向和父子链是否正确。
3. zero/home pose 是否接近真实臂静止姿态。
4. `joint7/joint8` 是否对称开合，方向是否符合模型预期。
5. visual mesh 是否过重；collision 是否需要简化。

保存目标：

```text
assets/x5/usd/x5_2023.usd
sim/x5_worktable/scenes/x5_worktable.usd
```

最小桌面场景只包含：

- 地面。
- 一张工作台。
- 单台 X5。
- 1-3 个简单物体。
- 后续再加入腕部相机。

## 6. ROS2 Mirror

第一版 bridge 只读：

- 订阅 `/arm_status`：`arx5_arm_msg/msg/RobotStatus`。
- 使用 `joint_pos[0:6]` 驱动 Isaac `joint1..joint6`。
- 记录并观察 `joint_pos[6]` 和真实夹爪状态的关系。
- 不发布 `/arm_cmd`。
- 不做真实臂闭环控制。

后续包路径：

```text
ros2_ws/src/x5_isaac_bridge/
```

构建前环境：

```bash
source /opt/ros/humble/setup.bash
source /home/yanziwei/swy/arx_twin/ARX_X5/ROS2/X5_ws/install/setup.bash
```

## 7. 腕部相机

相机不是当前第一步。等 X5 USD 和 mirror 跑通后再做：

1. 选择 D405 或 D435。
2. 固定 `T_link6_camera`。
3. 在 USD 中加入同外参的 RGB-D camera。
4. 若真实臂加相机后重力补偿变化，再同步修正真实 SDK URDF 和仿真质量参数。

## 8. 数据路线

先仿真，后真实：

1. 在 Isaac 中生成可重复 pick-and-place。
2. 保存 sim trajectory、物体位姿、相机数据和 `/joint_states`。
3. 等夹爪命令尺度解决后，再考虑真实臂慢速复现。
4. 对齐 sim/real 数据格式。

每条 episode 保存：

- X5 分支：`X5-2023`。
- URDF/USD 版本。
- Isaac Sim 版本。
- 相机外参和内参。
- `/arm_status`、`/arm_cmd`、`/joint_states`。
- RGB、depth、TF。
- 物体初始位姿、目标位姿、成功/失败标签。

## 9. 风险

- `X5A` 是资产包命名；导入后仍要用 X5-2023 实物关节方向和外观做一次核对。
- URDF 关节限位过宽，不能作为真实控制安全边界。
- 夹爪真实控制未对齐；当前 `+0.05` 可闭合，负向命令更像释放/降低保持力，真实开口会受 arm/controller 松弛影响。mirror 第一版只镜像 6 个 arm joints，不启用 Isaac gripper live mirror。
- 视觉 STL 可能不适合作为最终 collision，需要在 Isaac 中简化。
- 当前只允许只读 mirror，不写真实 `/arm_cmd`。

## 10. 下一步

1. 在 Isaac Sim 5.1.0 导入 `assets/x5/urdf/x5_2023_real_mesh.urdf`。
2. 核对 6 个 arm joints 和 2 个 gripper links。
3. 保存 `assets/x5/usd/x5_2023.usd`。
4. 创建 `sim/x5_worktable/scenes/x5_worktable.usd`。
5. 建立 `ros2_ws/src/x5_isaac_bridge/` 的只读 mirror 骨架。
