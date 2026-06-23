# X5 Step 7：D435 腕部相机 Isaac Sim 匹配计划

日期：2026-06-23

## 1. 当前结论

- PI/UMI-3D 官方 ARX 方案使用 Hikrobot MV-CB013-A0UC-S + 鱼眼镜头，不是 RealSense D435。
- 本项目实物使用 D435，所以不能套 PI 的相机外参。
- 已基于 PI `arx_hikrobot.STL` 做 D435 适配支架，保留官方 ARX 安装基准，改相机侧孔位。
- Isaac Sim 中相机外观可用 D435 适配支架 mesh；相机光心仍以实测 `T_link6_d435_color_optical` 为准。

## 2. 支架资产

PI 原始 ARX 文件：

```text
UMI-3D-Hardware/3d_print_STL/arx/arx_hikrobot.STL
UMI-3D-Hardware/3d_print_STL/arx/arx5_finger_holder1.STL
UMI-3D-Hardware/3d_print_STL/arx/arx5_finger_holder2.STL
```

D435 当前可打印版本：

```text
UMI-3D-Hardware/3d_print_STL/arx/arx_d435_45mm_4height.STL
```

说明：

- D435/D435i 背面 `2 x M3` 安装孔水平距为 `45 mm`。
- `arx_d435_45mm_4height.STL` 提供 4 档 D435 高度孔位。
- 每档孔位均为 `x = 6 mm` / `x = 51 mm`，水平距 `45 mm`。
- 高度档位：`z = 48.07`、`93.75`、`109.25`、`124.75`。
- 孔径：`3.7 mm` M3 clearance。
- 该 STL 已导出为 watertight 单组件 mesh。
- `arx_hikrobot_vox05_repaired.STL` 是 OpenSCAD 布尔用的 0.5 mm voxel 修复中间件，不作为首选打印件。

OpenSCAD 源文件：

```text
UMI-3D-Hardware/3d_print_STL/arx/view_stl.scad
```

打印建议：

- 优先打印 `arx_d435_45mm_4height.STL`。
- 大面平放，4+ walls，40-60% infill。
- 打印后用 `3.5-3.7 mm` 钻头手动清孔。
- D435 M3 螺丝旋入相机深度不要超过官方限制。

## 3. Isaac Sim 接入目标

在 Isaac Sim 中加入一个随 X5 `link6` 运动的 D435 RGB-D 相机：

- mount visual：`arx_d435_45mm_4height.STL`，单位按毫米处理，导入时缩放 `0.001`。
- D435 body：使用 RealSense 官方 `d435.dae` mesh，当前本地路径为
  `assets/x5/meshes/realsense/d435.dae`。
- 主外参：`T_link6_d435_color_optical`。
- 第一版只做观察和数据记录，不把相机数据接入真实臂控制闭环。

坐标约定：

- 固定支架帧：`x5_d435_mount_link`。
- 彩色光学帧：`x5_d435_color_optical_frame`。
- 深度光学帧：`x5_d435_depth_optical_frame`。
- ROS optical frame：`+Z` 向前，`+X` 向右，`+Y` 向下。

## 4. 实施步骤

1. 安装并确认 D435 支架。
2. 采集 D435 `camera_info`，保存内参：

```text
data/calibration/x5_d435_intrinsics_*.yaml
```

3. 用实物照片和卡尺给出初始 `T_link6_d435_color_optical`。
4. 在 Isaac 中把 `arx_d435_45mm_4height.STL` parent 到 `link6` 下的固定 Xform。
5. 在同一位置加入 RGB-D camera prim。
6. 用 AprilTag 或 ChArUco 做手眼标定，保存：

```text
data/calibration/x5_d435_extrinsics_link6_*.yaml
```

7. 用同一个 arm pose 对比 real/sim RGB 和 depth，只调相机外参，不改机器人关节和 mesh scale。

建议新增脚本：

```text
sim/x5_worktable/scripts/add_x5_d435_sensor.py
```

建议配置字段：

```json
{
  "wrist_camera": {
    "enabled": true,
    "parent_link": "link6",
    "mount_mesh": "UMI-3D-Hardware/3d_print_STL/arx/arx_d435_45mm_4height.STL",
    "mount_mesh_scale": 0.001,
    "mount_link_transform": {
      "translation": [0.0043, 0.0285, -0.023256],
      "rotation_rpy_deg": [0.0, 0.0, -90.0]
    },
    "mount_alignment": {
      "source": "mesh_holes_plus_visual_adjustment",
      "manual_delta_m": [-0.0465, 0.0, 0.0],
      "mount_flange_holes_m": [[0.006, 0.00975, 0.048076], [0.051, 0.00975, 0.048076]],
      "link6_flange_holes_m": [[0.06055, 0.0225, 0.02482], [0.06055, -0.0225, 0.02482]]
    },
    "body": {
      "prim_name": "x5_d435_body",
      "asset_mesh": "assets/x5/meshes/realsense/d435.dae",
      "asset_scale": 1.0,
      "asset_origin": "center",
      "translation": [0.03, 0.036, 0.108],
      "rotation_rpy_deg": [-90.0, 180.0, 0.0],
      "mount_screw_pair": "middle"
    },
    "extrinsics_yaml": "data/calibration/x5_d435_extrinsics_link6_*.yaml",
    "intrinsics_yaml": "data/calibration/x5_d435_intrinsics_*.yaml",
    "color_frame": "x5_d435_color_optical_frame",
    "depth_frame": "x5_d435_depth_optical_frame",
    "color_optical_transform": {
      "source": "d435_body_visual"
    },
    "depth_from_color_transform": {
      "source": "d435_color_to_depth_optical"
    }
  }
}
```

## 5. 验收标准

- 支架装上 X5 后不干涉夹爪开合。
- D435 固定后不晃动，线缆不拉扯腕部。
- Isaac 相机随 `link6` 运动，无漂移。
- RGB 视角中夹爪、桌面、物体相对位置和实物一致。
- 第一版外参复测目标：平移误差小于 `10 mm`，旋转误差小于 `3 deg`。
- 第一版图像目标：物体投影中心误差小于 `10 px`，桌面深度误差在 `10 mm` 量级。

## 6. 风险

- D435 RGB 光心和 depth 光心不同；第一版以 color optical frame 为主。
- Isaac camera 第一版按 pinhole 处理，不模拟 D435 畸变。
- 支架 STL 只代表外观和机械位置，不能代表相机光心。
- D435 和支架会改变真实末端重量；真实臂重力补偿后续单独处理。

## 7. 来源

- https://github.com/Physical-Intelligence-Laboratory/UMI-3D-Hardware
- https://github.com/Physical-Intelligence-Laboratory/UMI-3D-Hardware/tree/main/3d_print_STL/arx
- https://github.com/Physical-Intelligence-Laboratory/UMI-3D-Policy
- https://www.realsenseai.com/products/depth-camera-d435i/
