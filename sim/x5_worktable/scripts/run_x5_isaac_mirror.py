#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys

from x5_worktable_common import REPO_ROOT, load_config, repo_path


def parse_args():
    parser = argparse.ArgumentParser(description="Run the read-only X5 /arm_status mirror inside Isaac Sim.")
    parser.add_argument("--config", default=None, help="Path to x5_worktable.json")
    parser.add_argument("--headless", action="store_true", help="Run Isaac without the GUI")
    parser.add_argument("--max-steps", type=int, default=0, help="Stop after this many Isaac steps; 0 means run forever")
    return parser.parse_known_args()


def main() -> int:
    args, ros_args = parse_args()
    config = load_config(args.config)
    scene_cfg = config["scene"]
    robot_cfg = config["robot"]
    scene_usd = repo_path(scene_cfg["usd"])
    if not scene_usd.exists():
        raise FileNotFoundError(f"Scene USD does not exist: {scene_usd}. Run create_x5_worktable_scene.py first.")

    bridge_src = REPO_ROOT / "ros2_ws" / "src" / "x5_isaac_bridge"
    if str(bridge_src) not in sys.path:
        sys.path.insert(0, str(bridge_src))

    from isaacsim import SimulationApp

    app = SimulationApp({"renderer": "RaytracedLighting", "headless": bool(args.headless)})
    node = None
    rclpy = None
    sim = None
    try:
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.utils import extensions, stage as stage_utils

        extensions.enable_extension("isaacsim.ros2.bridge")
        app.update()
        if not stage_utils.open_stage(str(scene_usd)):
            raise RuntimeError(f"Failed to open scene USD: {scene_usd}")
        app.update()

        sim = SimulationContext(stage_units_in_meters=float(scene_cfg.get("stage_units_in_meters", 1.0)))
        sim.initialize_physics()
        sim.play()

        from x5_isaac_bridge.ros_mirror_node import import_ros_dependencies, make_node_class

        rclpy, Node, RobotStatus = import_ros_dependencies()
        rclpy.init(args=ros_args if ros_args else None)
        node_cls = make_node_class(
            Node,
            RobotStatus,
            default_backend="isaac",
            default_robot_prim_path=robot_cfg["prim_path"],
            default_joint_names=tuple(robot_cfg["arm_joint_names"]),
        )
        node = node_cls()

        steps = 0
        while app.is_running():
            rclpy.spin_once(node, timeout_sec=0.0)
            sim.step(render=not args.headless)
            steps += 1
            if args.max_steps and steps >= args.max_steps:
                break
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()
        if sim is not None:
            sim.stop()
        app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
