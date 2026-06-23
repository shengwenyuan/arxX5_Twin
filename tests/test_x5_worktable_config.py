import ast
import json
import sys
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "sim" / "x5_worktable" / "config" / "x5_worktable.json"
D435_SCRIPT_PATH = REPO_ROOT / "sim" / "x5_worktable" / "scripts" / "add_x5_d435_sensor.py"


def repo_path(relative):
    return (REPO_ROOT / relative).resolve()


class X5WorktableConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with CONFIG_PATH.open("r", encoding="utf-8") as f:
            cls.config = json.load(f)

    def test_robot_paths_and_joint_names(self):
        robot = self.config["robot"]
        self.assertTrue(repo_path(robot["urdf"]).exists())
        self.assertEqual(repo_path(robot["usd"]).parent, REPO_ROOT / "assets" / "x5" / "usd")
        self.assertEqual(robot["prim_path"], "/World/X5")
        self.assertEqual(robot["arm_joint_names"], [f"joint{i}" for i in range(1, 7)])
        self.assertEqual(robot["gripper_joint_names"], ["joint7", "joint8"])
        self.assertEqual(len(robot["scene_position"]), 3)

    def test_scene_contract(self):
        scene = self.config["scene"]
        self.assertEqual(scene["world_prim"], "/World")
        self.assertTrue(scene["physics_prim"].startswith("/World/"))
        self.assertEqual(repo_path(scene["usd"]).parent, REPO_ROOT / "sim" / "x5_worktable" / "scenes")
        self.assertGreaterEqual(len(scene["objects"]), 1)
        self.assertLessEqual(len(scene["objects"]), 3)

    def test_robot_is_mounted_on_tabletop(self):
        robot = self.config["robot"]
        table = self.config["scene"]["table"]
        table_top = table["position"][2] + table["size"][2] / 2.0
        self.assertAlmostEqual(robot["scene_position"][2], table_top)

    def test_table_has_support_legs(self):
        table = self.config["scene"]["table"]
        self.assertEqual(len(table["leg_size"]), 3)
        self.assertGreater(table["leg_size"][2], 0.0)
        self.assertGreater(table["leg_inset"], 0.0)

    def test_objects_rest_on_or_above_table_top(self):
        scene = self.config["scene"]
        table = scene["table"]
        table_top = table["position"][2] + table["size"][2] / 2.0
        for item in scene["objects"]:
            if item["type"] == "cube":
                bottom = item["position"][2] - item["size"][2] / 2.0
            elif item["type"] == "cylinder":
                bottom = item["position"][2] - item["height"] / 2.0
            else:
                self.fail(f"Unsupported object type in config: {item['type']}")
            self.assertGreaterEqual(bottom + 1e-9, table_top)

    def test_wrist_camera_contract(self):
        wrist_camera = self.config["wrist_camera"]
        self.assertTrue(wrist_camera["enabled"])
        self.assertEqual(wrist_camera["parent_link"], "link6")
        self.assertEqual(wrist_camera["mount_link"], "x5_d435_mount_link")
        self.assertEqual(wrist_camera["color_frame"], "x5_d435_color_optical_frame")
        self.assertEqual(wrist_camera["depth_frame"], "x5_d435_depth_optical_frame")
        self.assertEqual(repo_path(wrist_camera["mount_mesh"]).name, "arx_d435_45mm_4height.STL")
        self.assertTrue(repo_path(wrist_camera["mount_mesh"]).exists())
        self.assertAlmostEqual(wrist_camera["mount_mesh_scale"], 0.001)
        self.assertEqual(wrist_camera["mount_link_transform"]["translation"], [0.0043, 0.0285, -0.023256])
        self.assertEqual(wrist_camera["mount_link_transform"]["rotation_rpy_deg"], [0.0, 0.0, -90.0])
        self.assertEqual(wrist_camera["mount_alignment"]["source"], "mesh_holes_plus_visual_adjustment")
        self.assertEqual(wrist_camera["mount_alignment"]["manual_delta_m"], [-0.0465, 0.0, 0.0])
        self.assertEqual(wrist_camera["mount_alignment"]["mount_flange_holes_m"], [[0.006, 0.00975, 0.048076], [0.051, 0.00975, 0.048076]])
        self.assertEqual(wrist_camera["mount_alignment"]["link6_flange_holes_m"], [[0.06055, 0.0225, 0.02482], [0.06055, -0.0225, 0.02482]])

        for key in ("mount_link_transform", "mount_mesh_transform"):
            self.assertEqual(len(wrist_camera[key]["translation"]), 3)
            self.assertEqual(len(wrist_camera[key]["rotation_rpy_deg"]), 3)

        body = wrist_camera["body"]
        self.assertEqual(body["prim_name"], "x5_d435_body")
        self.assertEqual(body["asset_mesh"], "assets/x5/meshes/realsense/d435.dae")
        self.assertTrue(repo_path(body["asset_mesh"]).exists())
        self.assertEqual(body["asset_origin"], "center")
        self.assertAlmostEqual(body["asset_scale"], 1.0)
        self.assertEqual(body["mount_screw_pair"], "middle")
        self.assertEqual(body["translation"], [0.03, 0.036, 0.108])
        self.assertEqual(body["rotation_rpy_deg"], [-90.0, 180.0, 0.0])

        self.assertEqual(wrist_camera["color_optical_transform"]["source"], "d435_body_visual")
        self.assertEqual(wrist_camera["depth_from_color_transform"]["source"], "d435_color_to_depth_optical")
        sys.path.insert(0, str(REPO_ROOT / "sim" / "x5_worktable" / "scripts"))
        from add_x5_d435_sensor import _resolve_color_optical_transform, _resolve_depth_from_color_transform

        color_transform = _resolve_color_optical_transform(wrist_camera, None)
        self.assertEqual([round(value, 6) for value in color_transform["translation"]], [0.037927, 0.030957, 0.084744])
        self.assertEqual(color_transform["rotation_rpy_deg"], [-90.0, 0.0, -90.0])
        depth_transform = _resolve_depth_from_color_transform(wrist_camera)
        self.assertEqual(depth_transform["translation"], [0.015, 0.0, 0.0])
        self.assertEqual(depth_transform["rotation_rpy_deg"], [0.0, 0.0, 0.0])

        camera = wrist_camera["camera"]
        self.assertEqual(camera["prim_name"], "x5_d435_rgbd_camera")
        self.assertEqual(len(camera["resolution"]), 2)
        self.assertGreater(camera["focal_length_mm"], 0.0)
        self.assertEqual(len(camera["clipping_range"]), 2)

    def test_d435_sensor_script_is_parseable(self):
        self.assertTrue(D435_SCRIPT_PATH.exists())
        ast.parse(D435_SCRIPT_PATH.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
