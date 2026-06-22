import json
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "sim" / "x5_worktable" / "config" / "x5_worktable.json"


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


if __name__ == "__main__":
    unittest.main()
