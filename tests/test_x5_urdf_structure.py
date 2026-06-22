import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = REPO_ROOT / "assets" / "x5" / "urdf" / "x5_2023_real_mesh.urdf"


class X5UrdfStructureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(URDF_PATH).getroot()
        cls.joints = {joint.attrib["name"]: joint for joint in cls.root.findall("joint")}

    def test_robot_name(self):
        self.assertEqual(self.root.attrib["name"], "x5_2023")

    def test_expected_joint_names_and_types(self):
        expected_types = {
            "joint1": "revolute",
            "joint2": "revolute",
            "joint3": "revolute",
            "joint4": "revolute",
            "joint5": "revolute",
            "joint6": "revolute",
            "joint7": "prismatic",
            "joint8": "prismatic",
        }
        self.assertEqual(set(self.joints), set(expected_types))
        for name, expected_type in expected_types.items():
            self.assertEqual(self.joints[name].attrib["type"], expected_type)

    def test_arm_joint_chain(self):
        expected_chain = [
            ("joint1", "base_link", "link1"),
            ("joint2", "link1", "link2"),
            ("joint3", "link2", "link3"),
            ("joint4", "link3", "link4"),
            ("joint5", "link4", "link5"),
            ("joint6", "link5", "link6"),
        ]
        for joint_name, parent, child in expected_chain:
            joint = self.joints[joint_name]
            self.assertEqual(joint.find("parent").attrib["link"], parent)
            self.assertEqual(joint.find("child").attrib["link"], child)

    def test_gripper_axes_and_limits_are_symmetric(self):
        joint7 = self.joints["joint7"]
        joint8 = self.joints["joint8"]
        self.assertEqual(joint7.find("axis").attrib["xyz"], "0 1 0")
        self.assertEqual(joint8.find("axis").attrib["xyz"], "0 -1 0")
        for joint in (joint7, joint8):
            limit = joint.find("limit").attrib
            self.assertEqual(float(limit["lower"]), 0.0)
            self.assertAlmostEqual(float(limit["upper"]), 0.044)

    def test_mesh_paths_are_absolute_file_urls_and_exist(self):
        meshes = self.root.findall(".//mesh")
        self.assertGreaterEqual(len(meshes), 8)
        for mesh in meshes:
            filename = mesh.attrib["filename"]
            self.assertTrue(filename.startswith("file://"), filename)
            mesh_path = Path(filename.removeprefix("file://"))
            self.assertTrue(mesh_path.is_absolute(), mesh_path)
            self.assertTrue(mesh_path.exists(), mesh_path)


if __name__ == "__main__":
    unittest.main()
