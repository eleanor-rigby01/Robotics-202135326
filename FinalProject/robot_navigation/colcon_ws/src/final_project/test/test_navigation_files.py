"""Check the submitted workspace without launching ROS or driving the robot."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parents[1]


def load_config(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


class TestNavigationFiles(unittest.TestCase):
    def test_robot_frames(self):
        robot = ET.parse(PACKAGE / "urdf/pcb_robot.urdf")
        frames = {
            joint.find("child").get("link"): joint.find("parent").get("link")
            for joint in robot.findall("joint") if joint.get("type") == "fixed"
        }
        self.assertEqual(frames["base_link"], "base_footprint")
        self.assertEqual(frames["base_scan"], "base_link")

    def test_narrow_map(self):
        folder = WORKSPACE / "map"
        meta = load_config(folder / "narrow_map.yaml")
        self.assertGreater(meta["resolution"], 0)
        self.assertEqual(len(meta["origin"]), 3)
        image = folder / meta["image"]
        self.assertTrue(image.read_bytes().startswith(b"P5"))

    def test_rviz_and_amcl(self):
        view = load_config(WORKSPACE / "rviz/final_config.rviz")
        manager = view["Visualization Manager"]
        nav = load_config(PACKAGE / "config/nav2_params.yaml")
        amcl = nav["amcl"]["ros__parameters"]
        frame = manager["Global Options"]["Fixed Frame"]
        self.assertEqual(frame, amcl["global_frame_id"])
        topics = {
            display["Topic"]["Value"] for display in manager["Displays"]
            if display["Enabled"] and "Topic" in display
        }
        self.assertIn("/" + amcl["scan_topic"].lstrip("/"), topics)
        self.assertIn("/map", topics)
        self.assertIn("/plan", topics)

    def test_round_robin_recovery(self):
        submitted = WORKSPACE / "behavior_trees/nav_to.xml"
        active = WORKSPACE / "src/11_bt/behaviors_tree/edit/nav_to.xml"
        self.assertEqual(ET.tostring(ET.parse(submitted).getroot()),
                         ET.tostring(ET.parse(active).getroot()))
        tree = ET.parse(active).find(".//RoundRobin[@name='RecoveryActions']")
        self.assertIsNotNone(tree)
        self.assertEqual(tree[-1].tag, "Sequence")
        self.assertEqual([node.tag for node in tree[-1]], [
            "ReinitializeGlobalLocalization", "Spin", "Wait",
            "ClearEntireCostmap", "ClearEntireCostmap",
        ])
