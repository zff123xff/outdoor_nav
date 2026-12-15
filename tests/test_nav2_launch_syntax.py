"""Static regression for launch syntax and TEB topics; no ROS imports needed."""
import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "src/robot_launch/robot_launch/bringup/nav2.py"


class Nav2LaunchSyntax(unittest.TestCase):
    def test_python_sources_compile(self):
        for path in (ROOT / "src/robot_launch").rglob("*.py"):
            with self.subTest(path=str(path)):
                compile(path.read_bytes(), str(path), "exec")

    def test_foxglove_teb_topics(self):
        tree = ast.parse(SOURCE.read_text(), filename=str(SOURCE))
        topics = [
            node.args[0].value
            for node in ast.walk(tree)
            if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "_wl"
            and len(node.args) == 1
            and isinstance(node.args[0], ast.Constant)
        ]
        for topic in (
            "odom", "local_costmap/costmap", "global_path", "plan",
            "teb_global_plan", "teb_local_plan", "teb_poses",
            "teb_markers", "teb_feedback", "goal_pose", "cmd_vel",
        ):
            self.assertEqual(topics.count("/" + topic + "$"), 1, topic)
        for topic in ("received_global_plan", "lookahead_point", "lookahead_collision_arc"):
            self.assertNotIn("/" + topic + "$", topics)


if __name__ == "__main__":
    unittest.main()
