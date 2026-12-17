"""Source-level regression for rclpy.Node's read-only handle property."""
import ast
from pathlib import Path
import unittest


class ManagerNodeAttributes(unittest.TestCase):
    def test_no_shadowing_node_handle(self):
        path = Path(__file__).resolve().parents[1] / 'scripts' / 'robot_manager.py'
        tree = ast.parse(path.read_text())
        manager = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Manager')
        attrs = [n.attr for n in ast.walk(manager)
                 if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
                 and n.value.id == 'self']
        self.assertNotIn('handle', attrs)
        self.assertIn('_goal_handle', attrs)


if __name__ == '__main__':
    unittest.main()
