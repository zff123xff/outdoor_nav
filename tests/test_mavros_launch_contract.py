"""MAVROS launch argument/parameter regression without ROS or FCU hardware."""
import importlib.util
from pathlib import Path
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "src/robot_launch/robot_launch/bringup/mavros.py"
spec = importlib.util.spec_from_file_location("mavros_bringup", SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MavrosLaunchContract(unittest.TestCase):
    def test_robot_namespaces_and_legacy_root(self):
        for ns in ("robot_1", "robot_2", "fleet/robot_3", ""):
            with self.subTest(ns=ns):
                remaps, config = module._mavros_settings(ns, "/dev/ttyACM0:230400", "")
                prefix = "/" + ns if ns else ""
                base = prefix + "/mavros"
                frame = ns + "/" if ns else ""
                remaps = dict(remaps)
                self.assertEqual(
                    {name: value for name, value in remaps.items() if name.endswith(":__ns")},
                    {name + ":__ns": prefix or "/" for name in
                     ("mavros_node", "mavros_router", "mavros")})
                self.assertNotIn("__ns", remaps)
                self.assertNotIn("__node", remaps)
                self.assertEqual(remaps[base + "/local_position/odom"], base + "/odom")
                self.assertEqual(remaps[base + "/global_position/gp_origin"], base + "/gp_origin")
                self.assertEqual(remaps[base + "/global_position/set_gp_origin"],
                                 base + "/set_gp_origin")
                params = config[base + "/local_position"]["ros__parameters"]
                self.assertEqual(params, {"frame_id": frame + "odom",
                                          "tf.frame_id": frame + "odom",
                                          "tf.child_frame_id": frame + "base_link",
                                          "tf.send": False})
                self.assertEqual(config[prefix + "/mavros_node"]["ros__parameters"]["fcu_url"],
                                 "/dev/ttyACM0:230400")
                self.assertEqual(yaml.safe_load(yaml.safe_dump(config)), config)
                uas = config[base]["ros__parameters"]
                self.assertEqual(uas["map_frame_id"], frame + "map")
                self.assertEqual(uas["odom_frame_id"], frame + "odom")
                self.assertEqual(uas["base_link_frame_id"], frame + "base_link")

    def test_no_hardcoded_robot_frames_in_pluginlist(self):
        data = yaml.safe_load(
            (ROOT / "src/robot_launch/config/mavros_pluginlists.yaml").read_text())
        self.assertNotIn("/**/local_position", data)
        plugins = data["/**"]["ros__parameters"]["plugin_allowlist"]
        self.assertIn("local_position", plugins)
        self.assertIn("global_position", plugins)
        self.assertIn("sys_status", plugins)
        self.assertIn("odometry", plugins)
        self.assertNotIn("vision_speed", plugins)

    def test_external_odom_frame_is_scoped_and_legacy_default_is_preserved(self):
        for frame in ("LOCAL_FRD", "LOCAL_NED"):
            _, config = module._mavros_settings("robot_1", "", "", frame)
            self.assertEqual(config["/robot_1/mavros/odometry"]["ros__parameters"],
                             {"fcu.external_odom_frame": frame})
        _, default = module._mavros_settings("", "", "")
        self.assertEqual(default["/mavros/odometry"]["ros__parameters"],
                         {"fcu.external_odom_frame": "LOCAL_FRD"})
        with self.assertRaises(ValueError):
            module._mavros_settings("robot_1", "", "", "BODY_FRD")

    def test_invalid_namespace(self):
        with self.assertRaises(ValueError):
            module._mavros_settings("robot 1", "", "")


if __name__ == "__main__":
    unittest.main()
