import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from run_mission import drain_terminal_ground_truth, ownership_error, parameter_response, verify_actor_position
from scene import Actor


class DriverTest(unittest.TestCase):
    def test_parameter_read_reconnects_before_dispatch_and_limits_attempts(self):
        node = Mock()
        first, second = Mock(), Mock()
        first.call_async.return_value.done.return_value = False
        node.create_client.side_effect = [first, second]
        with patch.dict(sys.modules, {"rclpy": Mock()}):
            self.assertIs(parameter_response(node, object, "list_parameters", ()),
                          second.call_async.return_value.result.return_value)
            first.call_async.return_value.cancel.assert_called_once()
            self.assertEqual(node.destroy_client.call_count, 2)
            node.create_client.side_effect = [first, first]
            with self.assertRaisesRegex(RuntimeError, "response timeout"):
                parameter_response(node, object, "list_parameters", ())
            self.assertEqual(node.destroy_client.call_count, 4)

    def test_drains_two_new_poses_after_terminal_row_observed(self):
        spin = Mock(side_effect=[35.000, 35.010, 35.012, 35.016, 35.035])
        # A pose after collision but before we noticed it and duplicate callbacks do not count.
        stamps = Mock(side_effect=[34.988, 34.998, 35.008, 35.008, 35.028])
        receipt = drain_terminal_ground_truth(34.996, 35.000, spin, stamps)
        self.assertEqual(receipt["post_terminal_stamps"], [35.008, 35.028])
        self.assertEqual(receipt["ended"], 34.996)

    def test_missing_tail_has_sim_and_wall_limits(self):
        with self.assertRaisesRegex(RuntimeError, "ground_truth timeout"):
            drain_terminal_ground_truth(34.996, 35.000, lambda: 35.504, lambda: 34.988)
        with patch("run_mission.time.monotonic", side_effect=[100., 100., 103.1]):
            with self.assertRaisesRegex(RuntimeError, "latest=34.988"):
                drain_terminal_ground_truth(34.996, 35.000, lambda: 35.000, lambda: 34.988)

    def test_measured_timed_poses_and_removal(self):
        a = Actor((0.5, 0.5, 1.), ((0, 1, 0), (2, 3, 0), (4, 3, 2)), 6.)
        verify_actor_position(a, 2.2, [5.9, 15.0])
        verify_actor_position(a, 6.1, [6.0, 17.0])
        verify_actor_position(a, 6.6, None)
        for t, xy in [(3.0, None), (1.8, [4.,15.]), (2.2,[5.5,15.6]), (6.7, [6.,17.])]:
            with self.assertRaises(RuntimeError):
                verify_actor_position(a, t, xy)

    def test_competing_command_or_goal_owner(self):
        def node(name, ns):
            return SimpleNamespace(node_name=name, node_namespace=ns)
        pubs = {"/amr1/cmd_vel":[node("dwa_planner", "/amr1")],
                "/amr1/goal_pose":[node("m2_mission_driver", "/")]}
        n = SimpleNamespace(get_publishers_info_by_topic=pubs.get)
        self.assertIsNone(ownership_error(n, "b0"))
        self.assertIsNotNone(ownership_error(n, "b1"))
        pubs["/amr1/cmd_vel"] = [node("cmd_arbiter", "/amr1")]
        self.assertIsNone(ownership_error(n, "b1"))
        pubs["/amr1/goal_pose"].append(node("other", "/amr1"))
        self.assertIsNotNone(ownership_error(n, "b1"))

    def test_describe_and_no_test_outcomes(self):
        driver = str(Path(__file__).with_name("run_mission.py"))
        out = subprocess.check_output([sys.executable, driver, "train-blockage", "--describe"], text=True)
        self.assertEqual(json.loads(out)["spawn_world"], [49.5, 8.0])
        with tempfile.TemporaryDirectory() as d:
            target = Path(d) / "still-closed"
            result = subprocess.run([sys.executable, driver, "test-blockage", "--out", str(target)],
                                    capture_output=True, text=True)
            self.assertIn("reserved", result.stderr)
            self.assertFalse(target.exists())
