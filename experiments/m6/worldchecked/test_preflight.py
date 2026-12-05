"""Exercise the passive reader with serialized Humble data and no physical worker."""
from functools import partial
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

from experiments.m6.worldchecked import preflight as p


@unittest.skipUnless(importlib.util.find_spec('rosbag2_py'), 'ROS Humble bag writer required')
class PassiveReadinessTest(unittest.TestCase):
    def observation(self, *, collision=False, goal=False, dropout=False, displaced=False):
        import rosbag2_py
        import rclpy
        from rclpy.serialization import serialize_message
        from rosidl_runtime_py.utilities import get_message
        from geometry_msgs.msg import TransformStamped
        from builtin_interfaces.msg import Time
        output = tempfile.TemporaryDirectory()
        self.addCleanup(output.cleanup)
        root = Path(output.name)
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(root/'bag'),storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        classes = {k:get_message(v) for k,v in p.TOPICS.items()}
        for name, kind in p.TOPICS.items():
            writer.create_topic(rosbag2_py.TopicMetadata(name=name,type=kind,serialization_format='cdr'))
        # This is the same callback binding used with rclpy raw=True for each topic.
        rclpy.init(args=[])
        try:
            node = rclpy.create_node('passive_binding_test')
            def pair(topic, payload):
                return topic, payload
            sub = node.create_subscription(classes[p.GOAL], p.GOAL, partial(pair,p.GOAL), 10, raw=True)
            self.assertEqual(sub.callback(b'data'),(p.GOAL,b'data'))
            node.destroy_node()
        finally:
            rclpy.shutdown()
        for i in range(101):
            s = i/20.
            stamp = Time(sec=i//20,nanosec=(i%20)*50_000_000)
            for name, cls in classes.items():
                msg=cls()
                if name==p.GOAL and not (goal and i==10):
                    continue
                if name==p.CONTACT:
                    hit = collision and i==4
                    if dropout and 50<i<75:
                        continue
                    msg.data=json.dumps({'source':'gazebo_contacts','stamp':s,'collision':hit,
                                         'collision_events':int(hit),'coverage_epoch':1,
                                         'pairs':[['amr1','fixture']] if hit else []})
                elif name==p.TRUTH:
                    msg.header.stamp=stamp
                    msg.header.frame_id='world'
                    msg.pose.pose.position.x=5.5 if displaced else 4.
                    msg.pose.pose.position.y=17.
                    msg.pose.pose.orientation.w=1.
                elif name==p.SCAN:
                    msg.header.stamp=stamp
                    msg.header.frame_id='amr1/lidar_link'
                    msg.range_min=.1
                    msg.range_max=10.
                    msg.ranges=[1.]
                elif name=='/tf':
                    for j,(a,b) in enumerate(p.LINKS):
                        tr=TransformStamped()
                        tr.header.stamp=stamp
                        tr.header.frame_id=a
                        tr.child_frame_id=b
                        tr.transform.translation.x=float(j)
                        tr.transform.translation.y=2.*j
                        tr.transform.rotation.w=1.
                        msg.transforms.append(tr)
                elif name=='/clock':
                    msg.clock=stamp
                writer.write(name,serialize_message(msg),int((s+100)*1e9))
        del writer
        return p.measure(root, (1.,2.), p.decoder())

    def test_clear_zero_goal_and_full_coverage(self):
        result=self.observation()
        self.assertTrue(result['clear'], result)
        self.assertEqual(result['goal_count'],0)
        self.assertGreater(result['contact_samples_in_window'], 50)

    def test_first_contact_is_preserved_after_clear_window(self):
        result=self.observation(collision=True)
        self.assertFalse(result['clear'])
        self.assertEqual(result['contact_models'],['fixture'])

    def test_goal_contact_gap_and_displaced_chassis_fail(self):
        for case in ('goal','dropout','displaced'):
            with self.subTest(case=case):
                self.assertFalse(self.observation(**{case:True})['clear'])
