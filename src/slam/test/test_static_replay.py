#!/usr/bin/env python3
import math
import threading
import unittest

import rosbag
import rospy
import rostest
from nav_msgs.msg import Path
from tf2_msgs.msg import TFMessage


class StaticReplayTest(unittest.TestCase):
    def test_height_and_scan_stamps(self):
        """用静止录包检查下沉、水平漂移和激光时间戳回归。"""
        with rosbag.Bag(rospy.get_param("~bag")) as bag:
            stamps = {msg.header.stamp.to_nsec() for _, msg, _ in
                      bag.read_messages(topics=["/velodyne_points"])}
            last_imu = max(msg.header.stamp.to_nsec() for _, msg, _ in
                           bag.read_messages(topics=["/imu/data"]))
        end = max(stamp for stamp in stamps if stamp <= last_imu)
        finished = threading.Event()
        tf_finished = threading.Event()
        result = []
        final_tf = []

        def receive(path):
            """拿到覆盖最后一个激光时间戳的完整轨迹后唤醒测试。"""
            if path.header.stamp.to_nsec() == end:
                result.append(path)
                finished.set()

        def receive_tf(message):
            """找出与最后一帧激光同一时刻的底盘 TF。"""
            for transform in message.transforms:
                if (transform.header.stamp.to_nsec() == end and
                        transform.header.frame_id == "map" and transform.child_frame_id == "base_link"):
                    final_tf.append(transform.transform)
                    tf_finished.set()

        sub = rospy.Subscriber("/path", Path, receive, queue_size=1)
        tf_sub = rospy.Subscriber("/tf", TFMessage, receive_tf, queue_size=20)
        self.addCleanup(sub.unregister)
        self.addCleanup(tf_sub.unregister)
        self.assertTrue(finished.wait(75), "轨迹没有覆盖到最后一帧可同步的激光")
        self.assertTrue(tf_finished.wait(3), "缺少最后一帧激光对应的 map 到 base_link 变换")
        path = result[0]
        self.assertGreater(len(path.poses), 280)
        self.assertEqual(path.header.frame_id, "map")
        previous = -1
        for sample in path.poses:
            stamp = sample.header.stamp.to_nsec()
            self.assertIn(stamp, stamps)
            self.assertGreater(stamp, previous)
            previous = stamp
            p = sample.pose.position
            self.assertLess(abs(p.z), 0.02)
            self.assertLess(math.hypot(p.x, p.y), 0.10)
            q = sample.pose.orientation
            self.assertAlmostEqual(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1.0, places=5)
        pose = path.poses[-1].pose
        self.assertEqual(final_tf[0].translation.x, pose.position.x)
        self.assertEqual(final_tf[0].translation.y, pose.position.y)
        self.assertEqual(final_tf[0].translation.z, pose.position.z)
        self.assertEqual(final_tf[0].rotation, pose.orientation)


if __name__ == "__main__":
    rospy.init_node("static_replay_test")
    rostest.rosrun("slam", "static_replay", StaticReplayTest)
