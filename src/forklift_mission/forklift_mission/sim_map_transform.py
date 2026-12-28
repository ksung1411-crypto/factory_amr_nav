"""Align Gazebo forklift odometry with the factory map using simulated model poses."""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def yaw(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2),
    )


class SimMapTransform(Node):
    def __init__(self):
        super().__init__('sim_map_transform')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.poses = deque(maxlen=25)
        self.last_stamp = None
        self.gz = GzNode()
        options = SubscribeOptions()
        options.msgs_per_sec = 30
        if not self.gz.subscribe(Pose_V, '/world/factory/dynamic_pose/info', self.on_poses, options):
            raise RuntimeError('Cannot subscribe to Gazebo factory model poses')
        # Forward each new odometry timestamp promptly. Keep the TF stamp
        # tied to odometry so a delayed sample never advertises future data.
        self.create_timer(0.02, self.publish_transform)

    def on_poses(self, message):
        for pose in message.pose:
            if pose.name == 'forklift':
                stamp = message.header.stamp
                self.poses.append((stamp.sec * 1_000_000_000 + stamp.nsec,
                                   pose.position.x, pose.position.y, yaw(pose.orientation)))
                return

    def publish_transform(self):
        try:
            latest = self.buffer.lookup_transform('odom', 'base_footprint', Time())
            latest_stamp = Time.from_msg(latest.header.stamp).nanoseconds
            sample = next(
                (pose for pose in reversed(self.poses.copy()) if pose[0] <= latest_stamp),
                None,
            )
            if sample is None or latest_stamp - sample[0] > 200_000_000:
                return
            if self.last_stamp == latest_stamp:
                return
            stamp, map_x, map_y, map_yaw = sample
            odom = self.buffer.lookup_transform(
                'odom', 'base_footprint', Time(nanoseconds=stamp)).transform
        except TransformException:
            return

        # World and map use the same origin. Compose the correction using poses
        # from the same simulation time so wheel slip does not shift the map pose.
        angle = map_yaw - yaw(odom.rotation)
        c, s = math.cos(angle), math.sin(angle)
        x, y = odom.translation.x, odom.translation.y
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.header.stamp = latest.header.stamp
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = map_x - c * x + s * y
        transform.transform.translation.y = map_y - s * x - c * y
        transform.transform.rotation.z = math.sin(angle / 2.0)
        transform.transform.rotation.w = math.cos(angle / 2.0)
        self.broadcaster.sendTransform(transform)
        self.last_stamp = latest_stamp


def main():
    rclpy.init()
    node = SimMapTransform()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
