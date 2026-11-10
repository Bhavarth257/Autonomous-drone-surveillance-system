#!/usr/bin/env python3
"""
depth_cloud.py — 3D point cloud of the depth camera, for viewing in RViz.

Thins the depth image the drone already receives and places it in the world
using PX4's position and attitude, so buildings stay still as the drone moves.
Display only: the mission manager has its own depth processing and never reads
this. It does no work unless something subscribes to the cloud.

Subscriptions:
  /follow/depth_cam/depth_image        sensor_msgs/Image (32FC1)
  /fmu/out/vehicle_local_position_v1   px4_msgs/VehicleLocalPosition
  /fmu/out/vehicle_attitude            px4_msgs/VehicleAttitude

Publications:
  /depth_cloud                         sensor_msgs/PointCloud2, frame map, up to 5 Hz
  /tf                                  map -> base_link

Frame map is ENU with the pad at the origin (x east, y north, z up).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField
from tf2_ros import TransformBroadcaster

HFOV_RAD = 1.274                 # depth camera, as in the drone's model.sdf
CAMERA_OFFSET_FRD = (0.12, 0.0, 0.06)
STRIDE = 6                       # use every Nth pixel: about 8,500 points a frame
MIN_RANGE_M, MAX_RANGE_M = 0.3, 18.0
GROUND_M = 0.15                  # drop returns from the ground itself
CLOUD_PERIOD_S = 0.2
TF_PERIOD_S = 0.05

NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])


def rotation_matrix(q):
    """Rotation matrix of a unit quaternion [w, x, y, z]."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quaternion_from_matrix(r):
    """Unit quaternion (x, y, z, w) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0
    y = math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0
    z = math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0
    return (math.copysign(x, r[2, 1] - r[1, 2]), math.copysign(y, r[0, 2] - r[2, 0]),
            math.copysign(z, r[1, 0] - r[0, 1]), w)


def depth_to_world(depth, q, pos_ned):
    """
    ENU world points (N x 3) from a depth image along the optical axis.

    q is PX4's body FRD -> NED attitude [w, x, y, z]; pos_ned the vehicle position.
    """
    height, width = depth.shape
    fx = (width / 2.0) / math.tan(HFOV_RAD / 2.0)
    us, vs = np.meshgrid(np.arange(STRIDE // 2, width, STRIDE), np.arange(STRIDE // 2, height, STRIDE))
    d = depth[vs, us]
    keep = np.isfinite(d) & (d >= MIN_RANGE_M) & (d <= MAX_RANGE_M)
    d, us, vs = d[keep], us[keep], vs[keep]
    frd = np.stack([d, (us - width / 2.0) * d / fx, (vs - height / 2.0) * d / fx], axis=1)
    ned = (rotation_matrix(q) @ (frd + np.array(CAMERA_OFFSET_FRD)).T).T + np.array(pos_ned)
    enu = (NED_TO_ENU @ ned.T).T
    return enu[enu[:, 2] > GROUND_M]


class DepthCloud(Node):
    def __init__(self):
        super().__init__('depth_cloud')
        self.q = None
        self.pos = None
        self.last_cloud = 0.0
        self.tf = TransformBroadcaster(self)
        self.cloud_pub = self.create_publisher(PointCloud2, '/depth_cloud', qos_profile_sensor_data)
        self.create_subscription(Image, '/follow/depth_cam/depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_att,
                                 qos_profile_sensor_data)
        self.create_timer(TF_PERIOD_S, self.publish_tf)

    def on_pos(self, m):
        self.pos = (float(m.x), float(m.y), float(m.z))

    def on_att(self, m):
        self.q = [float(v) for v in m.q]

    def publish_tf(self):
        if self.q is None or self.pos is None:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            (float(v) for v in NED_TO_ENU @ np.array(self.pos))
        x, y, z, w = quaternion_from_matrix(NED_TO_ENU @ rotation_matrix(self.q) @ FRD_TO_FLU)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = x, y, z, w
        self.tf.sendTransform(t)

    def on_depth(self, m):
        now = self.get_clock().now().nanoseconds / 1e9
        if (now - self.last_cloud < CLOUD_PERIOD_S or self.q is None or self.pos is None or
                m.encoding != '32FC1' or self.cloud_pub.get_subscription_count() == 0):
            return
        self.last_cloud = now
        depth = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.width)
        pts = depth_to_world(depth, self.q, self.pos).astype(np.float32)
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = 'map'
        cloud.height, cloud.width = 1, len(pts)
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
        cloud.point_step, cloud.row_step = 12, 12 * len(pts)
        cloud.is_dense = True
        cloud.data = pts.tobytes()
        self.cloud_pub.publish(cloud)


def main():
    rclpy.init()
    node = DepthCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
