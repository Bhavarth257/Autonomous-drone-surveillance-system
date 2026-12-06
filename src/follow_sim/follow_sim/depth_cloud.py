#!/usr/bin/env python3
"""
depth_cloud.py — 3D point cloud of the depth camera, for viewing in RViz.

Thins the depth image the drone already receives and places it in the world
using PX4's position and attitude (and the gimbal's, when the camera is on
it), so buildings stay still as the drone moves. Works on the simulator and on
a RealSense alike: intrinsics from camera_info, 32FC1 metres or 16UC1 mm.
Display only: the mission manager has its own depth processing and never reads
this. It does no work unless something subscribes to the cloud.

Subscriptions:
  <depth_topic>, <depth_info_topic>    sensor_msgs/Image (32FC1 / 16UC1), CameraInfo
  /fmu/out/vehicle_local_position_v1   px4_msgs/VehicleLocalPosition
  /fmu/out/vehicle_attitude            px4_msgs/VehicleAttitude
  /fmu/out/gimbal_device_attitude_status  px4_msgs/GimbalDeviceAttitudeStatus (gimbal mount)

Publications:
  /depth_cloud                         sensor_msgs/PointCloud2, frame map, up to 5 Hz
  /tf                                  map -> base_link

Frame map is ENU with the pad at the origin (x east, y north, z up).
"""
import array
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import GimbalDeviceAttitudeStatus, VehicleAttitude, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import TransformBroadcaster

STRIDE = 6                       # use every Nth pixel
MIN_RANGE_M = 0.3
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


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def quat_yaw(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def camera_pose(vehicle_pos, vehicle_q, gimbal_q, on_gimbal, yaw_in_vehicle_frame, offset_frd):
    """Camera position (NED) and camera FRD -> NED attitude, as in follow_mission's camera_model."""
    pos = np.asarray(vehicle_pos) + rotation_matrix(vehicle_q) @ np.asarray(offset_frd, dtype=float)
    if not on_gimbal:
        return pos, list(vehicle_q)
    if yaw_in_vehicle_frame:
        h = quat_yaw(vehicle_q) / 2.0
        return pos, quat_mul([math.cos(h), 0.0, 0.0, math.sin(h)], gimbal_q)
    return pos, list(gimbal_q)


def decode_depth(msg_data, height, width, step, encoding, scale_16u=0.001):
    """Depth image in metres (float32, NaN = no return), or None for an unknown encoding."""
    if encoding == '32FC1':
        rows = np.frombuffer(msg_data, dtype=np.uint8).reshape(height, step)[:, :width * 4]
        return rows.copy().view(np.float32).reshape(height, width)
    if encoding in ('16UC1', 'mono16'):
        rows = np.frombuffer(msg_data, dtype=np.uint8).reshape(height, step)[:, :width * 2]
        raw = rows.copy().view(np.uint16).reshape(height, width)
        depth = raw.astype(np.float32) * scale_16u
        depth[raw == 0] = np.nan
        return depth
    return None


def depth_to_world(depth, q_cam, cam_pos_ned, cam, max_range=10.0):
    """
    ENU world points (N x 3) from a depth image along the optical axis.

    q_cam is the camera FRD -> NED attitude [w, x, y, z] (x optical axis, y
    right, z down); cam_pos_ned the camera position; cam = (fx, fy, cx, cy).
    """
    height, width = depth.shape
    fx, fy, cx, cy = cam
    us, vs = np.meshgrid(np.arange(STRIDE // 2, width, STRIDE), np.arange(STRIDE // 2, height, STRIDE))
    d = depth[vs, us]
    keep = np.isfinite(d) & (d >= MIN_RANGE_M) & (d <= max_range)
    d, us, vs = d[keep], us[keep], vs[keep]
    frd = np.stack([d, (us - cx) * d / fx, (vs - cy) * d / fy], axis=1)
    ned = (rotation_matrix(q_cam) @ frd.T).T + np.asarray(cam_pos_ned)
    enu = (NED_TO_ENU @ ned.T).T
    return enu[enu[:, 2] > GROUND_M]


class DepthCloud(Node):
    def __init__(self):
        super().__init__('depth_cloud')
        p = self.declare_parameter
        depth_topic = p('depth_topic', '/follow/tracking_cam/depth_image').value
        info_topic = p('depth_info_topic', '/follow/tracking_cam/camera_info').value
        self.on_gimbal = p('depth_mount', 'gimbal').value == 'gimbal'
        self.yaw_in_vehicle_frame = p('gimbal_yaw_in_vehicle_frame', False).value
        self.offset = list(p('camera_offset_frd', [0.0, 0.0, 0.14]).value)
        self.max_range = p('depth_max_range_m', 10.0).value
        self.scale_16u = p('depth_scale_16u', 0.001).value
        self.q = None
        self.pos = None
        self.gimbal_q = None
        self.cam = None
        self.last_cloud = 0.0
        self.tf = TransformBroadcaster(self)
        self.cloud_pub = self.create_publisher(PointCloud2, '/depth_cloud', qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(GimbalDeviceAttitudeStatus, '/fmu/out/gimbal_device_attitude_status',
                                 self.on_gimbal_status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_att,
                                 qos_profile_sensor_data)
        self.create_timer(TF_PERIOD_S, self.publish_tf)

    def on_pos(self, m):
        self.pos = (float(m.x), float(m.y), float(m.z))

    def on_att(self, m):
        self.q = [float(v) for v in m.q]

    def on_gimbal_status(self, m):
        self.gimbal_q = [float(v) for v in m.q]

    def on_info(self, m):
        if m.k[0] > 0 and m.k[4] > 0:
            self.cam = (float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5]))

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
        if (now - self.last_cloud < CLOUD_PERIOD_S or self.q is None or self.pos is None or self.cam is None
                or (self.on_gimbal and self.gimbal_q is None) or self.cloud_pub.get_subscription_count() == 0):
            return
        depth = decode_depth(m.data, m.height, m.width, m.step, m.encoding, self.scale_16u)
        if depth is None:
            self.get_logger().warn(f'depth encoding {m.encoding}: need 32FC1 or 16UC1', throttle_duration_sec=10.0)
            return
        self.last_cloud = now
        cam_pos, q_cam = camera_pose(self.pos, self.q, self.gimbal_q, self.on_gimbal, self.yaw_in_vehicle_frame,
                                     self.offset)
        pts = depth_to_world(depth, q_cam, cam_pos, self.cam, self.max_range).astype(np.float32)
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = 'map'
        cloud.height, cloud.width = 1, len(pts)
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
        cloud.point_step, cloud.row_step = 12, 12 * len(pts)
        cloud.is_dense = True
        # array.array, not bytes: ROS 2 Humble's message setter checks a bytes
        # value element by element in Python.
        cloud.data = array.array('B', pts.tobytes())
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
