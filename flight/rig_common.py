"""Camera-rig pieces shared by the offline rig replay (rig_fisheye.py) and the live runtime host (runtime_host/).

Import-safe: no SimulationApp, no argparse. rclpy is imported only when RosOut is constructed.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

from flight.f1_trajectory import body_to_camera_cv


def body_to_camera(yaw_deg: float, pitch_deg: float) -> np.ndarray:
    """OpenCV camera axes in the body (FLU) frame: the forward camera pitched down, then yawed."""
    return R.from_euler("z", yaw_deg, degrees=True).as_matrix() @ body_to_camera_cv(pitch_deg)


class ImuSampler:
    """A noisy IMU (FLU) sampled from the true body motion every few physics steps; one row per sample.

    The gyro comes from attitude differences, because PhysX's own body rate is biased by a few mrad/s, and both
    channels average over the sample period. cfg: continuous-time densities, bias random walks, turn-on sigmas.
    """

    def __init__(self, cfg: dict, physics_hz: float):
        self.every = max(1, round(physics_hz / cfg["rate_hz"]))
        self.dt = self.every / physics_hz
        self.rng = np.random.default_rng(cfg["seed"])
        self.density = np.repeat([cfg["gyro_noise_density"], cfg["accel_noise_density"]], 3)
        self.walk = np.repeat([cfg["gyro_random_walk"], cfg["accel_random_walk"]], 3)
        self.bias = self.rng.normal(size=6) * np.repeat([cfg["gyro_turn_on_sigma"], cfg["accel_turn_on_sigma"]], 3)
        self.prev = None

    def step(self, n: int, q_xyzw, v_world) -> np.ndarray | None:
        """Call after physics step n; returns [gyro rad/s, accel m/s^2] on sample steps."""
        if n % self.every:
            return None
        rot, v, prev = R.from_quat(q_xyzw), np.array(v_world, float), self.prev
        self.prev = rot, v
        if prev is None:
            return None
        turn = (prev[0].inv() * rot).as_rotvec()
        mid = prev[0] * R.from_rotvec(turn / 2)
        clean = np.r_[turn / self.dt, mid.inv().apply((v - prev[1]) / self.dt + [0.0, 0.0, 9.81])]
        self.bias += self.walk * np.sqrt(self.dt) * self.rng.normal(size=6)
        return clean + self.bias + self.density / np.sqrt(self.dt) * self.rng.normal(size=6)


class RosOut:
    """Thin rclpy publisher set; every message is stamped with sim time."""

    def __init__(self, cams: dict, intr: dict, extrinsics: dict, offsets: dict):
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, Imu
        from tf2_msgs.msg import TFMessage

        self.m = {"Clock": Clock, "Imu": Imu, "Image": Image, "CameraInfo": CameraInfo, "Odometry": Odometry,
                  "TFMessage": TFMessage, "TransformStamped": TransformStamped}
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("isaac_fisheye_rig")
        self.clock = self.node.create_publisher(Clock, "/clock", 10)
        self.imu = self.node.create_publisher(Imu, "/imu/data", 400)
        self.odom = self.node.create_publisher(Odometry, "/ground_truth/odom", 50)
        self.tf = self.node.create_publisher(TFMessage, "/tf", 50)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = self.node.create_publisher(TFMessage, "/tf_static", static_qos)
        self.img = {c: self.node.create_publisher(Image, f"/{c}/image_raw", 10) for c in cams}
        self.info = {c: self.node.create_publisher(CameraInfo, f"/{c}/camera_info", 10) for c in cams}
        self.info_msg = {}
        for c in cams:
            ci = CameraInfo()
            ci.header.frame_id = f"{c}_optical"
            ci.width, ci.height = intr["width"], intr["height"]
            ci.distortion_model = intr["model"]
            ci.d = [float(x) for x in intr["d"]]
            fx, fy, cx, cy = intr["fx"], intr["fy"], intr["width"] / 2, intr["height"] / 2
            ci.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            ci.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.info_msg[c] = ci
        tfs = []
        for c, r_bc in extrinsics.items():
            tfs.append(self._tf(0.0, "base_link", f"{c}_optical", offsets[c], R.from_matrix(r_bc).as_quat()))
        self.tf_static.publish(TFMessage(transforms=tfs))

    def _stamp(self, msg, t: float) -> None:
        sec = int(t)
        msg.sec, msg.nanosec = sec, int(round((t - sec) * 1e9))

    def _tf(self, t, parent, child, p, q_xyzw):
        m = self.m["TransformStamped"]()
        self._stamp(m.header.stamp, t)
        m.header.frame_id, m.child_frame_id = parent, child
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in p)
        (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z,
         m.transform.rotation.w) = (float(v) for v in q_xyzw)
        return m

    def publish_clock(self, t: float) -> None:
        c = self.m["Clock"]()
        self._stamp(c.clock, t)
        self.clock.publish(c)

    def publish_imu(self, row) -> None:
        msg = self.m["Imu"]()
        self._stamp(msg.header.stamp, row[0])
        msg.header.frame_id = "base_link"
        msg.orientation_covariance[0] = -1.0  # no orientation estimate
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(v) for v in row[1:4])
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (float(v) for v in row[4:7])
        self.imu.publish(msg)

    def publish_pose(self, t: float, p, q_xyzw, v) -> None:
        self.tf.publish(self.m["TFMessage"](transforms=[self._tf(t, "world", "base_link", p, q_xyzw)]))
        o = self.m["Odometry"]()
        self._stamp(o.header.stamp, t)
        o.header.frame_id, o.child_frame_id = "world", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(x) for x in p)
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = (float(x) for x in q_xyzw)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (float(x) for x in v)  # world frame
        self.odom.publish(o)

    def publish_image(self, cam: str, t: float, rgb: np.ndarray) -> None:
        msg = self.m["Image"]()
        self._stamp(msg.header.stamp, t)
        msg.header.frame_id = f"{cam}_optical"
        msg.height, msg.width = rgb.shape[:2]
        msg.encoding, msg.step = "rgb8", rgb.shape[1] * 3
        msg.data = rgb.tobytes()
        self.img[cam].publish(msg)
        info = self.info_msg[cam]
        info.header.stamp = msg.header.stamp
        self.info[cam].publish(info)

    def close(self) -> None:
        self.node.destroy_node()
        self.rclpy.shutdown()
