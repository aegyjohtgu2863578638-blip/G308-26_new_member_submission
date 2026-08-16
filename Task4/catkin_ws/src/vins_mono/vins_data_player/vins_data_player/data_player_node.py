#!/usr/bin/env python3
"""Synthetic camera + IMU data player for offline VINS-Mono verification.

Publishes:
  /cam0/image_raw  (sensor_msgs/Image, mono8, 752x480 @ 20 Hz)
  /imu0            (sensor_msgs/Imu @ 200 Hz)

The sensor follows an analytic circular trajectory around a static scene of
random 3D points. Camera intrinsics match vins_estimator's
config/synthetic/synthetic_config.yaml (pinhole, no distortion, extrinsic = I).
Accelerometer/gyroscope readings include gravity, small biases and white noise.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, Imu

import cv2

# camera model (matches synthetic_config.yaml)
FX, FY, CX, CY = 461.6, 460.3, 363.0, 248.1
W, H = 752, 480

# trajectory parameters
R_CIRCLE = 2.5       # circle radius [m]
W0 = 0.5             # mean angular rate [rad/s]
A1, W1 = 0.35, 0.1   # slow speed oscillation
A2, W2 = 0.35, 0.8   # faster speed oscillation (strong accel excitation
                     # -> scale observability; theta_d stays > 0)
Z0, AZ, WZ, PHZ = 1.5, 0.5, 0.6, 0.7    # vertical bobbing
ROLL_A, ROLL_W = 0.10, 0.7              # roll oscillation
PITCH_A, PITCH_W, PITCH_PH = 0.08, 0.5, 0.3

G = 9.81
ACC_NOISE, GYR_NOISE = 0.01, 0.001
ACC_BIAS = np.array([0.010, -0.005, 0.008])
GYR_BIAS = np.array([3.0e-4, -2.0e-4, 1.5e-4])


def theta(t):
    return W0 * t + A1 * math.sin(W1 * t) + A2 * math.sin(W2 * t)


def theta_d(t):
    return W0 + A1 * W1 * math.cos(W1 * t) + A2 * W2 * math.cos(W2 * t)


def theta_dd(t):
    return -A1 * W1 * W1 * math.sin(W1 * t) - A2 * W2 * W2 * math.sin(W2 * t)


def pose(t):
    """World position [m] and rotation R_wb (world<-body) at time t."""
    th = theta(t)
    p = np.array([R_CIRCLE * math.cos(th),
                  R_CIRCLE * math.sin(th),
                  Z0 + AZ * math.sin(WZ * t + PHZ)])
    # base orientation: camera looks inward (optical axis toward circle center),
    # image "up" along world +z
    x_b = np.array([math.sin(th), -math.cos(th), 0.0])
    y_b = np.array([0.0, 0.0, 1.0])
    z_b = np.array([-math.cos(th), -math.sin(th), 0.0])
    R = np.column_stack([x_b, y_b, z_b])
    # small roll/pitch oscillation on top
    Rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, math.cos(ROLL_A * math.sin(ROLL_W * t)), -math.sin(ROLL_A * math.sin(ROLL_W * t))],
                   [0.0, math.sin(ROLL_A * math.sin(ROLL_W * t)), math.cos(ROLL_A * math.sin(ROLL_W * t))]])
    pt = PITCH_A * math.sin(PITCH_W * t + PITCH_PH)
    Ry = np.array([[math.cos(pt), 0.0, math.sin(pt)],
                   [0.0, 1.0, 0.0],
                   [-math.sin(pt), 0.0, math.cos(pt)]])
    return p, R @ Ry @ Rx


def acc_world(t):
    """Analytic world-frame acceleration of the body."""
    th = theta(t)
    thd = theta_d(t)
    thdd = theta_dd(t)
    ax = -R_CIRCLE * (thdd * math.sin(th) + thd * thd * math.cos(th))
    ay = R_CIRCLE * (thdd * math.cos(th) - thd * thd * math.sin(th))
    az = -AZ * WZ * WZ * math.sin(WZ * t + PHZ)
    return np.array([ax, ay, az])


def omega_body(t):
    """Body-frame angular velocity from numeric differentiation of R_wb."""
    h = 1e-4
    _, R0 = pose(t - h)
    _, R1 = pose(t + h)
    dR = (R1 - R0) / (2.0 * h)
    S = R1.T @ dR            # [omega]_x = R^T dR/dt
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


class DataPlayer(Node):
    def __init__(self):
        super().__init__('vins_data_player')
        self.bridge = CvBridge()
        self.pub_img = self.create_publisher(Image, '/cam0/image_raw', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu0', 100)

        self.scene = self._build_scene()
        self.t_img = 0.0
        self.t_imu = 0.0
        self.t0 = self.get_clock().now()
        self.rng = np.random.default_rng(7)

        self.timer_imu = self.create_timer(0.005, self.imu_tick)   # 200 Hz
        self.timer_img = self.create_timer(0.05, self.img_tick)    # 20 Hz
        self.get_logger().info(
            'vins_data_player started: /cam0/image_raw @20 Hz, /imu0 @200 Hz '
            '(synthetic circular trajectory, radius %.1f m)' % R_CIRCLE)

    def _build_scene(self):
        """Static 3D scene points (world frame), stratified so every angular
        sector has comparable density (no sparse sectors -> stable tracking)."""
        rng = np.random.default_rng(42)
        pts = []
        # interior volume: stratified in angle AND radius -> no angular gaps
        n_ang, n_rad = 40, 18
        for i in range(n_ang):
            ang = (i + rng.uniform(0.0, 1.0)) * (2.0 * math.pi / n_ang)
            for j in range(n_rad):
                rad = 0.6 + (j + rng.uniform(0.0, 1.0)) * (4.0 - 0.6) / n_rad
                pts.append([rad * math.cos(ang), rad * math.sin(ang),
                            rng.uniform(0.2, 3.0)])
        # outer wall: two full rings, 3 deg spacing -> uniform far structure
        for i in range(120):
            ang = i * (2.0 * math.pi / 120) + rng.uniform(-0.01, 0.01)
            pts.append([5.6 * math.cos(ang), 5.6 * math.sin(ang),
                        rng.uniform(0.1, 4.0)])
            pts.append([6.4 * math.cos(ang), 6.4 * math.sin(ang),
                        rng.uniform(0.1, 4.0)])
        # floor: stratified rings
        for i in range(72):
            ang = (i + rng.uniform(0.0, 1.0)) * (2.0 * math.pi / 72)
            for rad in (1.0, 2.5, 4.5, 6.0):
                pts.append([rad * math.cos(ang), rad * math.sin(ang),
                            rng.uniform(0.05, 0.2)])
        return np.array(pts)

    def _stamp(self, t):
        return (self.t0 + Duration(seconds=t)).to_msg()

    def render(self, t):
        p_w, R = pose(t)
        img = np.zeros((H, W), dtype=np.uint8)
        # camera-frame coords: X_c = R_wb^T (X_w - p_w); for row vectors that
        # is (scene - p_w) @ R_wb  (w @ R == R^T w)
        pc = (self.scene - p_w) @ R
        z = pc[:, 2]
        mask = z > 0.4
        xs = FX * pc[mask, 0] / z[mask] + CX
        ys = FY * pc[mask, 1] / z[mask] + CY
        inside = (xs >= 2) & (xs < W - 2) & (ys >= 2) & (ys < H - 2)
        xs, ys = xs[inside].astype(np.int32), ys[inside].astype(np.int32)
        for u, v in zip(xs, ys):
            cv2.circle(img, (int(u), int(v)), 3, 255, -1, cv2.LINE_AA)
        return img

    def img_tick(self):
        img = self.render(self.t_img)
        msg = self.bridge.cv2_to_imgmsg(img, encoding='mono8')
        msg.header.stamp = self._stamp(self.t_img)
        msg.header.frame_id = 'camera'
        self.pub_img.publish(msg)
        self.t_img += 0.05

    def imu_tick(self):
        t = self.t_imu
        p_w, R = pose(t)
        a_w = acc_world(t)
        f_b = R.T @ (a_w - np.array([0.0, 0.0, -G]))
        w_b = omega_body(t)

        msg = Imu()
        msg.header.stamp = self._stamp(t)
        msg.header.frame_id = 'imu0'
        msg.linear_acceleration.x = f_b[0] + ACC_BIAS[0] + self.rng.normal(0.0, ACC_NOISE)
        msg.linear_acceleration.y = f_b[1] + ACC_BIAS[1] + self.rng.normal(0.0, ACC_NOISE)
        msg.linear_acceleration.z = f_b[2] + ACC_BIAS[2] + self.rng.normal(0.0, ACC_NOISE)
        msg.angular_velocity.x = w_b[0] + GYR_BIAS[0] + self.rng.normal(0.0, GYR_NOISE)
        msg.angular_velocity.y = w_b[1] + GYR_BIAS[1] + self.rng.normal(0.0, GYR_NOISE)
        msg.angular_velocity.z = w_b[2] + GYR_BIAS[2] + self.rng.normal(0.0, GYR_NOISE)
        self.pub_imu.publish(msg)
        self.t_imu += 0.005


def main(args=None):
    rclpy.init(args=args)
    node = DataPlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    # SIGINT 时 rclpy 的 signal handler 已触发 context 关闭，
    # 再调 rclpy.shutdown() 会抛 "rcl_shutdown already called"；try_shutdown 幂等
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
