#!/usr/bin/env python3
"""A2-W 何塞 JT128（竖装）点云 -> 2D /scan 转换节点。

实测几何（2026-12-11 真机标定，勿凭直觉改）:
    - 点云 /utlidar/cloud_livox_mid360, frame_id=hesai_lidar, 26B/点
      (x,y,z,intensity float32, ring uint16, timestamp float64), ~8.3 万点/帧
    - 自转轴 = 发布系 z 轴（每 ring 相对 z 仰角 std=0.00°，方位一帧扫满 360°）
    - 竖装: 重力方向在发布系 ≈ (-0.06, +0.99, -0.12)，即 +y 朝上、自转轴水平
      -> 扫描扇面是竖直面；调平系里远距离回波集中在方位约 -93°±35°，
      全象限只有约 [-180°, -30°] 有带内数据，其余方位被机身遮挡（几何决定，
      不随机器人转动变化，因为 /scan 发布在雷达锚定的调平系里）
    - 雷达 IMU /utlidar/imu_livox_mid360 ~203Hz，静止重力方向与点云 RANSAC
      地面法向交叉验证 <1°，可信

管线:
    点云 --重力低通--> 调平旋转 R(把重力方向旋到 +z，不引入额外 yaw)
         --高度带 [min_height, max_height]--> 方位分 bin 取最近 --> LaserScan
    /scan 的 frame_id = level_frame（z 朝上的调平系）。
    节点以相同 stamp 广播两条 TF（都直接挂 base_link 下，无需静态 TF 节点）:
      base_link -> level_frame   纯 yaw 安装角 mount_yaw（/scan 与 AMCL 用；
                                 调平已体现在 /scan 数值里，这里再混 roll/pitch
                                 会二次旋转，把扫描立起来）
      base_link -> 点云frame     Yaw(mount_yaw) @ R（原始点云 RViz 显示用，
                                 竖装扇面立着显示，随姿态在线更新）
    mount_yaw 是绕重力轴的安装角，传感器推不出来：扇面远距方向（雷达 +z）
    朝机器人前方时约 +93°（标定值见 launch）。若扫描相对机器人整体偏转，
    改 launch 里的 LIDAR_YAW 即可。

与 pointcloud_to_laserscan 的差异（A2-W 必需）:
    - 竖装必须先调平再切高度带，否则带是斜的/竖的，地面直接漏进来
    - stamp 用本机时钟 now - stamp_back_sec（机载时钟域不同步，Nav2 会丢帧）
    - 逐点循环改 numpy 向量化（8 万点/帧 @ 10Hz）
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from tf2_ros import TransformBroadcaster


def _skew(v):
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def _level_rotation(up):
    """把重力方向 up 旋到 +z 的最小旋转: R @ up = z。不引入绕 z 的额外旋转。"""
    up = up / np.linalg.norm(up)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(up, z)
    s = float(np.linalg.norm(v))
    c = float(up @ z)
    if s < 1e-9:
        return np.eye(3) if c > 0.0 else np.diag([1.0, -1.0, -1.0])
    vx = _skew(v)
    return np.eye(3) + vx + vx @ vx * ((1.0 - c) / (s * s))


def _yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _mat_to_quat(m):
    """旋转矩阵 -> 四元数 [x, y, z, w]。"""
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif (m[0, 0] > m[1, 1]) and (m[0, 0] > m[2, 2]):
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


class LivoxScan(Node):

    def __init__(self):
        super().__init__('livox_scan')
        self.declare_parameter('lidar_topic', '/utlidar/cloud_livox_mid360')
        self.declare_parameter('imu_topic', '/utlidar/imu_livox_mid360')
        self.declare_parameter('use_imu_level', True)
        self.declare_parameter('imu_alpha', 0.02)
        self.declare_parameter('level_frame', 'hesai_level')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('mount_yaw', 0.0)
        self.declare_parameter('publish_cloud_tf', True)
        self.declare_parameter('stamp_back_sec', 0.1)
        self.declare_parameter('min_height', -0.15)
        self.declare_parameter('max_height', 0.35)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', math.pi / 360.0)
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('range_min', 0.55)
        self.declare_parameter('range_max', 12.0)
        self.declare_parameter('use_inf', True)
        self.declare_parameter('inf_epsilon', 1.0)

        gp = self.get_parameter
        self.lidar_topic = gp('lidar_topic').value
        self.imu_topic = gp('imu_topic').value
        self.use_imu_level = bool(gp('use_imu_level').value)
        self.imu_alpha = float(gp('imu_alpha').value)
        self.level_frame = gp('level_frame').value
        self.base_frame = gp('base_frame').value
        self.mount_yaw = float(gp('mount_yaw').value)
        self.publish_cloud_tf = bool(gp('publish_cloud_tf').value)
        self.stamp_back_sec = float(gp('stamp_back_sec').value)
        self.min_height = float(gp('min_height').value)
        self.max_height = float(gp('max_height').value)
        self.angle_min = float(gp('angle_min').value)
        self.angle_max = float(gp('angle_max').value)
        self.angle_increment = float(gp('angle_increment').value)
        self.scan_time = float(gp('scan_time').value)
        self.range_min = float(gp('range_min').value)
        self.range_max = float(gp('range_max').value)
        self.use_inf = bool(gp('use_inf').value)
        self.inf_epsilon = float(gp('inf_epsilon').value)

        self._up = None          # 低通后的重力方向（雷达系）
        self._imu_n = 0
        self._imu_warned = False

        self._stat_t = self.get_clock().now()
        self._n_in = 0
        self._n_out = 0
        self._filled_sum = 0
        self._band_sum = 0
        self._pts_sum = 0

        cloud_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2,
                               reliability=ReliabilityPolicy.BEST_EFFORT)
        imu_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=20,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.use_imu_level:
            self.create_subscription(Imu, self.imu_topic, self._imu_cb, imu_qos)
        self.create_subscription(PointCloud2, self.lidar_topic,
                                 self._cloud_cb, cloud_qos)
        self._tf_bc = TransformBroadcaster(self)
        self._pub = self.create_publisher(LaserScan, 'scan', 1)

        scan_frame = self.level_frame if self.use_imu_level else '点云原生frame'
        self.get_logger().info(
            f'{self.lidar_topic} -> /scan (frame: {scan_frame}) | '
            f'高度带 [{self.min_height}, {self.max_height}] m | '
            f'扇区 [{math.degrees(self.angle_min):.0f}, '
            f'{math.degrees(self.angle_max):.0f}]° | '
            f'{"IMU调平开启" if self.use_imu_level else "IMU调平关闭"} | '
            f'安装yaw {math.degrees(self.mount_yaw):.0f}°')

    def _imu_cb(self, msg):
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                      msg.linear_acceleration.z], dtype=np.float64)
        n = float(np.linalg.norm(a))
        # 只收静止重力主导的样本，避免把线加速度当重力
        if not (7.5 < n < 11.5):
            return
        up = a / n
        if self._up is None:
            self._up = up
        else:
            al = self.imu_alpha
            self._up = (1.0 - al) * self._up + al * up
            self._up /= np.linalg.norm(self._up)
        self._imu_n += 1

    def _cloud_cb(self, msg):
        self._n_in += 1
        if self.use_imu_level and self._imu_n < 15:
            if not self._imu_warned:
                self._imu_warned = True
                self.get_logger().warning(
                    f'等待 {self.imu_topic} 重力估计（竖装必须先调平，'
                    '否则高度带是斜的，地面会直接漏进来）...')
            return

        R = _level_rotation(self._up) if self.use_imu_level else np.eye(3)

        fields = {f.name: f.offset for f in msg.fields}
        step = msg.point_step
        n_pts = len(msg.data) // step
        dt = np.dtype({'names': ['x', 'y', 'z'],
                       'formats': [np.float32] * 3,
                       'offsets': [fields['x'], fields['y'], fields['z']],
                       'itemsize': step})
        raw = np.frombuffer(bytes(msg.data), dtype=dt, count=n_pts)
        P = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(np.float64)
        P = P[np.isfinite(P).all(axis=1)]
        if P.shape[0] == 0:
            return

        Pl = P @ R.T                      # 调平系: z 朝上
        x, y, z = Pl[:, 0], Pl[:, 1], Pl[:, 2]
        r = np.hypot(x, y)
        az = np.arctan2(y, x)

        sel = ((z >= self.min_height) & (z <= self.max_height) &
               (r >= self.range_min) & (r <= self.range_max))
        full = (self.angle_min <= -math.pi + 1e-6 and
                self.angle_max >= math.pi - 1e-6)
        if not full:
            sel &= (az >= self.angle_min) & (az <= self.angle_max)
        self._band_sum += int(sel.sum())
        self._pts_sum += int(P.shape[0])

        n_bins = max(1, int(round(
            (self.angle_max - self.angle_min) / self.angle_increment)))
        if self.use_inf:
            ranges = np.full(n_bins, float('inf'))
        else:
            ranges = np.full(n_bins, self.range_max + self.inf_epsilon)
        if sel.any():
            idx = np.floor(
                (az[sel] - self.angle_min) / self.angle_increment).astype(np.int64)
            np.clip(idx, 0, n_bins - 1, out=idx)
            np.minimum.at(ranges, idx, r[sel])

        stamp = (self.get_clock().now() -
                 Duration(seconds=self.stamp_back_sec)).to_msg()

        if self.use_imu_level:
            tfs = []
            # 1) base_link -> level_frame: 纯 yaw 安装角（/scan 与 AMCL 用）
            t1 = TransformStamped()
            t1.header.stamp = stamp
            t1.header.frame_id = self.base_frame
            t1.child_frame_id = self.level_frame
            t1.transform.rotation.z = math.sin(self.mount_yaw / 2.0)
            t1.transform.rotation.w = math.cos(self.mount_yaw / 2.0)
            tfs.append(t1)
            # 2) base_link -> 点云frame: Yaw(mount_yaw) @ R，仅供原始点云在
            #    RViz 里立着显示，随姿态在线更新
            if self.publish_cloud_tf:
                t2 = TransformStamped()
                t2.header.stamp = stamp
                t2.header.frame_id = self.base_frame
                t2.child_frame_id = msg.header.frame_id
                q = _mat_to_quat(_yaw_matrix(self.mount_yaw) @ R)
                t2.transform.rotation.x = float(q[0])
                t2.transform.rotation.y = float(q[1])
                t2.transform.rotation.z = float(q[2])
                t2.transform.rotation.w = float(q[3])
                tfs.append(t2)
            self._tf_bc.sendTransform(tfs)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = (self.level_frame if self.use_imu_level
                                else msg.header.frame_id)
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = self.scan_time / n_bins
        scan.scan_time = self.scan_time
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.astype(np.float32).tolist()
        self._pub.publish(scan)
        self._n_out += 1
        self._filled_sum += int(np.isfinite(ranges).sum())
        self._stats(n_bins)

    def _stats(self, n_bins):
        now = self.get_clock().now()
        dt = (now - self._stat_t).nanoseconds * 1e-9
        if dt < 10.0:
            return
        band = 100.0 * self._band_sum / max(1, self._pts_sum)
        filled = 100.0 * self._filled_sum / max(1, self._n_out * n_bins)
        self.get_logger().info(
            f'点云 {self._n_in / dt:.1f} Hz -> /scan {self._n_out / dt:.1f} Hz | '
            f'带内点 {band:.1f}% | bin 填充 {filled:.0f}%')
        self._stat_t = now
        self._n_in = 0
        self._n_out = 0
        self._filled_sum = 0
        self._band_sum = 0
        self._pts_sum = 0


def main(args=None):
    rclpy.init(args=args)
    node = LivoxScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
