#!/usr/bin/env python3
"""
Go2 真机里程计 TF 桥接节点。

订阅雷达模块 LIO 里程计 /utlidar/robot_odom (nav_msgs/Odometry, odom->base_link)，
广播 TF：

  1. odom -> base_link        原始 6DOF 位姿（含 roll/pitch），供 RViz 机器人模型显示
  2. odom -> base_link_level  水平化虚拟坐标系（保留 x/y/z/yaw，roll/pitch 置零），
                              作为 pointcloud_to_laserscan 的 target_frame，
                              使 2D 切片平面始终与地面平行：
                              机器狗行走时机身俯仰不会让地面点混入 /scan。

TF 时间戳统一重打为本机时钟：robot_odom 的 stamp 属狗主控时钟域，与笔记本时钟
不同步时，AMCL/Nav2/RViz 用本机 now() 查 TF 会报 "Transform data too old"。
位姿值不变、仅重打 stamp（150Hz 高频下与采样时刻偏差仅数 ms）；下游 livox_scan
的 /scan stamp 也统一到本机时钟，全链路（TF/scan/AMCL/Nav2）同源自洽。
（狗时钟现已用 sync_dog_clock.py 对齐，但重打 stamp 仍保留：狗重启后 RTC
可能再次漂移，由本节点保证 Nav2 始终拿到同源时间戳。）
"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTfBridge(Node):

    def __init__(self):
        super().__init__('odom_tf_bridge')

        self.declare_parameter('odom_topic', '/utlidar/robot_odom')
        # 数据源选择：
        #   'robot_odom'  Go2：雷达 LIO 发布的 nav_msgs/Odometry
        #   'sport_state' A2-W：机载不发布任何 odom 话题（/utlidar/robot_odom、
        #                 /uslam/*/odom 均无发布者），改从 /sportmodestate
        #                 (unitree_go/SportModeState, ~300Hz) 取 position +
        #                 imu_state.quaternion 自行拼装 Odometry
        self.declare_parameter('odom_source', 'robot_odom')
        self.declare_parameter('sport_state_topic', '/sportmodestate')
        # 去俯仰虚拟坐标系名（pointcloud_to_laserscan 的 target_frame 应与其一致）
        self.declare_parameter('level_frame', 'base_link_level')
        self.declare_parameter('publish_level_frame', True)
        # 发布本机时钟重打版 Odometry 到 /odom_local，供 Nav2 controller_server/
        # bt_navigator 的 odom_topic 订阅——狗端 /utlidar/robot_odom 的 stamp 属
        # 狗主控时钟域，与本机 TF/scan 时间不同步时，Nav2 MessageFilter 按本机
        # 时钟过滤会全部丢弃 -> DWB 拿不到当前速度 -> 不走。
        # 即使时钟已同步，重启后狗可能再次漂移，此桥保证始终同源。
        self.declare_parameter('publish_local_odom', True)

        odom_topic = self.get_parameter('odom_topic').value
        self.source = self.get_parameter('odom_source').value
        self.level_frame = self.get_parameter('level_frame').value
        self.publish_level = self.get_parameter('publish_level_frame').value
        self.publish_local = self.get_parameter('publish_local_odom').value

        self.br = TransformBroadcaster(self)
        if self.source == 'sport_state':
            from unitree_go.msg import SportModeState
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
            sport_topic = self.get_parameter('sport_state_topic').value
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            self.sub = self.create_subscription(
                SportModeState, sport_topic, self.cb_sport, qos)
        else:
            self.sub = self.create_subscription(Odometry, odom_topic, self.cb, 20)

        if self.publish_local:
            self.odom_pub = self.create_publisher(Odometry, '/odom_local', 20)

        src_topic = (self.get_parameter('sport_state_topic').value
                     if self.source == 'sport_state' else odom_topic)
        self.get_logger().info(
            f"odom_tf_bridge[{self.source}]: "
            f"'{src_topic}' -> TF "
            f"[odom->base_link{' , odom->' + self.level_frame if self.publish_level else ''}]"
            f"{' + /odom_local (stamp 重打本机时钟)' if self.publish_local else ''}")

    def cb_sport(self, msg):
        """unitree_go/SportModeState -> Odometry（A2-W 无原生 odom 话题）。

        position 是机载 EKF 估计的 base_link 在 odom 系位置；quaternion 是
        [w, x, y, z] 顺序的 IMU 姿态；velocity/yaw_speed 为机体系速度估计。
        """
        from unitree_go.msg import SportModeState  # noqa: F401
        q = msg.imu_state.quaternion
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(msg.position[0])
        odom.pose.pose.position.y = float(msg.position[1])
        odom.pose.pose.position.z = float(msg.position[2])
        odom.pose.pose.orientation.w = float(q[0])
        odom.pose.pose.orientation.x = float(q[1])
        odom.pose.pose.orientation.y = float(q[2])
        odom.pose.pose.orientation.z = float(q[3])
        odom.twist.twist.linear.x = float(msg.velocity[0])
        odom.twist.twist.linear.y = float(msg.velocity[1])
        odom.twist.twist.linear.z = float(msg.velocity[2])
        odom.twist.twist.angular.z = float(msg.yaw_speed)
        self.cb(odom)

    def cb(self, msg: Odometry):
        parent = msg.header.frame_id or 'odom'
        child = msg.child_frame_id or 'base_link'
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation

        # TF 1: odom -> base_link（原样转发位姿，stamp 重打为本机时钟）
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = pos.x
        t.transform.translation.y = pos.y
        t.transform.translation.z = pos.z
        t.transform.rotation = ori

        transforms = [t]

        # TF 2: odom -> base_link_level（仅保留 yaw 的水平化坐标系）
        if self.publish_level:
            yaw = math.atan2(
                2.0 * (ori.w * ori.z + ori.x * ori.y),
                1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z))
            tl = TransformStamped()
            tl.header.stamp = t.header.stamp
            tl.header.frame_id = parent
            tl.child_frame_id = self.level_frame
            tl.transform.translation.x = pos.x
            tl.transform.translation.y = pos.y
            tl.transform.translation.z = pos.z
            tl.transform.rotation.z = math.sin(yaw / 2.0)
            tl.transform.rotation.w = math.cos(yaw / 2.0)
            transforms.append(tl)

        self.br.sendTransform(transforms)

        # 发布本机时钟重打版 Odometry（stamp 与上方 TF 同源），供 Nav2
        # controller_server/bt_navigator 的 odom_topic 订阅
        if self.publish_local:
            local_msg = Odometry()
            local_msg.header.stamp = t.header.stamp   # 本机时钟（与 TF 同源）
            local_msg.header.frame_id = parent
            local_msg.child_frame_id = child
            local_msg.pose = msg.pose
            local_msg.twist = msg.twist
            self.odom_pub.publish(local_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
