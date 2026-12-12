#!/usr/bin/env python3
"""A2-W 速度控制小工具：通过 /api/sport/request 发送 Move/StopMove 指令。

用法（需先 source ROS2 和本工作空间）:
    source /opt/ros/humble/setup.bash
    source ~/a2w_ros2/install/setup.bash

    # 向左转 3 秒，角速度 0.3 rad/s（正值向左，负值向右）
    python3 ~/a2w_ros2/scripts/vel_ctrl.py turn 0.3 3

    # 前进 2 秒，速度 0.1 m/s（vx 正值前进，负值后退）
    python3 ~/a2w_ros2/scripts/vel_ctrl.py move 0.1 0 2

    # 停止移动
    python3 ~/a2w_ros2/scripts/vel_ctrl.py stop
"""

import json
import sys
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request

SPORT_MOVE = 1008       # 速度控制: {"x": vx, "y": vy, "z": vyaw}
SPORT_STOPMOVE = 1003   # 停止移动: {}


class SportClientNode(Node):
    def __init__(self):
        super().__init__('vel_ctrl')
        self.pub = self.create_publisher(Request, '/api/sport/request', 10)
        self.sub = self.create_subscription(
            Request, '/api/sport/response', self._on_response, 10)

    def _on_response(self, msg: Request):
        code = msg.header.status.code
        api = msg.header.identity.api_id
        tag = '成功' if code == 0 else f'失败(code={code})'
        self.get_logger().info(f'应答 api={api} {tag} data={msg.data}')

    def call(self, api_id: int, parameter: dict):
        req = Request()
        req.header.identity.api_id = api_id
        req.parameter = json.dumps(parameter)
        self.pub.publish(req)
        return req


def main():
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        return

    rclpy.init()
    node = SportClientNode()

    action = args[0]
    if action == 'turn':
        vyaw, seconds = float(args[1]), float(args[2])
        node.call(SPORT_MOVE, {'x': 0.0, 'y': 0.0, 'z': vyaw})
        node.get_logger().info(f'向左转 vyaw={vyaw} rad/s，持续 {seconds}s')
        time.sleep(seconds)
        node.call(SPORT_STOPMOVE, {})
        node.get_logger().info('已发送停止指令')
    elif action == 'move':
        vx, vy, seconds = float(args[1]), float(args[2]), float(args[3])
        node.call(SPORT_MOVE, {'x': vx, 'y': vy, 'z': 0.0})
        node.get_logger().info(f'移动 vx={vx} vy={vy} m/s，持续 {seconds}s')
        time.sleep(seconds)
        node.call(SPORT_STOPMOVE, {})
        node.get_logger().info('已发送停止指令')
    elif action == 'stop':
        node.call(SPORT_STOPMOVE, {})
        node.get_logger().info('已发送停止指令')
    else:
        print(f'未知动作: {action}')
        print(__doc__)
        rclpy.shutdown()
        return

    # 稍等接收应答
    end = time.time() + 1.0
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
