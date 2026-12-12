#!/usr/bin/env python3
"""连续发布 Move 指令实现左转 3 秒，最后 StopMove。
运行:
    source ~/a2w_ros2/install/setup.bash
    ros2 run test left_turn.py
"""

import json
import time
import rclpy
from rclpy.node import Node
from unitree_api.msg import Request
MOVE = 1008      
STOPMOVE = 1003
DURATION = 9.0
RATE_HZ = 20.0
VYAW = 0.3


def main(args=None):
    rclpy.init(args=args)
    node = Node('left_turn')
    pub = node.create_publisher(Request, '/api/sport/request', 10)
    def call(api_id, parameter):
        req = Request()
        req.header.identity.api_id = api_id
        req.parameter = json.dumps(parameter)
        pub.publish(req)
    time.sleep(0.5)  # 等待 DDS 匹配
    period = 1.0 / RATE_HZ
    next_tick = time.monotonic() + period
    deadline = time.monotonic() + DURATION
    count = 0
    while time.monotonic() < deadline:
        call(MOVE, {'x': 0.0, 'y': 0.0, 'z': VYAW})
        count += 1
        next_tick += period
        time.sleep(max(0.0, next_tick - time.monotonic()))
    call(STOPMOVE, {})
    node.get_logger().info(f'左转结束，共发送 {count} 条 Move 指令')
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
