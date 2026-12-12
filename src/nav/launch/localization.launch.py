"""
Go2 实验室定位启动文件（Nav2 map_server + AMCL，基于已保存地图）。

在 slam_toolbox 建好图并保存后，用本文件替代建图管线做纯定位：
AMCL 订阅 /scan + /map，发布 map->odom TF，狗即在地图坐标系下知晓自身位姿。

数据管线（A2-W）：
    /utlidar/cloud_livox_mid360 (PointCloud2, frame: hesai_lidar, ~10Hz/8万点)
        -> livox_scan（雷达 IMU 重力调平，竖装扇面）-> /scan（frame: hesai_level）
    /utlidar/robot_odom -> odom_tf_bridge -> TF: odom->base_link(_level)
    map_server -> /map（lab_map.yaml 或其他已保存地图）
    amcl -> TF: map->odom，并发布粒子云 /particlecloud

启动（不要与 slam.launch.py 同时运行，两者都会发 map->odom TF）：
    # 前置：先启动机器人（另一个终端）
    source ~/unitree_ros2/setup.sh
    ros2 launch go2_description go2_real.launch.py use_rviz:=false

    source ~/unitree_ros2/setup.sh
    ros2 launch nav localization.launch.py                       # 自带定位 RViz
    ros2 launch nav localization.launch.py use_rviz:=false       # 不开 RViz
    ros2 launch nav localization.launch.py map:=/home/soyo/maps/新地图名.yaml

初始化位姿（必须）：
    RViz 里点工具栏 "2D Pose Estimate"，在地图上按住拖出狗的朝向；
    粒子云 /particlecloud 收敛成一小簇即定位成功。
    无 RViz 时可命令行给定（把 x/y/yaw 换成实际值）：
    ros2 topic pub --once /initialpose geometry_msgs/PoseWithCovarianceStamped \
      "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0},
       orientation: {z: 0.0, w: 1.0}}}}"

验证：
    ros2 run tf2_ros tf2_echo map base_link_level
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    nav_pkg = get_package_share_directory('nav')

    nav_params = os.path.join(nav_pkg, 'config', 'localization.yaml')
    rviz_config = os.path.join(nav_pkg, 'rviz', 'localization.rviz')
    use_rviz = LaunchConfiguration('use_rviz')
    map_yaml = LaunchConfiguration('map')

    # ---- 竖装安装角标定（绕重力轴，传感器推不出来，只能实标）----
    # 扇面远距方向 = 雷达 +z（自转轴正向），实测其在调平雷达系方位约 -93°。
    # 因此扇面朝机器人前方时 LIDAR_YAW = +93°（当前标定值）。
    # 若扫描/点云相对机器人整体偏转一个固定角，按下表改这一个值：
    #   朝前 +93° / 朝后 -87° / 朝左 -177° / 朝右 +3°
    # TF 全部由 livox_scan 节点在线广播（base_link->hesai_level 纯 yaw 供
    # /scan 与 AMCL，base_link->hesai_lidar 供原始点云显示），无静态 TF 节点。
    LIDAR_YAW = math.radians(93.0)

    # 1. 点云切片（stamp 重打为本机时钟 + 重力调平 + 水平切片）
    #    A2-W 何塞 JT128 竖装：自转轴水平、扇面竖直且单侧覆盖（详见 livox_scan.py
    #    文件头），roll/pitch 由节点用雷达 IMU 重力在线消除，/scan 发布在调平系
    #    hesai_level（节点自己广播 hesai_lidar->hesai_level 动态 TF）。
    livox_scan = Node(
        package='nav',
        executable='livox_scan.py',
        name='livox_scan',
        output='screen',
        parameters=[{
            'lidar_topic': '/utlidar/cloud_livox_mid360',
            'level_frame': 'hesai_level',
            'mount_yaw': LIDAR_YAW,
            # 高度带（调平系 z，相对雷达中心；平移外参未标定）：
            # 下界剔除地面（站立时地面约 -0.29m；趴姿离地仅 0.146m 会漏进来），
            # 上界剔除桌面/天花板等高于机身的结构
            'min_height': -0.15,
            'max_height': 0.35,
            # range_min 内的近场是雷达罩和机身
            'range_min': 0.55,
            'range_max': 12.0,
            # 扇区限制（调平雷达系方位，2026-12-11 实测: 只有约 [-180°,-30°] 有
            # 带内回波，其余方位被机身遮挡且恒为 inf；空扇区的 inf 射线会毒化
            # AMCL 匹配，必须剔除。该扇区固定在雷达系里，不随机器人转动变化）
            'angle_min': -3.05,
            'angle_max': -0.44,
            # 0.5°/bin（参数名与 pointcloud_to_laserscan 一致）
            'angle_increment': math.pi / 360.0,
            'scan_time': 0.1,
        }],
    )

    # 2. 里程计 -> TF: odom->base_link / odom->base_link_level
    # A2-W 机载不发 /utlidar/robot_odom，改从 /sportmodestate 拼装位姿
    odom_tf_bridge = Node(
        package='nav',
        executable='odom_tf_bridge.py',
        name='odom_tf_bridge',
        parameters=[{'odom_source': 'sport_state'}],
    )

    # 3. 地图服务器（lifecycle 节点，由下方 lifecycle_manager 激活）
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav_params, {'yaml_filename': map_yaml}],
    )

    # 4. AMCL 定位（发布 map->odom TF）
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav_params],
    )

    # 5. lifecycle 管理器：自动激活 map_server + amcl
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[nav_params],
    )

    # 6. 定位 RViz（用 2D Pose Estimate 给初始位姿）
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动定位 RViz'),
        DeclareLaunchArgument(
            'map', default_value='/home/soyo/maps/lab_map.yaml',
            description='定位用栅格地图 yaml 路径'),
        livox_scan,
        odom_tf_bridge,
        map_server,
        amcl,
        lifecycle_manager,
        rviz,
    ])
