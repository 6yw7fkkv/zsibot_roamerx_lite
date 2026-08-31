#!/usr/bin/env python3
"""
机器狗导航 Launch 文件
同时启动:
  1. State Bridge (状态桥接)
  2. Cmd Bridge (命令桥接)  
  3. Navigo Navigation (导航核心)
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 获取 package 路径
    robots_dog_msgs_pkg = get_package_share_directory('robots_dog_msgs')
    
    # 声明参数
    map_path = LaunchConfiguration('map_path')
    state_bridge_node = LaunchConfiguration('state_bridge_node')
    cmd_bridge_node = LaunchConfiguration('cmd_bridge_node')
    odom_frame = LaunchConfiguration('odom_frame')
    base_frame = LaunchConfiguration('base_frame')
    
    # 状态桥接节点
    state_bridge = Node(
        package='python',  # 用 python 运行脚本
        executable='state_bridge.py',
        name='state_bridge',
        output='screen',
        parameters=[{
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'publish_tf': True,
            'publish_odom': True,
        }],
        # 使用脚本路径
        additional_env={'PYTHONPATH': os.path.join(
            os.path.dirname(__file__), '..', '..', 'script', 'python'
        )}
    )
    
    # 命令桥接节点
    cmd_bridge = Node(
        package='python',  # 用 python 运行脚本
        executable='cmd_bridge.py',
        name='cmd_bridge',
        output='screen',
        parameters=[{
            'control_mode': 1,
            'motion_mode': 1,
            'use_mode_switch': True,
            'nav_mode_value': 171,
        }],
        additional_env={'PYTHONPATH': os.path.join(
            os.path.dirname(__file__), '..', '..', 'script', 'python'
        )}
    )
    
    return LaunchDescription([
        # Launch 参数
        DeclareLaunchArgument(
            'map_path',
            default_value='/path/to/your/map.yaml',
            description='导航地图文件路径'
        ),
        DeclareLaunchArgument(
            'state_bridge_node',
            default_value='state_bridge',
            description='状态桥接节点名称'
        ),
        DeclareLaunchArgument(
            'cmd_bridge_node',
            default_value='cmd_bridge',
            description='命令桥接节点名称'
        ),
        DeclareLaunchArgument(
            'odom_frame',
            default_value='odom',
            description='里程计坐标系'
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='base_link',
            description='机器人基座坐标系'
        ),
        
        # 桥接节点
        state_bridge,
        cmd_bridge,
        
        # Navigo 导航核心
        # (需要通过 include 或在 launch 中添加)
    ])
