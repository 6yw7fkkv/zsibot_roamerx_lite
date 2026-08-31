#!/usr/bin/env python3
"""
命令桥接节点
将 navigo 输出的 /cmd_vel (geometry_msgs/Twist) 转换为机器狗的 /highlevel_cmd (HighLevelCmd)

支持两种模式:
  1. 默认模式: 桥接所有 cmd_vel 到 highlevel_cmd
  2. 模式切换: 只有收到 /mode_switch_cmd = 171 (导航模式) 才发送命令

使用方法:
  ros2 run robot_navigo cmd_bridge
  或
  python3 cmd_bridge.py
"""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Int32
from robots_dog_msgs.msg import HighLevelCmd


class CmdBridge(Node):
    def __init__(self):
        super().__init__('cmd_bridge')
        
        # 订阅导航输出速度指令
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        # 订阅模式切换 (可选)
        self.mode_sub = self.create_subscription(
            Int32,
            '/mode_switch_cmd',
            self.mode_callback,
            10
        )
        
        # 发布机器狗命令
        self.cmd_pub = self.create_publisher(
            HighLevelCmd,
            '/highlevel_cmd',
            10
        )
        
        # 参数
        self.declare_parameter('control_mode', 1)
        self.declare_parameter('motion_mode', 1)
        self.declare_parameter('use_mode_switch', True)
        self.declare_parameter('nav_mode_value', 171)
        
        # 状态
        self.current_mode = 170  # 默认遥控模式
        self.nav_active = False
        
        self.get_logger().info('Cmd Bridge 已启动')
        self.get_logger().info('订阅: /cmd_vel')
        self.get_logger().info('发布: /highlevel_cmd')
    
    def cmd_vel_callback(self, msg: Twist):
        use_mode_switch = self.get_parameter('use_mode_switch').value
        nav_mode_value = self.get_parameter('nav_mode_value').value
        
        # 如果启用模式切换检查
        if use_mode_switch and self.current_mode != nav_mode_value:
            return
        
        # 发送命令
        cmd = HighLevelCmd()
        cmd.control_mode = self.get_parameter('control_mode').value
        cmd.motion_mode = self.get_parameter('motion_mode').value
        cmd.cmd_vel = Vector3()
        cmd.cmd_vel.x = msg.linear.x
        cmd.cmd_vel.y = msg.linear.y
        cmd.cmd_vel.z = msg.linear.z
        cmd.cmd_angular = Vector3()
        cmd.cmd_angular.x = msg.angular.x
        cmd.cmd_angular.y = msg.angular.y
        cmd.cmd_angular.z = msg.angular.z
        
        self.cmd_pub.publish(cmd)
    
    def mode_callback(self, msg: Int32):
        old_mode = self.current_mode
        self.current_mode = msg.data
        
        if old_mode != self.current_mode:
            nav_mode_value = self.get_parameter('nav_mode_value').value
            if self.current_mode == nav_mode_value:
                self.get_logger().info('切换到导航模式 (mode={})'.format(self.current_mode))
                self.nav_active = True
            else:
                self.get_logger().info('切换到遥控模式 (mode={})'.format(self.current_mode))
                self.nav_active = False


def main(args=None):
    rclpy.init(args=args)
    node = CmdBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到中断信号，正在停止...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
