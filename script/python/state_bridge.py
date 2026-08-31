#!/usr/bin/env python3
"""
状态桥接节点
将机器狗的 /highlevel_robotstate (HighLevelRobotState) 转换为 navigo 需要的:
  - /odom/current_pose (nav_msgs/Odometry)
  - /tf (odom -> base_link)
  - /tf_static (base_link -> lidar, base_link -> imu 等)

使用方法:
  ros2 run robot_navigo state_bridge
  或
  python3 state_bridge.py
"""

import rclpy
from rclpy.node import Node
import math

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from tf2_ros import TransformBroadcaster
from robots_dog_msgs.msg import HighLevelRobotState


class StateBridge(Node):
    def __init__(self):
        super().__init__('state_bridge')
        
        # 订阅机器狗状态
        self.state_sub = self.create_subscription(
            HighLevelRobotState,
            '/highlevel_robotstate',
            self.state_callback,
            10
        )
        
        # 发布 odometry
        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom/current_pose',
            10
        )
        
        # TF 广播器
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 参数
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_odom', True)
        
        self.get_logger().info('State Bridge 已启动')
        self.get_logger().info('订阅: /highlevel_robotstate')
        self.get_logger().info('发布: /odom/current_pose + /tf')

    def state_callback(self, msg: HighLevelRobotState):
        timestamp = self.get_clock().now().to_msg()
        
        # 1. 发布 Odometry
        if self.get_parameter('publish_odom').value:
            odom = Odometry()
            odom.header.stamp = timestamp
            odom.header.frame_id = self.get_parameter('odom_frame').value
            odom.child_frame_id = self.get_parameter('base_frame').value
            
            # 位置 (pos is Vector3: x, y, z)
            odom.pose.pose.position.x = msg.pos.x
            odom.pose.pose.position.y = msg.pos.y
            odom.pose.pose.position.z = msg.pos.z
            
            # 姿态 (rpy is Vector3: roll, pitch, yaw)
            quat = self.euler_to_quaternion(msg.rpy.x, msg.rpy.y, msg.rpy.z)
            odom.pose.pose.orientation = quat
            
            # 速度 (vel is Vector3 in body frame)
            odom.twist.twist.linear.x = msg.vel.x
            odom.twist.twist.linear.y = msg.vel.y
            odom.twist.twist.linear.z = msg.vel.z
            
            # 角速度 (gyro is Vector3)
            odom.twist.twist.angular.x = msg.gyro.x
            odom.twist.twist.angular.y = msg.gyro.y
            odom.twist.twist.angular.z = msg.gyro.z
            
            self.odom_pub.publish(odom)
        
        # 2. 发布 TF: odom -> base_link
        if self.get_parameter('publish_tf').value:
            # odom -> base_link
            self.publish_transform(
                timestamp,
                self.get_parameter('odom_frame').value,
                self.get_parameter('base_frame').value,
                msg.pos.x, msg.pos.y, msg.pos.z,
                self.euler_to_quaternion(msg.rpy.x, msg.rpy.y, msg.rpy.z)
            )
    
    def euler_to_quaternion(self, roll, pitch, yaw):
        """欧拉角转四元数"""
        q = Quaternion()
        q.x = math.sin(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) - \
              math.cos(roll / 2) * math.sin(pitch / 2) * math.sin(yaw / 2)
        q.y = math.cos(roll / 2) * math.sin(pitch / 2) * math.cos(yaw / 2) + \
              math.sin(roll / 2) * math.cos(pitch / 2) * math.sin(yaw / 2)
        q.z = math.cos(roll / 2) * math.cos(pitch / 2) * math.sin(yaw / 2) - \
              math.sin(roll / 2) * math.sin(pitch / 2) * math.cos(yaw / 2)
        q.w = math.cos(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) + \
              math.sin(roll / 2) * math.sin(pitch / 2) * math.sin(yaw / 2)
        return q
    
    def publish_transform(self, timestamp, parent, child, x, y, z, quat):
        """发布一个 TF"""
        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation = quat
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = StateBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到中断信号，正在停止...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
