#!/usr/bin/env python3

import os
import sys
import struct
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from datetime import datetime

# ---------- 保存配置 ----------
SAVE_DIR = "./lidar_data"          # 保存目录
SAVE_FORMAT = "csv"                 # csv 或 ply


class LidarSaver(Node):
    def __init__(self):
        super().__init__('lidar_saver')
        
        # 创建保存目录
        os.makedirs(SAVE_DIR, exist_ok=True)
        self.get_logger().info(f"点云将保存到: {os.path.abspath(SAVE_DIR)}")
        
        # 订阅点云话题
        self.sub = self.create_subscription(
            PointCloud2,
            '/front_lidar',
            self.lidar_callback,
            10
        )
        self.get_logger().info("等待接收点云数据...")
        
        # 标志：是否已保存
        self.saved = False

    def parse_pointcloud(self, msg: PointCloud2):
        """解析点云，返回点列表 [(x,y,z), ...]"""
        # 检查字段
        field_map = {f.name: (f.offset, f.datatype) for f in msg.fields}
        if not all(k in field_map for k in ('x', 'y', 'z')):
            self.get_logger().error("点云缺少 x/y/z 字段")
            return []

        x_off, x_type = field_map['x']
        y_off, y_type = field_map['y']
        z_off, z_type = field_map['z']
        
        point_step = msg.point_step
        data = msg.data
        num_points = msg.width * msg.height

        points = []
        for i in range(num_points):
            base = i * point_step
            x = struct.unpack_from('f', data, base + x_off)[0]
            y = struct.unpack_from('f', data, base + y_off)[0]
            z = struct.unpack_from('f', data, base + z_off)[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                points.append((x, y, z))
        
        return points

    def save_points_csv(self, points):
        """保存为 CSV 格式"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        filename = f"{SAVE_DIR}/pointcloud_{timestamp}.csv"
        
        with open(filename, 'w') as f:
            f.write("x,y,z\n")
            for x, y, z in points:
                f.write(f"{x:.6f},{y:.6f},{z:.6f}\n")
        
        self.get_logger().info(f"✅ 已保存 {len(points)} 个点到: {filename}")
        return filename

    def save_points_ply(self, points):
        """保存为 PLY 格式"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        filename = f"{SAVE_DIR}/pointcloud_{timestamp}.ply"
        
        with open(filename, 'w') as f:
            f.write("ply\n")
            f.write("format ascii 1.0\n")
            f.write(f"element vertex {len(points)}\n")
            f.write("property float x\n")
            f.write("property float y\n")
            f.write("property float z\n")
            f.write("end_header\n")
            for x, y, z in points:
                f.write(f"{x:.6f} {y:.6f} {z:.6f}\n")
        
        self.get_logger().info(f"✅ 已保存 {len(points)} 个点到: {filename}")
        return filename

    def lidar_callback(self, msg: PointCloud2):
        """收到点云后保存并退出"""
        if self.saved:
            return
        
        self.get_logger().info(f"收到点云: width={msg.width}, height={msg.height}")
        
        # 解析点云
        points = self.parse_pointcloud(msg)
        if not points:
            self.get_logger().warn("没有有效的点云数据")
            return
        
        # 保存点云
        if SAVE_FORMAT.lower() == "csv":
            self.save_points_csv(points)
        elif SAVE_FORMAT.lower() == "ply":
            self.save_points_ply(points)
        else:
            self.get_logger().error(f"不支持的格式: {SAVE_FORMAT}")
            return
        
        self.saved = True
        self.get_logger().info("✅ 点云已保存，程序退出")
        
        # 停止 ROS 节点
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = LidarSaver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()