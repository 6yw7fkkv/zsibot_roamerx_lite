#!/usr/bin/env python3
"""
cmd_vel → mc_sdk_zsl_1w 桥接节点（纯轮式）
- 低通滤波（平滑指令）
- 死区归零
- 运动保持（防振荡）
- 指令超时自动停止（解决到达目标后不停止）
"""

import os
import sys
import time
import importlib.util
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# ---------- SDK 加载（同前，保持不变） ----------
HOME = os.environ.get('HOME', '/home/robot')
machine = os.uname().machine
arch = 'x86_64' if machine in ('x86_64', 'AMD64') else 'aarch64'
SDK_PATH = os.path.join(
    HOME,
    'zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_l1_sdk_old-main/lib/zsl-1w',
    arch
)

so_file = None
for f in os.listdir(SDK_PATH):
    if f.startswith('mc_sdk_zsl_1w_py') and f.endswith('.so'):
        so_file = os.path.join(SDK_PATH, f)
        break

os.environ['LD_LIBRARY_PATH'] = SDK_PATH + ':' + os.environ.get('LD_LIBRARY_PATH', '')
spec = importlib.util.spec_from_file_location("mc_sdk_zsl_1w_py", so_file)
mc_sdk_zsl_1w_py = importlib.util.module_from_spec(spec)
sys.modules["mc_sdk_zsl_1w_py"] = mc_sdk_zsl_1w_py
spec.loader.exec_module(mc_sdk_zsl_1w_py)


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        # ---------- 参数 ----------
        self.declare_parameter('local_ip', '192.168.234.234')
        self.declare_parameter('local_port', 43988)
        self.declare_parameter('dog_ip', '192.168.234.1')
        self.declare_parameter('max_linear_vel', 1.0)
        self.declare_parameter('max_angular_vel', 0.25)
        self.declare_parameter('deadzone', 0.03)               # 死区，过滤微小噪声
        self.declare_parameter('min_move_duration', 0.2)       # 最小运动保持时间（秒）
        self.declare_parameter('filter_alpha', 0.3)            # 低通滤波系数（0~1）
        self.declare_parameter('cmd_timeout', 0.3)             # 指令超时阈值（秒）

        self.local_ip = self.get_parameter('local_ip').value
        self.local_port = self.get_parameter('local_port').value
        self.dog_ip = self.get_parameter('dog_ip').value
        self.max_v = self.get_parameter('max_linear_vel').value
        self.max_w = self.get_parameter('max_angular_vel').value
        self.DEADZONE = self.get_parameter('deadzone').value
        self.MIN_MOVE_DURATION = self.get_parameter('min_move_duration').value
        self.alpha = self.get_parameter('filter_alpha').value
        self.CMD_TIMEOUT = self.get_parameter('cmd_timeout').value

        # SDK 速度硬上限
        self.MAX_VX = 3.7
        self.MAX_VY = 1.0
        self.MAX_WZ = 3.0
        self.MIN_VX = 0.05
        self.MIN_VY = 0.1
        self.MIN_WZ = 0.1

        # 状态变量
        self.connected = False
        self.is_moving = False
        self.last_nonzero_time = 0.0      # 最后一次收到非零指令的时间
        self.last_cmd_time = 0.0          # 最后一次收到任何指令的时间（用于超时检测）
        self.keep_alive_timer = None
        self.timeout_timer = None         # 超时检测定时器
        self.app = None
        self.sdk_root = os.path.join(
            HOME,
            'zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_l1_sdk_old-main'
        )

        # 滤波状态
        self.f_vx = 0.0
        self.f_vy = 0.0
        self.f_wz = 0.0

        # 最后一次有效速度（用于保持期）
        self._last_cmd = (0.0, 0.0, 0.0)

        # 订阅 /cmd_vel
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        # 启动超时检测定时器（频率 10 Hz）
        self.timeout_timer = self.create_timer(0.1, self._timeout_check)

        self.get_logger().info('桥接启动（带滤波、保持、超时停止）')
        self.get_logger().info(f'滤波系数: {self.alpha}, 死区: {self.DEADZONE}')
        self.get_logger().info(f'保持时间: {self.MIN_MOVE_DURATION}s, 超时阈值: {self.CMD_TIMEOUT}s')

    # ---------- 连接与站立 ----------
    def _connect_and_stand(self):
        if self.connected:
            return True
        self.get_logger().info(f'🔗 连接: {self.local_ip}:{self.local_port} -> {self.dog_ip}')
        try:
            if os.path.isdir(self.sdk_root):
                os.chdir(self.sdk_root)
            self.app = mc_sdk_zsl_1w_py.HighLevel()
            self.app.initRobot(self.local_ip, self.local_port, self.dog_ip)
            self.get_logger().info('✅ 已连接')
            self.get_logger().info('🦮 站立中...')
            self.app.standUp()
            time.sleep(4)
            self.get_logger().info('✅ 站立完成')
            self.connected = True
            return True
        except Exception as e:
            self.get_logger().error(f'连接失败: {e}')
            return False

    # ---------- 速度有效值处理 ----------
    def _force_valid(self, raw, max_abs, min_abs):
        abs_raw = abs(raw)
        if abs_raw < self.DEADZONE:
            return 0.0
        if abs_raw < min_abs:
            return min_abs if raw > 0 else -min_abs
        clamped = max(min_abs, min(abs_raw, max_abs))
        return clamped if raw > 0 else -clamped

    # ---------- 心跳 ----------
    def _start_keep_alive(self):
        if self.keep_alive_timer is None and self.connected:
            self.keep_alive_timer = self.create_timer(0.05, self._keep_alive_callback)
            self.get_logger().info('🔄 心跳启动')

    def _stop_keep_alive(self):
        if self.keep_alive_timer is not None:
            self.keep_alive_timer.cancel()
            self.keep_alive_timer = None
            self.get_logger().info('⏹️ 心跳停止')

    def _keep_alive_callback(self):
        if not self.connected:
            return
        if self.is_moving:
            return
        try:
            self.app.move(0.0, 0.0, 0.0)
        except Exception:
            pass

    # ---------- 停止动作 ----------
    def _force_stop(self, reason="停止"):
        if not self.is_moving:
            return
        self.get_logger().info(f'🛑 {reason}')
        try:
            self.app.move(0.0, 0.0, 0.0)
            time.sleep(0.1)
        except Exception as e:
            self.get_logger().warn(f'停止异常: {e}')
        self.is_moving = False
        self._stop_keep_alive()
        self._last_cmd = (0.0, 0.0, 0.0)   # 清空缓存

    # ---------- 超时检测 ----------
    def _timeout_check(self):
        """定时检查是否长时间未收到新指令，若是则强制停止"""
        if not self.connected:
            return
        if not self.is_moving:
            return
        now = time.time()
        if now - self.last_cmd_time > self.CMD_TIMEOUT:
            self._force_stop(f"指令超时 (>{self.CMD_TIMEOUT}s 无新指令)")

    # ---------- 核心回调 ----------
    def cmd_vel_callback(self, msg: Twist):
        # 更新最后接收时间
        self.last_cmd_time = time.time()

        raw_vx = msg.linear.x
        raw_vy = msg.linear.y
        raw_wz = msg.angular.z

        # 如果未连接，先连接
        if not self.connected:
            if not self._connect_and_stand():
                return
            # 刚连接，若指令为零则等待
            if (abs(raw_vx) < self.DEADZONE and abs(raw_vy) < self.DEADZONE and
                    abs(raw_wz) < self.DEADZONE):
                self.get_logger().info('✅ 已连接，等待指令')
                return

        # ---------- 限幅 ----------
        raw_vx = max(-self.max_v, min(self.max_v, raw_vx))
        raw_vy = max(-self.max_v, min(self.max_v, raw_vy))
        raw_wz = max(-self.max_w, min(self.max_w, raw_wz))

        # ---------- 低通滤波 ----------
        self.f_vx = self.alpha * raw_vx + (1 - self.alpha) * self.f_vx
        self.f_vy = self.alpha * raw_vy + (1 - self.alpha) * self.f_vy
        self.f_wz = self.alpha * raw_wz + (1 - self.alpha) * self.f_wz

        # ---------- 判断全零（死区内） ----------
        is_zero = (abs(self.f_vx) < self.DEADZONE and
                   abs(self.f_vy) < self.DEADZONE and
                   abs(self.f_wz) < self.DEADZONE)

        current_time = time.time()

        if is_zero:
            # 全零指令：如果在保持期内，继续发送最后一次有效速度
            if self.is_moving:
                if current_time - self.last_nonzero_time < self.MIN_MOVE_DURATION:
                    # 仍在保持期，维持之前速度
                    vx, vy, wz = self._last_cmd
                    try:
                        self.app.move(vx, vy, wz)
                    except Exception as e:
                        self.get_logger().error(f'move异常: {e}')
                    return
                else:
                    # 保持期已过，真正停止
                    self._force_stop("全零指令（保持期已过）")
                    return
            else:
                # 已经停止，无需操作
                return

        # ---------- 非零指令 ----------
        self.last_nonzero_time = current_time

        # 计算有效速度
        vx = self._force_valid(self.f_vx, self.MAX_VX, self.MIN_VX)
        vy = self._force_valid(self.f_vy, self.MAX_VY, self.MIN_VY)
        wz = self._force_valid(self.f_wz, self.MAX_WZ, self.MIN_WZ)

        # 存储本次速度
        self._last_cmd = (vx, vy, wz)

        # 若未处于运动状态，进入运动模式
        if not self.is_moving:
            self.get_logger().info('▶️ 进入运动模式')
            self.is_moving = True
            self._start_keep_alive()

        # 发送指令
        try:
            self.app.move(vx, vy, wz)
        except Exception as e:
            self.get_logger().error(f'move异常: {e}')

    # ---------- 清理 ----------
    def shutdown(self):
        if self.app:
            try:
                self.app.move(0.0, 0.0, 0.0)
            except:
                pass

    def __del__(self):
        self.shutdown()


def main():
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

##!/usr/bin/env python3
#""" cmd_vel → mc_sdk_zsl_1w 桥接节点 (轮式，完全直传，死区归零) """
#
#import os, sys, time
#import importlib.util
#import rclpy
#from rclpy.node import Node
#from geometry_msgs.msg import Twist
#
#HOME = os.environ.get('HOME', '/home/robot')
#machine = os.uname().machine
#arch = 'x86_64' if machine in ('x86_64', 'AMD64') else 'aarch64'
#SDK_PATH = os.path.join(HOME, 'zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_l1_sdk_old-main/lib/zsl-1w', arch)
#
#so_file = None
#for f in os.listdir(SDK_PATH):
#    if f.startswith('mc_sdk_zsl_1w_py') and f.endswith('.so'):
#        so_file = os.path.join(SDK_PATH, f)
#        break
#
#os.environ['LD_LIBRARY_PATH'] = SDK_PATH + ':' + os.environ.get('LD_LIBRARY_PATH', '')
#spec = importlib.util.spec_from_file_location("mc_sdk_zsl_1w_py", so_file)
#mc_sdk_zsl_1w_py = importlib.util.module_from_spec(spec)
#sys.modules["mc_sdk_zsl_1w_py"] = mc_sdk_zsl_1w_py
#spec.loader.exec_module(mc_sdk_zsl_1w_py)
#
#
#class CmdVelBridge(Node):
#    def __init__(self):
#        super().__init__('cmd_vel_bridge')
#
#        self.declare_parameter('local_ip', '192.168.234.234')
#        self.declare_parameter('local_port', 43988)
#        self.declare_parameter('dog_ip', '192.168.234.1')
#        self.declare_parameter('max_linear_vel', 1.0)
#        self.declare_parameter('max_angular_vel', 0.25)
#        self.declare_parameter('locomotion_mode', 'wheeled')
#
#        self.local_ip = self.get_parameter('local_ip').value
#        self.local_port = self.get_parameter('local_port').value
#        self.dog_ip = self.get_parameter('dog_ip').value
#        self.max_v = self.get_parameter('max_linear_vel').value
#        self.max_w = self.get_parameter('max_angular_vel').value
#        self.locomotion_mode = self.get_parameter('locomotion_mode').value
#        if self.locomotion_mode not in ('wheeled', 'foot'):
#            self.locomotion_mode = 'wheeled'
#
#        self.MAX_VX = 3.7
#        self.MAX_VY = 1.0
#        self.MAX_WZ = 3.0
#        self.DEADZONE = 0.02
#
#        if self.locomotion_mode == 'wheeled':
#            self.MIN_VX = 0.05
#            self.MIN_VY = 0.1
#            self.MIN_WZ = 0.1
#        else:
#            self.MIN_VX = 0.05
#            self.MIN_VY = 0.1
#            self.MIN_WZ = 0.1
#
#        # 不再需要交替符号，因为死区直接返回0
#        # self.sign_vx = 1.0 等可以删除，但保留不影响
#
#        self.connected = False
#        self.is_moving = False
#        self.keep_alive_timer = None
#
#        self.sdk_root = os.path.join(HOME, 'zsibot_roamerx_lite-main/zsibot_roamerx_lite-main/src/genisom_l1_sdk_old-main')
#        self.app = None
#
#        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
#        self.get_logger().info('桥接启动 (轮式，完全直传，死区归零)')
#        self.get_logger().info(f'线速度限幅: ±{self.max_v} m/s, 角速度限幅: ±{self.max_w} rad/s')
#
#    def _connect_and_stand(self):
#        if self.connected:
#            return True
#        self.get_logger().info(f'🔗 连接: {self.local_ip}:{self.local_port} -> {self.dog_ip}')
#        try:
#            if os.path.isdir(self.sdk_root):
#                os.chdir(self.sdk_root)
#            self.app = mc_sdk_zsl_1w_py.HighLevel()
#            self.app.initRobot(self.local_ip, self.local_port, self.dog_ip)
#            self.get_logger().info('✅ 已连接')
#            self.get_logger().info('🦮 站立中...')
#            self.app.standUp()
#            time.sleep(4 if self.locomotion_mode == 'wheeled' else 8)
#            self.get_logger().info('✅ 站立完成')
#            self.connected = True
#            return True
#        except Exception as e:
#            self.get_logger().error(f'连接失败: {e}')
#            return False
#
#    # ★★★ 修改后的 _force_valid：死区返回0 ★★★
#    def _force_valid(self, raw, max_abs, min_abs, sign_attr=None):
#        abs_raw = abs(raw)
#        if abs_raw < self.DEADZONE:
#            return 0.0
#        if abs_raw < min_abs:
#            return min_abs if raw > 0 else -min_abs
#        clamped = max(min_abs, min(abs_raw, max_abs))
#        return clamped if raw > 0 else -clamped
#
#    def _start_keep_alive(self):
#        if self.keep_alive_timer is None and self.connected:
#            self.keep_alive_timer = self.create_timer(0.05, self._keep_alive_callback)
#            self.get_logger().info('🔄 心跳启动')
#
#    def _stop_keep_alive(self):
#        if self.keep_alive_timer is not None:
#            self.keep_alive_timer.cancel()
#            self.keep_alive_timer = None
#            self.get_logger().info('⏹️ 心跳停止')
#
#    def _keep_alive_callback(self):
#        if not self.connected:
#            return
#        if self.locomotion_mode == 'wheeled':
#            if self.is_moving:
#                return
#            try:
#                self.app.move(0.0, 0.0, 0.0)
#            except Exception:
#                pass
#            return
#        # 足式心跳（略）
#
#    def _force_stop(self, reason="停止"):
#        self.get_logger().info(f'🛑 {reason}')
#        try:
#            if self.locomotion_mode == 'wheeled':
#                self.app.move(0.0, 0.0, 0.0)
#            else:
#                self.app.standUp()
#            time.sleep(0.1)
#        except Exception as e:
#            self.get_logger().warn(f'停止异常: {e}')
#        self.is_moving = False
#        if self.locomotion_mode == 'foot':
#            self._stop_keep_alive()
#
#    def cmd_vel_callback(self, msg: Twist):
#        raw_vx = msg.linear.x
#        raw_vy = msg.linear.y
#        raw_wz = msg.angular.z
#
#        if not self.connected:
#            if not self._connect_and_stand():
#                return
#            if abs(raw_vx) < self.DEADZONE and abs(raw_vy) < self.DEADZONE and abs(raw_wz) < self.DEADZONE:
#                self.get_logger().info('✅ 已连接，等待指令')
#                return
#
#        # 限幅
#        raw_vx = max(-self.max_v, min(self.max_v, raw_vx))
#        raw_vy = max(-self.max_v, min(self.max_v, raw_vy))
#        raw_wz = max(-self.max_w, min(self.max_w, raw_wz))
#
#        # 全零检测（死区内视为零）
#        is_zero = (abs(raw_vx) < self.DEADZONE and
#                   abs(raw_vy) < self.DEADZONE and
#                   abs(raw_wz) < self.DEADZONE)
#
#        if is_zero:
#            self._force_stop("全零指令")
#            return
#
#        # 正常运动
#        if not self.is_moving:
#            if self.locomotion_mode == 'foot':
#                try:
#                    self.app.standUp()
#                    time.sleep(1.0)
#                except Exception as e:
#                    self.get_logger().error(f'standUp 失败: {e}')
#            else:
#                self.get_logger().info('▶️ 进入运动模式')
#            self.is_moving = True
#            self._start_keep_alive()
#
#        vx = self._force_valid(raw_vx, self.MAX_VX, self.MIN_VX)
#        vy = self._force_valid(raw_vy, self.MAX_VY, self.MIN_VY)
#        wz = self._force_valid(raw_wz, self.MAX_WZ, self.MIN_WZ)
#
#        try:
#            self.app.move(vx, vy, wz)
#        except Exception as e:
#            self.get_logger().error(f'move 异常: {e}')
#
#    def shutdown(self):
#        if self.app:
#            try:
#                if self.locomotion_mode == 'wheeled':
#                    self.app.move(0.0, 0.0, 0.0)
#                else:
#                    self.app.standUp()
#            except:
#                pass
#
#    def __del__(self):
#        if self.app:
#            try:
#                if self.locomotion_mode == 'wheeled':
#                    self.app.move(0.0, 0.0, 0.0)
#                else:
#                    self.app.standUp()
#            except:
#                pass
#
#
#def main():
#    rclpy.init()
#    node = CmdVelBridge()
#    try:
#        rclpy.spin(node)
#    except KeyboardInterrupt:
#        pass
#    node.shutdown()
#    node.destroy_node()
#    rclpy.shutdown()
#
#
#if __name__ == '__main__':
#    main()