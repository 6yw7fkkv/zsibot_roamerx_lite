"""
ZSL-1w 底层关节控制模块 (纯 Python 实现)
通过共享内存直接控制 4 条腿的 12 个关节电机，与 C++ lowlevel.h 完全等价。

使用方式:
    from lowlevel import LowLevel
    ll = LowLevel()
    ll.init()
    ll.set_leg(0, knee=dict(p_des=-2.0, kp=80, kd=1))
    ll.send_command()
    state = ll.read_state()
"""

import mmap
import struct
import os
import time
from ctypes import c_float, c_int32, c_uint32, sizeof, Structure


# ============================================================
# 与 C 结构体完全对齐的 Python 布局 (__attribute__((packed)))
# ============================================================

class JointControl(Structure):
    """单个关节控制命令 (20 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("p_des", c_float),   # 目标位置 (rad)
        ("v_des", c_float),   # 目标速度 (rad/s)
        ("kp",    c_float),   # 比例增益
        ("kd",    c_float),   # 微分增益
        ("t_ff",  c_float),   # 前馈扭矩 (N·m)
    ]


class LegControl(Structure):
    """单条腿控制 (84 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("abad",  JointControl),   # 髋外展/内收
        ("hip",   JointControl),   # 髋俯仰
        ("knee",  JointControl),   # 膝关节
        ("foot",  JointControl),   # 足部
        ("flags", c_int32),        # 始终设为 1
    ]


class SplineCmd(Structure):
    """4 条腿控制命令 + 消费者标志 (344 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("legs",            LegControl * 4),
        ("consumer_flags",  c_uint32 * 2),
    ]


class JointState(Structure):
    """单个关节状态 (16 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("flags", c_int32),   # 状态标志位
        ("p",     c_float),   # 当前角度 (rad)
        ("v",     c_float),   # 当前角速度 (rad/s)
        ("t",     c_float),   # 当前扭矩 (N·m)
    ]


class LegState(Structure):
    """单条腿状态 (64 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("abad", JointState),
        ("hip",  JointState),
        ("knee", JointState),
        ("foot", JointState),
    ]


class SplineState(Structure):
    """4 条腿状态 + 消费者标志 (264 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("legs",            LegState * 4),
        ("consumer_flags",  c_uint32 * 2),
    ]


class SplineData(Structure):
    """共享内存完整布局: cmd(344) + state(264) = 608 bytes"""
    _pack_ = 1
    _fields_ = [
        ("cmd",   SplineCmd),
        ("state", SplineState),
    ]


class ImuData(Structure):
    """IMU 数据 (48 bytes packed)"""
    _pack_ = 1
    _fields_ = [
        ("timestamp", c_uint32 * 2),  # size_t = 8 bytes on 64-bit (split as 2*uint32)
        ("acc",       c_float * 3),
        ("gyro",      c_float * 3),
        ("q",         c_float * 4),
    ]


# ============================================================
# 腿索引常量
# ============================================================
FRONT_RIGHT = 0
FRONT_LEFT  = 1
BACK_RIGHT  = 2
BACK_LEFT   = 3

LEG_NAMES = ["右前", "左前", "右后", "左后"]

# 消费者标志索引
CONSUMER_CONTROL = 0
CONSUMER_OTHER   = 1

# ============================================================
# LowLevel 主类
# ============================================================

class LowLevel:
    """
    ZSL-1w 底层关节控制接口。

    通过 POSIX 共享内存直接与 spline 守护进程通信，
    控制周期 1ms，写入 cmd 域控制关节，读取 state 域获取反馈。
    """

    SHM_SPLINE_PATH = "/spline_shm"
    SHM_IMU_PATH    = "/imu_shm"
    SHM_SPLINE_SIZE = 1024 * 10
    SHM_IMU_SIZE    = 1024

    def __init__(self):
        self._spline_shm: mmap.mmap | None = None
        self._imu_shm: mmap.mmap | None = None
        self._cmd: SplineCmd | None = None
        self._state: SplineState | None = None
        self._imu: ImuData | None = None

    # ---------- 初始化 / 销毁 ----------

    def init(self):
        """打开共享内存，准备控制。"""
        self._spline_shm = self._open_shm(self.SHM_SPLINE_PATH, self.SHM_SPLINE_SIZE)
        self._imu_shm    = self._open_shm(self.SHM_IMU_PATH, self.SHM_IMU_SIZE)

        # 将 mmap 映射到 ctypes 结构体上
        self._cmd   = SplineCmd.from_buffer(self._spline_shm, 0)
        self._state = SplineState.from_buffer(self._spline_shm, sizeof(SplineCmd))
        self._imu   = ImuData.from_buffer(self._imu_shm, 0)

    def close(self):
        """关闭共享内存。"""
        for shm in (self._spline_shm, self._imu_shm):
            if shm is not None:
                shm.close()

    def __enter__(self):
        self.init()
        return self

    def __exit__(self, *args):
        self.close()

    # ---------- 内部控制 ----------

    @staticmethod
    def _open_shm(path: str, size: int) -> mmap.mmap:
        """打开或创建 POSIX 共享内存。"""
        fd = os.open(f"/dev/shm{path}", os.O_RDWR)
        shm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        os.close(fd)
        return shm

    # ---------- 发送命令 ----------

    def set_leg(self, leg: int, *,
                abad: dict | None = None,
                hip:  dict | None = None,
                knee: dict | None = None,
                foot: dict | None = None):
        """
        设置单条腿的关节控制参数。

        参数:
            leg: 腿索引 (0=FR, 1=FL, 2=RR, 3=RL)
            abad/hip/knee/foot: dict, 可包含以下键:
                p_des (float): 目标角度 (rad)
                v_des (float): 目标速度 (rad/s)
                kp    (float): 比例增益
                kd    (float): 微分增益
                t_ff  (float): 前馈扭矩 (N·m)

        示例:
            ll.set_leg(0, knee=dict(p_des=-2.0, kp=80, kd=1))
        """
        joints = {"abad": abad, "hip": hip, "knee": knee, "foot": foot}
        for joint_name, params in joints.items():
            if params is None:
                continue
            jc = getattr(self._cmd.legs[leg], joint_name)
            for key, value in params.items():
                setattr(jc, key, float(value))

        self._cmd.legs[leg].flags = 1

    def set_all_legs(self, *,
                     abad: dict | None = None,
                     hip:  dict | None = None,
                     knee: dict | None = None,
                     foot: dict | None = None):
        """对 4 条腿设置相同的关节参数。"""
        for leg in range(4):
            self.set_leg(leg, abad=abad, hip=hip, knee=knee, foot=foot)

    def send_command(self):
        """通知守护进程消费本次控制命令 (consumer_flags[0] = 1)。"""
        self._cmd.consumer_flags[CONSUMER_CONTROL] = 1

    # ---------- 读取状态 ----------

    def read_state(self) -> SplineState:
        """返回当前 4 条腿的关节状态。"""
        return self._state

    def get_joint_angles(self, joint: str = "knee") -> list[float]:
        """
        获取 4 条腿指定关节的当前角度。

        参数:
            joint: "abad" | "hip" | "knee" | "foot"

        返回:
            [FR, FL, RR, RL] 角度 (rad)
        """
        return [getattr(self._state.legs[i], joint).p for i in range(4)]

    def get_joint_velocities(self, joint: str = "knee") -> list[float]:
        """获取 4 条腿指定关节的当前角速度。"""
        return [getattr(self._state.legs[i], joint).v for i in range(4)]

    def get_joint_torques(self, joint: str = "knee") -> list[float]:
        """获取 4 条腿指定关节的当前扭矩。"""
        return [getattr(self._state.legs[i], joint).t for i in range(4)]

    def state_available(self) -> bool:
        """检查守护进程是否已更新状态数据。"""
        return self._state.consumer_flags[CONSUMER_CONTROL] != 0

    def ack_state(self):
        """消费者读取状态后清零标志。"""
        self._state.consumer_flags[CONSUMER_CONTROL] = 0

    # ---------- 急停 ----------

    def emergency_stop(self):
        """
        急停：所有关节 kp=0, kd=3.0，进入纯阻尼模式。
        需持续发送约 3 秒 (1500 次 × 2ms) 以平稳卸力。
        """
        for leg in range(4):
            for joint_name in ("abad", "hip", "knee", "foot"):
                jc = getattr(self._cmd.legs[leg], joint_name)
                jc.kp = 0.0
                jc.kd = 3.0
            self._cmd.legs[leg].flags = 1

    # ---------- IMU ----------

    def read_imu(self) -> dict:
        """读取 IMU 数据。"""
        return {
            "timestamp": self._imu.timestamp[0] | (self._imu.timestamp[1] << 32),
            "acc":  list(self._imu.acc),
            "gyro": list(self._imu.gyro),
            "q":    list(self._imu.q),   # [w, x, y, z]
        }


# ============================================================
# 关节名称常量
# ============================================================
ABAD = "abad"
HIP  = "hip"
KNEE = "knee"
FOOT = "foot"


# ============================================================
# 便捷函数
# ============================================================

def create_stand_command(kp: float = 80, kd: float = 1) -> dict:
    """返回站立姿态的关节参数。"""
    return {
        ABAD: dict(p_des=0.0,  kp=kp, kd=kd),
        HIP:  dict(p_des=1.4,  kp=kp, kd=kd),
        KNEE: dict(p_des=-2.4, kp=kp, kd=kd),
        FOOT: dict(p_des=0.0,  kp=0,  kd=0),  # 足部不控制
    }


def create_squat_command(kp: float = 80, kd: float = 1) -> dict:
    """返回蹲下姿态的关节参数。"""
    return {
        ABAD: dict(p_des=0.0,  kp=kp, kd=kd),
        HIP:  dict(p_des=0.8,  kp=kp, kd=kd),
        KNEE: dict(p_des=-1.5, kp=kp, kd=kd),
        FOOT: dict(p_des=0.0,  kp=0,  kd=0),
    }


# ============================================================
# 使用示例
# ============================================================
if __name__ == "__main__":
    import time

    ll = LowLevel()
    ll.init()

    try:
        # 等待守护进程开始回写状态
        print("等待电机数据...")
        while not ll.state_available():
            time.sleep(0.01)
        ll.ack_state()

        print("开始站立控制...")
        stand = create_stand_command()

        # 2 秒站起
        t_start = time.time()
        while time.time() - t_start < 2.0:
            for leg in range(4):
                ll.set_leg(leg, **stand)
            ll.send_command()
            time.sleep(0.002)

        # 2 秒蹲下
        print("开始蹲下...")
        squat = create_squat_command()
        t_start = time.time()
        while time.time() - t_start < 2.0:
            for leg in range(4):
                ll.set_leg(leg, **squat)
            ll.send_command()
            time.sleep(0.002)

        # 急停
        print("急停中...")
        ll.emergency_stop()
        for _ in range(1500):
            ll.send_command()
            time.sleep(0.002)

    except KeyboardInterrupt:
        print("用户中断，执行急停...")
        ll.emergency_stop()
        for _ in range(1500):
            ll.send_command()
            time.sleep(0.002)
    finally:
        ll.close()
        print("已关闭共享内存。")