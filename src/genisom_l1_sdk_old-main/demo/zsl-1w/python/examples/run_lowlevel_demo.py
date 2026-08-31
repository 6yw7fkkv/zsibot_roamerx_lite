"""
ZSL-1w 底层关节控制 Demo
用法: python run_lowlevel_demo.py [stand|squat|wave|stop]
"""

import sys
import time
from lowlevel import LowLevel, create_stand_command, create_squat_command


def lerp(a, b, t):
    """线性插值"""
    return a + (b - a) * t


def smooth_transition(ll, target_pose: dict, duration: float = 2.0):
    """
    从当前角度平滑过渡到目标姿态。

    参数:
        ll:         LowLevel 实例
        target_pose: create_stand_command() 或 create_squat_command() 的返回值
        duration:   过渡时间 (秒)
    """
    # 记录起始角度
    start_angles = {}
    for joint in ("abad", "hip", "knee", "foot"):
        start_angles[joint] = [getattr(ll._state.legs[i], joint).p for i in range(4)]

    steps = int(duration / 0.002)
    for step in range(steps):
        t = step / steps  # 0 → 1
        for leg in range(4):
            ll.set_leg(leg, **{
                joint: dict(
                    p_des=lerp(start_angles[joint][leg], target_pose[joint]["p_des"], t),
                    kp=target_pose[joint]["kp"],
                    kd=target_pose[joint]["kd"],
                )
                for joint in ("abad", "hip", "knee", "foot")
            })
        ll.send_command()
        time.sleep(0.002)


def cmd_stand(ll):
    """站起"""
    print("→ 站立中...")
    stand = create_stand_command()
    smooth_transition(ll, stand, duration=2.0)
    print("  站立完成，保持姿态...")
    for _ in range(1000):
        for leg in range(4):
            ll.set_leg(leg, **stand)
        ll.send_command()
        time.sleep(0.002)


def cmd_squat(ll):
    """蹲下"""
    print("→ 蹲下中...")
    squat = create_squat_command()
    smooth_transition(ll, squat, duration=2.0)
    print("  蹲下完成，保持姿态...")
    for _ in range(1000):
        for leg in range(4):
            ll.set_leg(leg, **squat)
        ll.send_command()
        time.sleep(0.002)


def cmd_wave(ll):
    """抬右前腿挥手"""
    print("→ 抬右前腿...")
    for _ in range(400):
        ll.set_leg(0, knee=dict(p_des=-1.0, kp=80, kd=1))
        for leg in range(1, 4):
            ll.set_leg(leg, knee=dict(p_des=-2.4, kp=80, kd=1))
        ll.send_command()
        time.sleep(0.002)

    print("  放回...")
    for _ in range(400):
        ll.set_leg(0, knee=dict(p_des=-2.4, kp=80, kd=1))
        ll.send_command()
        time.sleep(0.002)


def cmd_stop(ll):
    """急停"""
    print("→ 急停（阻尼卸力 3 秒）...")
    ll.emergency_stop()
    for _ in range(1500):
        ll.send_command()
        time.sleep(0.002)
    print("  已停止。")


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "stand"

    with LowLevel() as ll:
        # 等待守护进程
        print("等待电机数据...")
        while not ll.state_available():
            time.sleep(0.01)
        ll.ack_state()
        print("已连接！\n")

        # 打印当前关节角度
        for joint in ("abad", "hip", "knee"):
            angles = ll.get_joint_angles(joint)
            print(f"  当前 {joint}: {[f'{a:.2f}' for a in angles]}")

        # 执行命令
        {
            "stand": cmd_stand,
            "squat": cmd_squat,
            "wave": cmd_wave,
            "stop": cmd_stop,
        }[cmd](ll)

        print("\n完成。")


if __name__ == "__main__":
    main()