import time
from pymycobot import Pro450Client

def safe_input(prompt):
    """循环读取 yes/no，返回 True/False"""
    while True:
        ans = input(prompt + " (yes/no): ").strip().lower()
        if ans in ('y', 'yes'):
            return True
        elif ans in ('n', 'no'):
            return False
        else:
            print("请输入 y/yes 或 n/no")

def read_angles(pro450, retry=3, delay=0.2):
    """读关节角度，失败重试，最终返回 None"""
    for _ in range(retry):
        angles = pro450.get_angles()
        if isinstance(angles, list):
            return angles
        time.sleep(delay)
    return None

def check_zero_position(angles, tolerance=0.5):
    """判断各关节是否都在零位容差内"""
    if angles is None:
        return False, None
    ok = all(abs(a) <= tolerance for a in angles)
    off_joints = [f"J{i+1}:{round(a,2)}°" for i,a in enumerate(angles) if abs(a) > tolerance]
    return ok, off_joints

def main():
    pro450 = Pro450Client('192.168.0.232', 4500)

    # 未上电则先上电
    if pro450.is_power_on() != 1:
        print("机器人未上电，正在上电...")
        pro450.power_on()
        time.sleep(0.02)

    if safe_input("即将放松全部关节，请扶好机械臂！输入 yes 回车后将【立即放松所有关节】"):
        pro450.set_motor_enabled(254, 0)
        time.sleep(0.02)
    else:
        print("已取消零位校准。")
        return

    # 逐个关节：只锁紧并校准当前关节，其余保持松弛
    for i in range(1, 7):
        if not safe_input(f"请手动将 J{i} 拖至零位刻度线，输入 yes 后将锁紧并校准 J{i}"):
            print(f"已取消 J{i} 及后续关节的零位校准，正在锁紧全部关节。")
            pro450.set_motor_enabled(254, 1)
            time.sleep(0.02)
            return

        pro450.set_motor_enabled(i, 1)
        time.sleep(0.02)
        pro450.set_servo_calibration(i)
        time.sleep(0.05)
        print(f"J{i} 零位校准指令已执行。")

    # 全部完成后读角度复核
    angles = read_angles(pro450)
    ok, off_joints = check_zero_position(angles)

    if ok:
        print("零位校准成功，当前角度：{}".format([round(a, 2) for a in angles]))
    else:
        print(f"零位校准失败，以下关节偏离零位：{off_joints}")

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"脚本执行异常: {e}")