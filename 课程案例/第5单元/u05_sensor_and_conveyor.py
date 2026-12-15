import threading
import time
from pymycobot import UltraArmP1


# ============================================================
# 设备配置
# ============================================================

# B 机械臂串口号
B_ARM = UltraArmP1("COM6")

# 传送带运输速度
MOVE_SPEED = 125

# 键盘事件标志位
STOP_FLAG = False


# ============================================================
# 键盘事件监听
# ============================================================

def wait_for_enter():
    """等待用户按下回车键。"""
    global STOP_FLAG

    input()
    STOP_FLAG = True


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    B_ARM.set_end_button_enable()
    # 在后台线程中等待回车
    t = threading.Thread(
        target=wait_for_enter,
        daemon=True,
    )
    t.start()

    # --------------------------------------------------------
    # 阶段一：传感器检测
    # --------------------------------------------------------
    print("阶段一：传感器检测")

    while not STOP_FLAG:
        print("请在此期间用手遮挡传感器验证状态变化,按下键盘回车键则开始测试传送带功能")
        print("传感器状态：", B_ARM.get_limit_switch_state())

        time.sleep(1)

    # --------------------------------------------------------
    # 阶段二：传送带运动
    # --------------------------------------------------------
    print("阶段二：传送带运动")

    # 传送带正向运动 3 秒
    print("传送带正向运动3秒")

    B_ARM.set_conveyor_control(1, 1, MOVE_SPEED, 0)
    time.sleep(3)

    B_ARM.set_conveyor_stop()

    # 传送带停止 1 秒
    print("传送带停止运动1秒")
    time.sleep(1)

    # 传送带反向运动 3 秒
    print("传送带反向运动3秒")

    B_ARM.set_conveyor_control(1, 0, MOVE_SPEED, 0)
    time.sleep(3)

    B_ARM.set_conveyor_stop()