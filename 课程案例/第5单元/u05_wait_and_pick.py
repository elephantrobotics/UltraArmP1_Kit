import time
from pymycobot import UltraArmP1


# ============================================================
# 设备与运动参数配置
# ============================================================

# B 机械臂串口号
B_ARM = UltraArmP1("com6")

# 等待物料到位的超时时间，单位：秒
TIMEOUT = 30

# 机械臂运动速度
ROBOT_SPEED = 40

# 机械臂初始角度
INIT_ANGLE = [0, 0, 90, 0]

# 机械臂过渡点角度
TEMP_ANGLE = [60, 0, 110, 0]

# 木块抓取坐标
PICK_COORD = [222.78, 143.13, 14.17, 33.15]

# 木块放置坐标
PLACE_COORD = [-43.99, 271.04, -82.35, 75]


# ============================================================
# 木块抓取与放置
# ============================================================

def pick_and_place(pick: list, place: list):
    """搬运单个木块。

    Args:
        pick (list): 木块抓取坐标。
        place (list): 木块放置坐标。
    """
    tmp_coord1 = pick.copy()
    tmp_coord2 = place.copy()

    # 机械臂移动到初始角度
    print("机械臂运动状态：",B_ARM.set_angles(INIT_ANGLE, ROBOT_SPEED))

    # 移动到抓取点上方
    print("移动到抓取点上方")

    tmp_coord1[2] += 40
    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord1, ROBOT_SPEED))

    # 移动到抓取点
    tmp_coord1[2] -= 40
    print("移动到抓取点")

    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord1, ROBOT_SPEED))

    # 打开吸泵，抓取木块
    print("打开吸泵")

    B_ARM.set_pump_state(0)
    time.sleep(2)

    # 抬升木块
    tmp_coord1[2] += 40
    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord1, ROBOT_SPEED))

    # 移动到放置点上方
    print("移动到放置点上方")

    print("机械臂运动状态：",B_ARM.set_angles(TEMP_ANGLE, ROBOT_SPEED))

    tmp_coord2[2] += 50
    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord2, ROBOT_SPEED))

    # 移动到放置点
    print("移动到放置点")

    tmp_coord2[2] -= 50
    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord2, ROBOT_SPEED))

    # 关闭吸泵，释放木块
    print("关闭吸泵")

    B_ARM.set_pump_state(1)
    time.sleep(2)

    B_ARM.set_pump_state(2)

    # 抬升并返回初始位置
    tmp_coord2[2] += 50
    print("机械臂运动状态：",B_ARM.set_coords(tmp_coord2, ROBOT_SPEED))

    print("机械臂运动状态：",B_ARM.set_angles(TEMP_ANGLE, ROBOT_SPEED))
    print("机械臂运动状态：",B_ARM.set_angles(INIT_ANGLE, ROBOT_SPEED))

    # 释放临时变量引用
    tmp_coord1 = None
    tmp_coord2 = None


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    B_ARM.set_end_button_enable()
    # 启动传送带
    print("传送带启动...")
    B_ARM.set_conveyor_control(1, 0, 125, 0)

    run_flag = True
    start_time = time.monotonic()

    # 等待传感器检测到物料
    while B_ARM.get_limit_switch_state() != 1:
        if time.monotonic() - start_time > TIMEOUT:
            run_flag = False
            break
        time.sleep(0.1)

    # 根据检测结果执行后续操作
    if run_flag:
        time.sleep(2)

        B_ARM.set_conveyor_stop()
        print("检测到物料到位，传送带停止")

        pick_and_place(PICK_COORD, PLACE_COORD)
    else:
        B_ARM.set_conveyor_stop()
        print(f"超过{TIMEOUT}秒未检测到木块")