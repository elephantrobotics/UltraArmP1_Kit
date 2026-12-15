import time
from pymycobot import UltraArmP1


# ============================================================
# 机械臂配置
# ============================================================

# B 机械臂串口号
ARM = UltraArmP1("com6")

# 机械臂运行速度
ROBOT_SPEED = 40

# 门型运动抬升高度，单位：mm
SAFE_HEIGHT = 50

# 木块抓取坐标
PICK_COORD = [-1.76, 219.57, -75.08, 90.54]

# 木块放置坐标
PLACE_COORD = [-2.23, 277.17, -75.89, 90.54]

# 机械臂零位角度
ZERO_ANGLE = [0, 0, 90, 0]

# 机械臂过渡点角度
TEMP_ANGLE = [90, 0, 90, 0]


# ============================================================
# 木块抓取与放置
# ============================================================

def pick_and_place(pick: list, place: list):
    """搬运单个木块。

    Args:
        pick (list): 木块抓取坐标。
        place (list): 木块放置坐标。
    """
    tmp1 = pick.copy()
    tmp2 = place.copy()

    # 1. 移动到抓取点上方
    print("1.移动到抓取点上方")

    tmp1[2] += SAFE_HEIGHT
    tmp1 = [round(x, 2) for x in tmp1]
    print("机械臂运动状态：",ARM.set_coords(tmp1, ROBOT_SPEED))

    # 2. 移动到抓取点
    print("2.移动到抓取点")

    tmp1[2] -= SAFE_HEIGHT
    tmp1 = [round(x, 2) for x in tmp1]
    print("机械臂运动状态：",ARM.set_coords(tmp1, int(ROBOT_SPEED / 2)))

    # 3. 吸泵吸气抓取
    print("3.吸泵吸气抓取")

    ARM.set_pump_state(0)
    time.sleep(2)

    # 4. 抬升回抓取点上方
    print("4.抬升回抓取点上方")

    tmp1[2] += SAFE_HEIGHT
    tmp1 = [round(x, 2) for x in tmp1]
    print("机械臂运动状态：",ARM.set_coords(tmp1, ROBOT_SPEED))

    # 5. 移动到放置点上方
    print("5.移动到放置点上方")

    tmp2[2] += SAFE_HEIGHT
    tmp2 = [round(x, 2) for x in tmp2]
    print("机械臂运动状态：",ARM.set_coords(tmp2, ROBOT_SPEED))

    # 6. 移动到放置点
    print("6.移动到放置点")

    tmp2[2] -= SAFE_HEIGHT
    tmp2 = [round(x, 2) for x in tmp2]
    print("机械臂运动状态：",ARM.set_coords(tmp2, int(ROBOT_SPEED / 2)))

    # 7. 吸泵释放
    print("7.吸泵释放")

    ARM.set_pump_state(1)
    time.sleep(1)

    ARM.set_pump_state(2)
    time.sleep(1)

    # 抬升离开放置点
    tmp2[2] += SAFE_HEIGHT
    tmp2 = [round(x, 2) for x in tmp2]
    print("机械臂运动状态：",ARM.set_coords(tmp2, ROBOT_SPEED))

    # 释放临时变量引用
    tmp1 = tmp2 = None


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    ARM.set_end_button_enable()
    # 等待用户确认物料已放置
    print("抓取点已放好物料？输入y，按回车键开始")
    if input().strip().lower() != "y":
        raise SystemExit("已取消")
    if len(PICK_COORD) != len(PLACE_COORD):
        raise ValueError("抓取点和放置点数量不一致")
    # 机械臂关节运动到零位
    print("机械臂运动状态：",ARM.set_angles(ZERO_ANGLE, ROBOT_SPEED))

    # 机械臂运动到过渡点
    print("机械臂运动状态：",ARM.set_angles(TEMP_ANGLE, ROBOT_SPEED))

    # 执行木块搬运
    pick_and_place(PICK_COORD, PLACE_COORD)

    # 搬运结束，机械臂返回零位
    print("机械臂运动状态：",ARM.set_angles(ZERO_ANGLE, ROBOT_SPEED))

    print("搬运完成！机械臂已回安全位")