import sys
import time


# ============================================================
# 用户配置区
# ============================================================

A_ROBOT_PORT = "COM6"
B_ROBOT_PORT = "COM3"

# ---------------------- 激光传感器逻辑 ----------------------
SENSOR_BLOCKED_LEVEL = 1
SENSOR_CLEAR_LEVEL = 0

# ---------------------- 检测参数 ----------------------
# 传送带每次运行时间
CONVEYOR_RUN_TIME = 3.0

# 激光传感器两次操作之间的等待时间
SENSOR_WAIT_TIME = 0.5


# ============================================================
# 全局结果
# ============================================================

RESULTS = []
PRINT_FLAG=True

# ============================================================
# 通用工具函数
# ============================================================

def add_result(name, success):
    """记录检测结果。"""
    RESULTS.append((name, success))


def print_ok(message):
    """打印成功信息。"""
    print(f"[OK]   {message}")


def print_fail(message):
    """打印失败信息。"""
    print(f"[FAIL] {message}")


def print_info(message):
    """打印普通提示信息。"""
    print(f"       {message}")


def run_check(name, func):
    """执行单项检查。

    无论检查成功还是失败，都不会影响后续检测。
    """
    print()
    print(f"--- {name} ---")

    try:
        success = func()

        if success:
            add_result(name, True)
            return True

        add_result(name, False)
        return False

    except Exception as e:
        add_result(name, False)
        print_fail(f"{name}")
        print_info(f"异常：{e}")
        return False


# ============================================================
# 1. Python 版本
# ============================================================

def check_python():
    """检测安装的 Python 版本。"""
    version = sys.version_info

    version_text = (
        f"Python {version.major}."
        f"{version.minor}."
        f"{version.micro}"
    )

    # 教程要求 Python 3.6+
    if version.major >= 3 and version.minor >= 6:
        print_ok(version_text)
        return True

    print_fail(version_text)
    print_info("请安装 Python 3.6 或更高版本。")
    return False


# ============================================================
# 2. 导入 P1 API
# ============================================================

def import_p1_api():
    """导入 UltraArmP1。

    单独封装是为了避免 pymycobot 未安装时程序直接退出。
    """
    global PRINT_FLAG
    try:
        import pymycobot
        from pymycobot import UltraArmP1
        if PRINT_FLAG:
            print("pymycobot版本:",pymycobot.__version__)
            PRINT_FLAG=False
        return UltraArmP1

    except ImportError:
        print_fail("pymycobot 未安装")
        print_info("请执行：pip install pymycobot --upgrade")
        return None


# ============================================================
# 3. 左臂串口
# ============================================================

def check_left_arm():
    """检测左机械臂串口通信是否正常。"""
    UltraArmP1 = import_p1_api()

    if UltraArmP1 is None:
        return False

    arm = None

    try:
        arm = UltraArmP1(B_ROBOT_PORT)
        print("机械臂运动状态：",arm.set_angles([0,0,90,0],10))
        # 读取当前关节角度
        angles = arm.get_angles_info()
        arm.set_end_button_enable()
        if angles is None:
            print_fail("左臂串口通信失败")
            print_info(f"串口：{B_ROBOT_PORT}")
            print_info("排查：检查 USB 线、串口号、机械臂电源。")
            return False

        if not isinstance(angles, (list, tuple)):
            print_fail("左臂返回数据异常")
            print_info(f"返回值：{angles}")
            return False

        if len(angles) != 4:
            print_fail("左臂关节数据异常")
            print_info(f"返回值：{angles}")
            return False

        print_ok(f"左臂串口通信正常，{B_ROBOT_PORT}")
        print_info(f"左臂主控固件主版本号：{arm.get_system_version()}")
        print_info(f"左臂主控固件次版本号：{arm.get_modify_version()}")
        print_info(f"左臂屏幕固件主版本号：{arm.get_system_screen_version()}")
        print_info(f"左臂屏幕固件次版本号：{arm.get_screen_modify_version()}")
        print_info(f"当前关节角度：{angles}")
        return True

    except Exception as e:
        print_fail("左臂串口通信失败")
        print_info(f"串口：{B_ROBOT_PORT}")
        print_info(f"异常：{e}")
        print_info("排查：")
        print_info("1. 检查左臂 USB 线是否连接")
        print_info("2. 检查串口号是否正确")
        print_info("3. 检查机械臂是否正常上电")
        print_info("4. 检查波特率是否为 1000000")
        return False

    finally:
        # UltraArmP1 没有要求必须显式关闭，因此这里不强制调用。
        arm = None


# ============================================================
# 4. 右臂串口
# ============================================================

def check_right_arm():
    """检测右机械臂串口通信是否正常。"""
    UltraArmP1 = import_p1_api()

    if UltraArmP1 is None:
        return False

    arm = None

    try:
        arm = UltraArmP1(A_ROBOT_PORT)
        print("机械臂运动状态：",arm.set_angles([0,0,90,0],10))
        # 读取当前关节角度
        angles = arm.get_angles_info()
        arm.set_end_button_enable()
        if angles is None:
            print_fail("右臂串口通信失败")
            print_info(f"串口：{A_ROBOT_PORT}")
            print_info("排查：检查 USB 线、串口号、机械臂电源。")
            return False

        if not isinstance(angles, (list, tuple)):
            print_fail("右臂返回数据异常")
            print_info(f"返回值：{angles}")
            return False

        if len(angles) != 4:
            print_fail("右臂关节数据异常")
            print_info(f"返回值：{angles}")
            return False

        print_ok(f"右臂串口通信正常，{A_ROBOT_PORT}")
        print_info(f"右臂固件主版本号：{arm.get_system_version()}")
        print_info(f"右臂固件次版本号：{arm.get_modify_version()}")
        print_info(f"右臂屏幕固件主版本号：{arm.get_system_screen_version()}")
        print_info(f"右臂屏幕固件次版本号：{arm.get_screen_modify_version()}")
        print_info(f"当前关节角度：{angles}")


        return True

    except Exception as e:
        print_fail("右臂串口通信失败")
        print_info(f"串口：{A_ROBOT_PORT}")
        print_info(f"异常：{e}")
        print_info("排查：")
        print_info("1. 检查右臂 USB 线是否连接")
        print_info("2. 检查串口号是否正确")
        print_info("3. 检查机械臂是否正常上电")
        print_info("4. 检查波特率是否为 1000000")
        return False

    finally:
        arm = None


# ============================================================
# 5. 底座 IO 工具
# ============================================================

def create_arm(port):
    """创建 P1 对象。"""
    UltraArmP1 = import_p1_api()

    if UltraArmP1 is None:
        return None

    return UltraArmP1(port)


# ============================================================
# 6. 传送带
# ============================================================

def check_conveyor():
    """检测传送带正转和反转功能。"""
    arm = None

    try:
        arm = create_arm(B_ROBOT_PORT)

        if arm is None:
            return False

        print_info("传送带准备开始检测。")
        print_info("请确认传送带周围没有人员和障碍物。")

        input("       按 Enter 开始传送带检测...")

        # -------------------------
        # 正转
        # -------------------------
        print_info("传送带正转...")

        arm.set_conveyor_control(1, 1, 125, 0)
        time.sleep(CONVEYOR_RUN_TIME)

        arm.set_conveyor_stop()
        time.sleep(0.5)

        forward_result = input(
            "       请确认传送带是否正向转动？[y/n]："
        ).strip().lower()

        # -------------------------
        # 反转
        # -------------------------
        print_info("传送带反转...")

        arm.set_conveyor_control(1, 0, 125, 0)
        time.sleep(CONVEYOR_RUN_TIME)

        # 停止
        arm.set_conveyor_stop()
        time.sleep(0.5)

        reverse_result = input(
            "       请确认传送带是否反向转动？[y/n]："
        ).strip().lower()

        if forward_result == "y" and reverse_result == "y":
            print_ok("传送带正转/反转正常")
            return True

        print_fail("传送带正转/反转异常")
        print_info("排查：")
        print_info("1. 检查机械臂电源")
        print_info("2. 检查电机接线")

        return False

    except Exception as e:
        print_fail("传送带检测失败")
        print_info(f"异常：{e}")
        return False


# ============================================================
# 7. 激光传感器
# ============================================================

def check_laser_sensor(name, arm_port):
    """检测激光传感器的遮挡状态和电平逻辑。"""
    arm = None

    try:
        arm = create_arm(arm_port)

        if arm is None:
            return False

        print_info("请保持传感器【未遮挡】。")

        input("       确认未遮挡后按 Enter...")

        clear_level = arm.get_limit_switch_state()

        print_info(f"未遮挡状态：{clear_level}")

        print_info("请遮挡传感器。")

        input("确认已经遮挡后按 Enter...")

        blocked_level = arm.get_limit_switch_state()

        print_info(f"遮挡状态：{blocked_level}")

        # 判断状态是否发生变化
        if clear_level == blocked_level:
            print_fail(
                f"{name} 遮挡/未遮挡状态没有变化"
            )

            print_info("排查：")
            print_info("1. 检查传感器电源")
            print_info("2. 检查传感器信号线")

            return False

        # 检查电平逻辑是否符合配置
        if (
            blocked_level != SENSOR_BLOCKED_LEVEL
            or clear_level != SENSOR_CLEAR_LEVEL
        ):
            print_fail(
                f"{name} 电平逻辑与配置不一致"
            )

            print_info(
                f"当前配置："
                f"遮挡={SENSOR_BLOCKED_LEVEL}，"
                f"未遮挡={SENSOR_CLEAR_LEVEL}"
            )

            print_info(
                "如果实际逻辑相反，请修改脚本顶部的"
                " SENSOR_BLOCKED_LEVEL / SENSOR_CLEAR_LEVEL。"
            )

            return False

        print_ok(
            f"{name} 正常，"
            f"未遮挡={clear_level}，"
            f"遮挡={blocked_level}"
        )

        return True

    except Exception as e:
        print_fail(f"{name} 检测失败")
        print_info(f"异常：{e}")
        return False


def check_start_laser():
    """检测 A 端激光传感器。"""
    return check_laser_sensor(
        "A端激光传感器",
        A_ROBOT_PORT,
    )


def check_end_laser():
    """检测 B 端激光传感器。"""
    return check_laser_sensor(
        "B端激光传感器",
        B_ROBOT_PORT,
    )


# ============================================================
# 8. 吸泵
# ============================================================

def check_pump(name, arm_port):
    """检测吸泵。

    API：
        0 -> 打开
        1 -> 释放
        2 -> 关闭

    吸泵本身无法通过当前程序判断实际气流，
    因此需要操作人员观察气管口并输入 y/n。
    """
    arm = None

    try:
        arm = create_arm(arm_port)

        if arm is None:
            return False

        print_info(f"{name} 开始启动。")

        # 打开吸泵
        arm.set_pump_state(0)

        time.sleep(1)

        print_info(
            "请将手靠近吸泵气管口，"
            "确认是否能够感觉到气流。"
        )

        result = input(
            "       是否感觉到明显气流？[y/n]："
        ).strip().lower()

        # 关闭吸泵
        arm.set_pump_state(2)

        if result == "y":
            print_ok(f"{name} 正常")
            return True

        print_fail(f"{name} 未通过")
        print_info("排查：")
        print_info("1. 检查吸泵电源")
        print_info("2. 检查气管是否连接")
        print_info("3. 检查吸盘是否漏气")
        print_info("4. 检查吸泵接口")
        print_info("5. 检查吸泵是否堵塞")

        return False

    except Exception as e:
        print_fail(f"{name} 检测失败")
        print_info(f"异常：{e}")

        # 异常情况下也尝试关闭吸泵
        if arm is not None:
            try:
                arm.set_pump_state(2)
            except Exception:
                pass

        return False


def check_left_pump():
    """检测左臂吸泵。"""
    return check_pump(
        "左臂吸泵",
        B_ROBOT_PORT,
    )


def check_right_pump():
    """检测右臂吸泵。"""
    return check_pump(
        "右臂吸泵",
        A_ROBOT_PORT,
    )


# ============================================================
# 汇总
# ============================================================

def print_summary():
    """打印所有检测项目的汇总结果。"""
    print()
    print("=" * 60)
    print("                    自检结果")
    print("=" * 60)

    passed = 0

    for name, success in RESULTS:
        if success:
            print(f"[OK]   {name}")
            passed += 1
        else:
            print(f"[FAIL] {name}")

    total = len(RESULTS)

    print("-" * 60)

    if passed == total:
        print(f"环境就绪 {passed}/{total}")
    else:
        print(
            f"环境未就绪 {passed}/{total}，"
            f"请修复后重试"
        )

    print("=" * 60)


# ============================================================
# 主程序
# ============================================================

def main():
    """执行整机自检流程。"""
    print()
    print("=" * 60)
    print("             ultraArm P1 整机自检程序")
    print("=" * 60)
    print()

    print("请确认：")
    print("1. P1 已正常上电")
    print("2. 左右机械臂均已连接")
    print("4. 传送带已接线")
    print("5. 激光传感器已接线")
    print("6. 吸泵气管已连接")
    print()

    input("确认完成后按 Enter 开始自检...")

    # --------------------------------------------------------
    # 1. Python
    # --------------------------------------------------------
    run_check("Python 版本", check_python)

    # --------------------------------------------------------
    # 2. 左臂
    # --------------------------------------------------------
    run_check("左臂串口通信", check_left_arm)

    # --------------------------------------------------------
    # 3. 右臂
    # --------------------------------------------------------
    run_check("右臂串口通信", check_right_arm)

    # --------------------------------------------------------
    # 4. 传送带
    # --------------------------------------------------------
    run_check("传送带正反转", check_conveyor)

    # --------------------------------------------------------
    # 5. A 端激光
    # --------------------------------------------------------
    run_check("A端激光传感器", check_start_laser)

    # --------------------------------------------------------
    # 6. B 端激光
    # --------------------------------------------------------
    run_check("B端激光传感器", check_end_laser)

    # --------------------------------------------------------
    # 7. 左泵
    # --------------------------------------------------------
    run_check("左臂吸泵", check_left_pump)

    # --------------------------------------------------------
    # 8. 右泵
    # --------------------------------------------------------
    run_check("右臂吸泵", check_right_pump)

    # --------------------------------------------------------
    # 汇总
    # --------------------------------------------------------
    print_summary()


if __name__ == "__main__":
    main()