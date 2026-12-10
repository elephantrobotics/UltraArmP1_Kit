import time
from pymycobot import UltraArmP1


# B 机械臂串口号
ARM = UltraArmP1("com6")

# 吸泵吸气和吹气时间，单位：秒
SLEEP_TIME = 3


def pump_test():
    """测试吸泵的吸气和吹气功能。"""
    ARM.set_pump_state(0)

    print("请观察是否吸住了物料")
    time.sleep(SLEEP_TIME)

    ARM.set_pump_state(1)
    time.sleep(SLEEP_TIME)

    ARM.set_pump_state(2)


if __name__ == "__main__":
    ARM.set_end_button_enable()
    pump_test()