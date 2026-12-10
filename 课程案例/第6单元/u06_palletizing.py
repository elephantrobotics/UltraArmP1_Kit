import time
from pymycobot import UltraArmP1


# ============================================================
# 全局配置常量
# ============================================================

# B 机械臂串口号
ROBOT_PORT = "COM6"

# 机械臂运动速度
ROBOT_SPEED = 40

# 木块码垛个数
PALLETIZING_COUNT = 12

# 码垛起始点坐标
PALLETIZING_COORD = [-43.99, 271.04, -74.12, 75]

# 木块在传送带上的抓取坐标
CONVEYOR_GRAB_COORD = [226.97, 145.74, 16.24, 32.03]

# 木块码放间距
SPACING = 15


# ============================================================
# 机械臂控制类
# ============================================================

class Robot(UltraArmP1):
    """机械臂传送带取料与码垛控制类。"""

    def __init__(
        self,
        port,
        baudrate=1000000,
        timeout=0.05,
        debug=False,
        _internal_mode=False,
    ):
        """初始化机械臂及码垛参数。"""
        super().__init__(
            port,
            baudrate,
            timeout,
            debug,
            _internal_mode,
        )

        # 机械臂运动参数
        self.init_angle = [0, 0, 90, 0]
        self.robot_speed = ROBOT_SPEED
        self.temp_angle = [90, 0, 95, 0]

        # 抓取与码垛坐标
        self.palletizing_coord = PALLETIZING_COORD
        self.conveyor_coord = CONVEYOR_GRAB_COORD

        # 初始化机械臂状态
        self.clear_error_status()
        self.set_pump_state(2)
        self.set_conveyor_stop()
        self.set_end_button_enable()
        # 设置各关节碰撞阈值
        for joint_id in range(1, 5):
            self.set_collision_threshold(joint_id, 30)

        print(
            f"机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        # 码垛布局参数
        self.row_count = 3
        self.col_count = 2
        self.layer_height = 30
        self.block_size = 30

        # 已码垛木块计数
        self.count = 0
        self.take_offsets=40
        self.place_offsets=30

    def take(self):
        """控制机械臂从传送带抓取木块。"""
        print(
            f"机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        temp_coord = self.conveyor_coord.copy()

        # 移动到传送带取料点上方
        temp_coord[2] += self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂坐标运动到传送带取料点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 移动到传送带取料点
        temp_coord[2] -= self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂坐标运动到传送带取料点："
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 吸泵吸气，抓取木块
        self.set_pump_state(0)
        time.sleep(2)

        # 抬升木块
        temp_coord[2] += self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂坐标运动到传送带取料点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 移动到过渡点
        print(
            f"机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )

        temp_coord = None

    def place(self, x_offset=15, y_offset=15):
        """控制机械臂将木块放置到码垛位置。

        Args:
            x_offset (int, optional): X 轴方向的码垛间距，默认 15 毫米。
            y_offset (int, optional): Y 轴方向的码垛间距，默认 15 毫米。
        """
        if self.count>=12:
            raise ValueError("码垛的木块数量最多是12个")
        # 计算木块间距
        x_spacing = self.block_size + x_offset
        y_spacing = -(self.block_size + y_offset)

        # 计算当前木块所在层、行和列
        layer = self.count // 6
        layer_index = self.count % 6

        col = layer_index // self.row_count
        row = layer_index % self.row_count

        # 计算当前木块的码垛坐标
        temp_coord = self.palletizing_coord.copy()

        temp_coord[0] = temp_coord[0] + row * x_spacing
        temp_coord[1] = temp_coord[1] + col * y_spacing
        temp_coord[2] = temp_coord[2] + layer * self.layer_height

        temp_coord = [round(x, 2) for x in temp_coord]

        print(f"机械臂码垛坐标:{temp_coord}")

        # 移动到码垛点上方
        temp_coord[2] += self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )

        print(
            f"机械臂坐标运动到码垛点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 移动到码垛点
        temp_coord[2] -= self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂坐标运动到码垛点:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 释放木块
        self.set_pump_state(1)   # 释放
        time.sleep(1)            # 等木块落稳
        self.set_pump_state(2)   # 关闭
        time.sleep(2)

        # 抬升机械臂
        temp_coord[2] += self.place_offsets+20
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"机械臂坐标运动到码垛点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 更新码垛计数
        self.count += 1

        # 返回过渡点和初始点
        print(
            f"机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )

        print(
            f"机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        temp_coord = None


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    arm=None
    try:
        answer = input("确认工位清空，输入y后，按回车键开始：").strip().lower()
        if answer != "y":
            raise SystemExit("已取消")
        # 初始化机械臂
        arm = Robot(ROBOT_PORT)

        # 循环执行传送带取料与码垛
        for i in range(PALLETIZING_COUNT):
            print("=" * 20)
            print("请把木块放到传送带上")
            print("=" * 20)

            # 启动传送带
            arm.set_conveyor_control(1, 0, 125, 0)
            print("传送带启动")

            # 等待传感器检测到物料
            print("传感器开始检测")

            while arm.get_limit_switch_state() != 1:
                time.sleep(0.1)

            time.sleep(2)

            # 停止传送带
            print("检测到物料，传送带停止")
            arm.set_conveyor_stop()

            # 执行抓取与码垛
            print("机械臂开始码垛")
            arm.take()
            arm.place(SPACING, SPACING)

    except Exception as error:
        print(f"捕获到错误: {error}")

    finally:
        # 停止机械臂及传送带相关操作
        if arm is not None:
            arm.stop()
            arm.set_conveyor_stop()
      