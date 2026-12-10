import json
import re
import socket
import time
from pymycobot import UltraArmP1
import math


# ============================================================
# 全局配置常量
# ============================================================

# B 机械臂串口号
ROBOT_PORT = "COM6"

# 机械臂运动速度
ROBOT_SPEED = 40

# 木块拆垛数量
UNSTACK_COUNT = 12

# 木块在传送带上的放置角度
CONVEYOR_PLACE_ANGLE = [-1.31, 7.91, 115.83, 0.26]

# 机械臂拆垛 Z 轴方向偏移
ARM_GRAB_Z_OFFSETS = 0


# ============================================================
# 机械臂控制类
# ============================================================

class Robot(UltraArmP1):
    """机械臂拆垛与传送带放料控制类。"""

    def __init__(
        self,
        port,
        baudrate=1000000,
        timeout=0.05,
        debug=False,
        _internal_mode=False,
    ):
        """初始化机械臂及相关参数。"""
        super().__init__(
            port,
            baudrate,
            timeout,
            debug,
            _internal_mode,
        )

        self.init_angle = [0, 0, 90, 0]
        self.robot_speed = ROBOT_SPEED
        self.conveyor_place_angle = CONVEYOR_PLACE_ANGLE
        self.temp_angle = [90, 0, 95, 0]
        self.z_offsets = ARM_GRAB_Z_OFFSETS
        self.grab_offsets=60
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

    def grab(self, result: list):
        """控制机械臂抓取木块并放置到传送带。

        Args:
            result (list): 木块拆垛坐标，包含 X、Y、Z。
        """

        if not isinstance(result, (list, tuple)) or len(result) != 3:
            raise ValueError("视觉坐标必须是[X, Y, Z]")
        result = [float(value) for value in result]  # 新列表，保留原始数据
        if not all(math.isfinite(value) for value in result):
            raise ValueError("视觉坐标包含无效数字")

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        pose = self.get_coords_info()
        if not isinstance(pose, (list, tuple)) or len(pose) < 4:
            raise RuntimeError("末端位姿读取失败，取消抓取")
        yaw = float(pose[3])
        if not math.isfinite(yaw):
            raise RuntimeError("末端方向无效，取消抓取")

        result[2] += self.z_offsets
        result.append(yaw)
        result = [round(value, 2) for value in result]

        print(f"机械臂拆垛坐标：{result}")

        # 移动到拆垛点上方
        result[2] += self.grab_offsets
        print(
            f"机械臂坐标运动到拆垛点上方:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 移动到拆垛点
        result[2] -= self.grab_offsets
        print(
            f"机械臂坐标运动到拆垛点:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 启动吸泵，抓取木块
        self.set_pump_state(0)
        time.sleep(2)

        # 抬升木块
        result[2] += self.grab_offsets
        print(
            f"机械臂坐标运动到拆垛点上方:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 移动到过渡点和初始点
        print(
            f"机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        # 移动到传送带放料点
        print(
            f"机械臂关节运动到传送带放料点:"
            f"{self.set_angles(self.conveyor_place_angle, self.robot_speed)}"
        )

        # 释放木块
        self.set_pump_state(1)
        time.sleep(1)
        self.set_pump_state(2)
        time.sleep(2)
        # 返回初始点
        print(
            f"机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )


# ============================================================
# Percipio 相机 TCP 通信类
# ============================================================

class Percipio_Camera:
    """通过 TCP 与 Percipio 相机进行通信。"""

    def __init__(self, host="127.0.0.1", port=50000,timeout=5):
        """初始化 TCP 客户端并连接相机。"""
        self.client = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM,
        )
        self.client.settimeout(timeout)
        self.client.connect((host, port))

    def photo(self, number=1):
        """触发相机工程。

        Args:
            number (int, optional): 相机工程编号，默认为 1。

        Returns:
            bool: 相机工程运行成功返回 True，否则返回 False。
        """
        send_str = f"101,{number},0,0,0,0,0,0,0,0"
        expected_recv = "101,1102"

        self.client.sendall(send_str.encode())
        recv_data = self.client.recv(1024).decode("utf-8").strip()

        if recv_data != expected_recv:
            print("工程错误")
            return False

        return True

    def get_block_position(self, number=2):
        """获取目标木块的抓取坐标。

        Args:
            number (int, optional): 相机工程编号，默认为 2。

        Returns:
            list: 木块坐标列表，每个元素为 [x, y, z]。
        """
        photo_flag = self.photo(number)

        if not photo_flag:
            return []

        send_str = f"102,{number}"
        self.client.sendall(send_str.encode())

        data = self.client.recv(1024).decode("utf-8").strip()

        if data == "102,1002":
            return []
        parts = data.split(",")
        if len(parts) < 5 or parts[0:2] != ["102", "1100"]:
            raise ValueError("视觉应答格式或状态不正确")

        group_count = int(parts[3])
        group_size = 8
        start_index = 4
        expected_len = 5 + group_count * group_size
        if group_count < 0 or len(parts) != expected_len:
            raise ValueError("视觉应答字段不完整，取消抓取")
        if parts[2] != "1":
            raise RuntimeError("视觉点还没取完，先补读，再抓取")
        result = []

        for i in range(group_count):
            offset = start_index + i * group_size

            # 每组第 1 个字段为标志位，第 2、3、4 个字段为 XYZ
            try:
                x = float(parts[offset + 1])
                y = float(parts[offset + 2])
                z = float(parts[offset + 3])
            except ValueError:
                print(f"数据错误：第 {i + 1} 组数据无法转换为浮点数")
                return None

            result.append([x, y, z])

        return result
    
    def close(self):
        """关闭相机 TCP 连接。"""
        self.client.close()


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    arm = None
    camera = None

    try:
        answer = input("确认工位清空，输入y后，按回车键开始：").strip().lower()
        if answer != "y":
            raise SystemExit("已取消")
        # 初始化机械臂和相机
        arm = Robot(ROBOT_PORT)
        camera = Percipio_Camera()

        # 循环执行拆垛任务
        for i in range(UNSTACK_COUNT):
            print("=" * 20)
            print("相机开始拍照")
            print("=" * 20)

            coords = camera.get_block_position()

            if coords and len(coords) > 0:
                print("机械臂开始拆垛")

                # 抓取第一个目标
                arm.grab(coords[0])

                # 启动传送带
                arm.set_conveyor_control(1, 1, 125, 0)
                print("传送带启动")

                time.sleep(3)

                # 停止传送带
                print("传送带停止")
                arm.set_conveyor_stop()

            else:
                print("识别异常，请排查相机工程运行状态")

    except Exception as error:
        print(f"捕获到错误: {error}")

    finally:
        # 停止机械臂及传送带相关操作
        if arm is not None:
            arm.stop()
            arm.set_conveyor_stop()
            
        # 关闭相机 TCP 连接
        if camera is not None:
            camera.client.close()