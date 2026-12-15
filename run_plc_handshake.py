import socket
import time
import _thread
import threading
from pymycobot import UltraArmP1
import math
import os
import sys
# ============================================================
# 全局配置常量
# ============================================================

A_ROBOT_PORT = "COM6"  # A 机械臂串口号
B_ROBOT_PORT = "COM3"  # B 机械臂串口号

# A、B 机械臂码垛起始点坐标
A_PALLETIZING_COORD = [-43.96, -291.76, -65.43, -75]
B_PALLETIZING_COORD = [-43.99, 281.04, -68.12, 75]
# A、B 机械臂在传送带上的抓取坐标
A_CONVEYOR_GRAB_COORD = [246.0, -152.23, 18.58, -29.29]
B_CONVEYOR_GRAB_COORD = [247.96, 128.37, 20.82, 32.03]

A_CONVEYOR_PLACE_ANGLE=[-1.15, 24.36, 112.06, 0.11]#木块在A机械臂传送带的放置角度
B_CONVEYOR_PLACE_ANGLE=[-1.15, 24.36, 112.06, 0.11]#木块在B机械臂传送带的放置角度

# 机械臂运动速度
ROBOT_SPEED = 100

# 木块个数
BLOCK_COUNT = 12 

# A、B 机械臂拆垛 Z 轴方向偏移
A_ARM_GRAB_Z_OFFSETS = 0
B_ARM_GRAB_Z_OFFSETS = 0

# 木块码放间距
SPACING = 15

a_arm = None
b_arm = None
camera = None
stop_reason = ""


# ============================================================
# 机械臂控制类
# ============================================================

class Robot(UltraArmP1):
    """双机械臂拆垛与码垛控制类。"""

    def __init__(
        self,
        port,
        robot_id="B",
        baudrate=1000000,
        timeout=0.05,
        debug=False,
        _internal_mode=False,
    ):
        """初始化机械臂及相关参数。

        Args:
            port: 机械臂串口号。
            robot_id: 机械臂标识，使用 A 或 B。
            baudrate: 串口波特率。
            timeout: 通信超时时间。
            debug: 是否启用调试模式。
            _internal_mode: UltraArmP1 内部模式参数。
        """
        super().__init__(
            port,
            baudrate,
            timeout,
            debug,
            _internal_mode,
        )

        self.robot_id = robot_id
        self.init_angle = [0, 0, 90, 0]
        self.robot_speed = ROBOT_SPEED
        self.row_count = 3
        self.col_count = 2
        self.layer_height = 30
        self.block_size = 30
        self.count = 0
        self.grab_offsets=60
        self.take_offsets=40
        self.place_offsets=30

        if self.robot_id == "B":
            self.temp_angle = [90, 0, 95, 0]
            self.palletizing_coord = B_PALLETIZING_COORD.copy()
            self.conveyor_coord = B_CONVEYOR_GRAB_COORD.copy()
            self.z_offsets = B_ARM_GRAB_Z_OFFSETS
            self.conveyor_place_angle=B_CONVEYOR_PLACE_ANGLE
        else:
            self.temp_angle = [-90, 0, 95, 0]
            self.palletizing_coord = A_PALLETIZING_COORD.copy()
            self.conveyor_coord = A_CONVEYOR_GRAB_COORD.copy()
            self.z_offsets = A_ARM_GRAB_Z_OFFSETS
            self.conveyor_place_angle=A_CONVEYOR_PLACE_ANGLE

        # 初始化机械臂状态
        self.clear_error_status()
        self.set_pump_state(2)
        self.set_conveyor_stop()
        self.set_end_button_enable()
        self.inint_io()

        # 设置各关节碰撞阈值
        for joint_id in range(1, 5):
            self.set_collision_threshold(joint_id, 30)

        print(
            f"{self.robot_id}机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def inint_io(self):
        self.set_base_io_output(6,1,0)
        for i in range(1,5):
            self.set_base_io_output(i,0,0)
        
        

    def grab(self, result):
        """控制机械臂抓取木块并放置到传送带。

        Args:
            result: 木块拆垛坐标列表，包含 X、Y、Z。
        """
        
        if not isinstance(result, (list, tuple)) or len(result) != 3:
            raise ValueError("视觉坐标必须是[X, Y, Z]")
        result = [float(value) for value in result]  # 新列表，保留原始数据
        if not all(math.isfinite(value) for value in result):
            raise ValueError("视觉坐标包含无效数字")

        print(
            f"{self.robot_id}机械臂关节运动到过渡点:"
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

        # 移动到拆垛点上方
        result[2] += self.grab_offsets
        print(
            f"{self.robot_id}机械臂坐标运动到拆垛点上方:"  
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 移动到拆垛点
        result[2] -= self.grab_offsets
        print(
            f"{self.robot_id}机械臂坐标运动到拆垛点:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 抓取木块
        self.set_pump_state(0)
        time.sleep(2)

        # 抬升木块
        result[2] += self.grab_offsets
        print(
            f"{self.robot_id}机械臂坐标运动到拆垛点上方:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        # 移动到过渡点和初始点
        print(
            f"{self.robot_id}机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"{self.robot_id}机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        # 移动到传送带放料点
        print(
            f"{self.robot_id}机械臂关节运动到传送带放料点:"
            f"{self.set_angles(self.conveyor_place_angle, self.robot_speed)}"
        )

        # 释放木块
        self.set_pump_state(1)
        time.sleep(1)
        self.set_pump_state(2)
        time.sleep(2)
        # 返回初始点
        print(
            f"{self.robot_id}机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def take(self):
        """控制机械臂从传送带抓取木块。"""
        
        print(
            f"{self.robot_id}机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        temp_coord = self.conveyor_coord.copy()

        # 移动到传送带取料点上方
        temp_coord[2] += self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"{self.robot_id}机械臂坐标运动到传送带取料点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 移动到传送带取料点
        temp_coord[2] -= self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"{self.robot_id}机械臂坐标运动到传送带取料点:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 抓取木块
        self.set_pump_state(0)
        time.sleep(2)

        # 抬升木块
        temp_coord[2] += self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"{self.robot_id}机械臂坐标运动到传送带取料点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        print(
            f"{self.robot_id}机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )

    def place(self, x_offset=15, y_offset=15):
        """控制机械臂将木块放置到码垛位置。

        Args:
            x_offset: X 轴方向的码垛间距，默认 15 毫米。
            y_offset: Y 轴方向的码垛间距，默认 15 毫米。
        """
        
        if self.count>=12:
            raise ValueError("码垛的木块数量最多是12个")
        x_spacing = self.block_size + x_offset

        if self.robot_id == "B":
            y_spacing = -(self.block_size + y_offset)
        else:
            y_spacing = self.block_size + y_offset

        # 计算当前木块所在层、行和列
        layer = self.count // 6
        layer_index = self.count % 6
        col = layer_index // self.row_count
        row = layer_index % self.row_count

        # 计算码垛坐标
        temp_coord = self.palletizing_coord.copy()
        temp_coord[0] += row * x_spacing
        temp_coord[1] += col * y_spacing
        temp_coord[2] += layer * self.layer_height

        # 移动到码垛点上方
        temp_coord[2] += self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(f"{self.robot_id}机械臂码垛坐标:{temp_coord}")
        print(
            f"{self.robot_id}机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"{self.robot_id}机械臂坐标运动到码垛点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 移动到码垛点
        temp_coord[2] -= self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"{self.robot_id}机械臂坐标运动到码垛点:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        # 释放木块
        print(f"{self.robot_id}机械臂关闭吸泵")
        self.set_pump_state(1)   # 释放
        time.sleep(1)            # 等木块落稳
        self.set_pump_state(2)   # 关闭
        time.sleep(2)
        # 抬升机械臂
        temp_coord[2] += self.place_offsets+20
        temp_coord = [round(x, 2) for x in temp_coord]

        print(
            f"{self.robot_id}机械臂坐标运动到码垛点上方:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        self.count += 1

        # 返回过渡点和初始点
        print(
            f"{self.robot_id}机械臂关节运动到过渡点:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"{self.robot_id}机械臂关节运动到初始点:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def reset_count(self):
        """复位码垛计数器。"""
        self.count = 0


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


def stop_interrupting():
    """监控 A、B 机械臂停止 IO；触发时向主线程发送 KeyboardInterrupt。"""
    global stop_reason

    while True:
        try:
            # 任意一台机械臂的 IO 4 为 1，立即请求主线程退出
            if (b_arm.get_base_io_state(4) == 1 or
                    a_arm.get_base_io_state(4) == 1):
                stop_reason = "检测到 A/B 机械臂停止信号（IO 4 = 1）"
                print(f"\n{stop_reason}，正在退出主程序...")
                _thread.interrupt_main()
                return

        except Exception as error:
            # 监控通信异常时按故障处理，避免主程序失去停止监控
            stop_reason = f"停止信号监控线程发生异常：{error}"
            print(f"\n{stop_reason}，正在请求主程序退出...")
            _thread.interrupt_main()
            return

        time.sleep(0.01)


# ============================================================
# 拆垛与码垛工作流程
# ============================================================

def workflow(
    depalletizing_robot,
    palletizing_robot,
    camera,
    conveyor_belt_direction=0,
):
    """执行双机械臂拆垛与码垛流程。

    Args:
        depalletizing_robot: 拆垛机械臂。
        palletizing_robot: 码垛机械臂。
        camera: Percipio 相机实例。
        conveyor_belt_direction: 传送带运行方向，默认为 0。
    """
    palletizing_robot.reset_count()

    for i in range(BLOCK_COUNT):
        print("=" * 20)
        print("相机拍照识别")
        print("=" * 20)

        # 根据拆垛机械臂选择相机工程
        if depalletizing_robot.robot_id == "A":
            coords = camera.get_block_position(1)
        else:
            coords = camera.get_block_position(2)

        if not coords:
            print("识别异常，请排查相机工程运行状态")
            continue

        print("机械臂开始拆垛")
        
        depalletizing_robot.grab(coords[0])

        depalletizing_robot.set_base_io_output(6, 1, 1)

        print("等待传送带方向信号")

        while depalletizing_robot.get_base_io_state(3) != conveyor_belt_direction^1:
            time.sleep(1)

        print("等待传送带启动信号")
        # time.sleep(1)
        depalletizing_robot.set_base_io_output(6, 1, 0)

        while depalletizing_robot.get_base_io_state(2) !=1:
            time.sleep(1)

        print("传送带启动")
        
        # 启动传送带
        b_arm.set_conveyor_control(
            1,
            conveyor_belt_direction,
            125,
            0,
        )

        print("传感器开始检测")
        deadline = time.monotonic() + 30
        while palletizing_robot.get_base_io_state(1) != 1:
            if time.monotonic() >= deadline:
                b_arm.set_conveyor_stop()
                raise TimeoutError("接收端30秒未到位，本次搬运结束")
            time.sleep(0.1)
        
        time.sleep(2)

        print("检测到木块，传送带停止")

        b_arm.set_conveyor_stop()
        print("机械臂开始码垛")
        palletizing_robot.take()
        palletizing_robot.place(SPACING, SPACING)

        palletizing_robot.set_base_io_output(6, 1, 1)
        time.sleep(1)
        palletizing_robot.set_base_io_output(6, 1, 0)


# ============================================================
# 主程序入口
# ============================================================

if __name__ == "__main__":
    a_arm = None
    b_arm = None
    camera = None
    stop_thread = None

    try:
        answer = input("确认工位清空，输入y后，按回车键开始：").strip().lower()
        if answer != "y":
            raise SystemExit("已取消")
        # 初始化 A、B 机械臂和相机
        a_arm = Robot(A_ROBOT_PORT, "A")
        b_arm = Robot(B_ROBOT_PORT, "B")
        camera = Percipio_Camera()

        # 启动停止信号监控线程
        stop_thread = threading.Thread(
            target=stop_interrupting,
            name="stop-monitor",
            daemon=True,
        )
        stop_thread.start()

        time.sleep(2)
        print("等待启动信号")

        while b_arm.get_base_io_state(1) != 1:
            time.sleep(0.1)

        while True:
            # B 机械臂拆垛，A 机械臂码垛
            workflow(b_arm, a_arm, camera, 1)

            print("=" * 20)
            print("换向拆码垛")
            print("=" * 20)

            # A 机械臂拆垛，B 机械臂码垛
            workflow(a_arm, b_arm, camera, 0)

    except KeyboardInterrupt:
        # _thread.interrupt_main() 会让主线程收到 KeyboardInterrupt
        print(f"\n主线程收到中断：{stop_reason or '用户按下 Ctrl+C'}")

    except Exception as error:
        print(f"主线程捕获到错误：{type(error).__name__}: {error}")

    finally:
        print("\n开始执行设备清理...")

        # 停止 A、B 机械臂
        for arm in (a_arm, b_arm):
            if arm is None:
                continue
            try:
                arm.stop()
                arm.inint_io()
                print(f"{arm.robot_id}机械臂已执行停止与 IO 复位")
            except Exception as error:
                print(
                    f"{getattr(arm, 'robot_id', '未知')}"
                    f"机械臂停止失败: {error}"
                )

        # 停止传送带
        if b_arm is not None:
            try:
                b_arm.set_conveyor_stop()
                print("传送带已发送停止指令")
            except Exception as error:
                print(f"传送带停止失败: {error}")

        # 关闭相机连接
        if camera is not None:
            try:
                camera.close()
                print("相机连接已关闭")
            except Exception as error:
                print(f"相机连接关闭失败: {error}")

        print("请确认设备已停；若吸盘持物，支撑物料后再人工释放。")
