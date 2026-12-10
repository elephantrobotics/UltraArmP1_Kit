import socket
import time
from contextlib import contextmanager
from pymycobot import UltraArmP1
import math

# ==================== 全局配置 ====================

A_ROBOT_PORT = "COM5"  # A 机械臂串口号
B_ROBOT_PORT = "COM6"  # B 机械臂串口号

# 拆码垛起始方向
DIRECTION = "LEFT_TO_RIGHT"  

# A、B 机械臂码垛起始点坐标
A_PALLETIZING_COORD = [-43.96, -271.76, -68.43, -75]
B_PALLETIZING_COORD = [-43.99, 271.04, -74.12, 75]

# A、B 机械臂在传送带上的抓取坐标
A_CONVEYOR_GRAB_COORD = [228.19, -128.0, 20.59, -29.29]
B_CONVEYOR_GRAB_COORD = [226.97, 145.74, 16.24, 32.03]

A_CONVEYOR_PLACE_ANGLE=[-1.15, 24.36, 112.06, 0.11]#木块在A机械臂传送带的放置角度
B_CONVEYOR_PLACE_ANGLE=[-1.15, 24.36, 112.06, 0.11]#木块在B机械臂传送带的放置角度

# 木块个数
BLOCK_COUNT = 12 

# 机械臂运动速度 
ROBOT_SPEED = 40  

# A、B 机械臂拆垛 Z 轴方向偏移
A_ARM_GRAB_Z_OFFSETS = 0  
B_ARM_GRAB_Z_OFFSETS= 0  

# 木块码放间距
SPACING = 15



# ==================== 高精度计时器 ====================

class CycleTimer:
    """节拍计时统计器，按阶段累计耗时，并支持每轮实时输出。"""

    def __init__(self):
        self.stage_times = {
            "拆垛阶段": [],
            "运输阶段": [],
            "码垛阶段": [],
        }
        # 记录当前这一轮三个阶段的最新耗时。
        self.last_round = {
            "拆垛阶段": None,
            "运输阶段": None,
            "码垛阶段": None,
        }

    def add(self, stage_name, elapsed):
        """记录指定阶段的耗时。"""
        if stage_name not in self.stage_times:
            self.stage_times[stage_name] = []

        self.stage_times[stage_name].append(elapsed)
        self.last_round[stage_name] = elapsed

    def reset_last_round(self):
        """每轮开始前清空本轮耗时，避免残留上一轮数据。"""
        for stage in self.last_round:
            self.last_round[stage] = None

    def print_last_round(self):
        """输出本轮三个阶段的耗时及其占比。"""
        stages = ["拆垛阶段", "运输阶段", "码垛阶段"]
        times = [self.last_round.get(stage) for stage in stages]

        # 如果三个阶段没有全部记录到，则不输出。
        if any(elapsed is None for elapsed in times):
            return

        total = sum(times)
        if total <= 0:
            return

        print("-" * 40)

        for stage, elapsed in zip(stages, times):
            percent = elapsed / total * 100.0
            print(f"{stage}  {elapsed:>5.1f}s  占比 {percent:>4.0f}%")

        print("-" * 40)

    def summary(self):
        """返回各阶段平均、最快、最慢耗时及占比。"""
        result = {}
        total_avg = 0.0

        for stage, times in self.stage_times.items():
            if not times:
                result[stage] = {
                    "avg": 0.0,
                    "min": 0.0,
                    "max": 0.0,
                    "percent": 0.0,
                }
                continue

            avg = sum(times) / len(times)
            result[stage] = {
                "avg": avg,
                "min": min(times),
                "max": max(times),
                "percent": 0.0,
            }
            total_avg += avg

        if total_avg > 0:
            for stage in result:
                result[stage]["percent"] = (
                    result[stage]["avg"] / total_avg * 100.0
                )

        return result, total_avg

    def print_report(self, rounds):
        """以文本表格形式输出节拍分析报告。"""
        result, total_avg = self.summary()

        print("\n" + "=" * 52)
        print(f"节拍分析（{rounds} 轮平均）:")
        print("=" * 52)
        print(f"{'阶段':<10}{'平均耗时':>10}{'最快':>7}{'最慢':>8}{'占比':>8}")
        print("-" * 52)

        bottleneck_stage = None
        bottleneck_avg = -1.0

        for stage in ["拆垛阶段", "运输阶段", "码垛阶段"]:
            item = result.get(stage, {})
            avg = item.get("avg", 0.0)
            min_time = item.get("min", 0.0)
            max_time = item.get("max", 0.0)
            percent = item.get("percent", 0.0)

            print(
                f"{stage:<10}"
                f"{avg:>9.2f}s"
                f"{min_time:>9.2f}s"
                f"{max_time:>9.2f}s"
                f"{percent:>8.1f}%"
            )

            if avg > bottleneck_avg:
                bottleneck_avg = avg
                bottleneck_stage = stage

        print("-" * 52)
        print(f"三阶段平均总耗时: {total_avg:.2f}s")
        print("=" * 52 + "\n")


@contextmanager
def cycle_timer(timer: CycleTimer, stage_name: str):
    """计时上下文管理器，自动累计指定阶段的执行耗时。

    用法：
        with cycle_timer(timer, "拆垛阶段"):
            ...
    """
    start_time = time.perf_counter()

    try:
        yield
    finally:
        elapsed = time.perf_counter() - start_time
        timer.add(stage_name, elapsed)


# ==================== 机械臂类 ====================

class Robot(UltraArmP1):
    """UltraArmP1 机械臂控制类。"""

    def __init__(
        self,
        port,
        robot_id="B",
        baudrate=1000000,
        timeout=0.05,
        debug=False,
        _internal_mode=False,
    ):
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

        self.clear_error_status()
        self.set_pump_state(2)
        self.set_conveyor_stop()
        self.set_end_button_enable()

        for joint_id in range(1, 5):
            self.set_collision_threshold(joint_id, 30)

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def grab(self, result):
        """控制机械臂抓取拆垛木块。"""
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

        print(f"{self.robot_id}机械臂拆垛垛坐标：{result}")

        result[2] += self.grab_offsets
        print(
            f"机械臂运动状态:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        result[2] -= self.grab_offsets
        print(
            f"机械臂运动状态:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        self.set_pump_state(0)
        time.sleep(2)

        result[2] += self.grab_offsets
        print(
            f"机械臂运动状态:"
            f"{self.set_coords(result, self.robot_speed)}"
        )

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )
        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.conveyor_place_angle, self.robot_speed)}"
        )

        self.set_pump_state(1)
        time.sleep(1)
        self.set_pump_state(2)
        time.sleep(2)

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def take(self):
        """控制机械臂从传送带取走木块。"""
        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

        temp_coord = self.conveyor_coord.copy()
        temp_coord[2] += self.take_offsets
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        temp_coord[2] -= self.take_offsets
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        self.set_pump_state(0)
        time.sleep(2)

        temp_coord[2] += self.take_offsets
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )

    def place(
        self,
        x_offset=15,
        y_offset=15,
    ):
        """控制机械臂将木块放置到码垛位置。"""
        if self.count>=12:
            raise ValueError("码垛的木块数量最多是12个")
        x_spacing = self.block_size + x_offset

        if self.robot_id == "B":
            y_spacing = -(self.block_size + y_offset)
        else:
            y_spacing = self.block_size + y_offset

        layer = self.count // (self.row_count * self.col_count)
        layer_index = self.count % (self.row_count * self.col_count)
        col = layer_index // self.row_count
        row = layer_index % self.row_count

        temp_coord = self.palletizing_coord.copy()
        temp_coord[0] += row * x_spacing
        temp_coord[1] += col * y_spacing
        temp_coord[2] += layer * self.layer_height

        temp_coord[2] += self.place_offsets
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        temp_coord[2] -= self.place_offsets
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        self.set_pump_state(1)   # 释放
        time.sleep(1)            # 等木块落稳
        self.set_pump_state(2)   # 关闭
        time.sleep(2)
        temp_coord[2] += self.place_offsets+20
        temp_coord = [round(value, 2) for value in temp_coord]

        print(
            f"机械臂运动状态:"
            f"{self.set_coords(temp_coord, self.robot_speed)}"
        )

        self.set_pump_state(2)
        self.count += 1

        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.temp_angle, self.robot_speed)}"
        )
        print(
            f"机械臂运动状态:"
            f"{self.set_angles(self.init_angle, self.robot_speed)}"
        )

    def reset_count(self):
        """重置码垛计数器。"""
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


# ==================== 拆码垛工作流 ====================

def workflow(
    depalletizing_robot,
    palletizing_robot,
    camera,
    timer,
    conveyor_belt_direction=0,
):
    """执行拆垛、运输、码垛流程，并统计各阶段耗时。"""
    palletizing_robot.reset_count()

    for index in range(BLOCK_COUNT):
        print("=" * 10)
        print("相机拍照识别")
        print("=" * 10)

        # 每轮开始前清空本轮耗时缓存。
        timer.reset_last_round()

        # ---------- 拆垛阶段：拍照并抓取木块 ----------
        with cycle_timer(timer, "拆垛阶段"):
            if depalletizing_robot.robot_id == "A":
                coords = camera.get_block_position(1)
            else:
                coords = camera.get_block_position(2)

            if coords:
                print("机械臂开始拆垛")
                depalletizing_robot.grab(coords[0])

        # 相机未识别到木块时，跳过本轮运输和码垛。
        if not coords:
            print("未识别到木块，跳过本轮运输与码垛")
            continue

        # ---------- 运输阶段：传送带启动并等待限位开关 ----------
        with cycle_timer(timer, "运输阶段"):
            b_arm.set_conveyor_control(
                1,
                conveyor_belt_direction,
                125,
                0,
            )

            print("传送带启动")

            deadline = time.monotonic() + 30
            while palletizing_robot.get_limit_switch_state() != 1:
                if time.monotonic() >= deadline:
                    b_arm.set_conveyor_stop()
                    raise TimeoutError("接收端30秒未到位，本次搬运结束")
                time.sleep(0.1)

            time.sleep(3)

            print("检测到木块，传送带停止")

            b_arm.set_conveyor_stop()

        # ---------- 码垛阶段：取件并放置木块 ----------
        with cycle_timer(timer, "码垛阶段"):
            print("机械臂开始码垛")

            palletizing_robot.take()
            palletizing_robot.place(SPACING,SPACING)

        # 三个阶段均完成后，输出本轮节拍分布。
        timer.print_last_round()


# ==================== 主程序 ====================

if __name__ == "__main__":
    a_arm = None
    b_arm = None
    camera = None
    timer = CycleTimer()
    rounds = 5 #运行总次数
    

    try:
        answer = input("确认工位清空，输入y后，按回车键开始：").strip().lower()
        if answer != "y":
            raise SystemExit("已取消")       
        a_arm = Robot(A_ROBOT_PORT, "A")
        b_arm = Robot(B_ROBOT_PORT, "B")
        camera = Percipio_Camera()

        if DIRECTION == "LEFT_TO_RIGHT":
            for round_index in range(rounds):
                print(f"第{round_index + 1}轮")

                workflow(b_arm, a_arm, camera, timer, 1)

                print("=" * 10)
                print("换向拆码垛")
                print("=" * 10)

                workflow(a_arm, b_arm, camera, timer, 0)

        elif DIRECTION == "RIGHT_TO_LEFT":
            for round_index in range(rounds):
                print(f"第{round_index + 1}轮")

                workflow(a_arm, b_arm, camera, timer, 0)

                print("=" * 10)
                print("换向拆码垛")
                print("=" * 10)

                workflow(b_arm, a_arm, camera, timer, 1)

        else:
            print(f"错误：不支持的拆码垛方向 {DIRECTION}")

        # 输出节拍分析报告。
        timer.print_report(rounds)

    except Exception as error:
        print(f"捕获到错误: {error}")

    finally:        
        # 停止 A 、B机械臂
        for arm in (a_arm, b_arm):
            if arm is None:
                continue
            try:
                arm.stop()
            except Exception as error:
                print(f"机械臂停止失败：{error}")

        # 停止传送带
        if b_arm is not None:
            try:
                b_arm.set_conveyor_stop()
            except Exception as error:
                print(f"传送带停止失败：{error}")

        # 关闭相机连接
        if camera is not None:
            try:
                camera.close()
            except Exception as error:
                print(f"相机连接关闭失败：{error}")

        print("请确认设备已停；若吸盘持物，支撑物料后再人工释放。")

