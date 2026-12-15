from pymycobot import UltraArmP1
import socket
import time
import logging
import os
from datetime import datetime


A_Robot_Port="COM6"#A机械臂串口号
B_Robot_Port="COM3"#B机械臂串口号

A_Palletizing_Coord=[-43.96, -291.76, -65.43, -75]#A机械臂码垛起始点坐标
B_Palletizing_Coord=[-43.99, 281.04, -68.12, 75]#B机械臂码垛起始点坐标
A_Conveyor_Grab_Coord=[246.0, -152.23, 18.58, -29.29]#A机械臂在木块在传送带抓取坐标
B_Conveyor_Grab_Coord=[247.96, 128.37, 20.82, 32.03]#B机械臂在木块在传送带抓取坐标
A_Conveyor_Place_Angle=[-1.15, 24.36, 112.06, 0.11]#木块在A机械臂传送带的放置角度
B_Conveyor_Place_Angle=[-1.15, 24.36, 112.06, 0.11]#木块在B机械臂传送带的放置角度
Robot_Speed=100#机械臂运动速度
B_Arm_Grab_Z_Offsets=0#B机械臂拆垛Z轴方向偏移
A_Arm_Grab_Z_Offsets=0#A机械臂拆垛Z轴方向偏移
B_Arm=None#B机械臂实例化对象
A_Arm=None#A机械臂实例化对象

LOG_FILE = None
def get_logger(name="app"):

    global LOG_FILE


    if LOG_FILE is None:

        os.makedirs(
            "logs",
            exist_ok=True
        )

        t = datetime.now().strftime(
            "%Y-%m-%d_%H-%M-%S"
        )

        LOG_FILE = os.path.join(
            "logs",
            f"run_{t}.log"
        )


    logger = logging.getLogger(name)

    logger.setLevel(logging.INFO)


    # 关键：
    # 所有logger只使用root handler
    if not logging.getLogger().handlers:


        formatter = logging.Formatter(
            "%(asctime)s | %(levelname)s | %(name)s | %(message)s"
        )


        file_handler=logging.FileHandler(
            LOG_FILE,
            encoding="utf-8"
        )

        file_handler.setFormatter(
            formatter
        )


        console=logging.StreamHandler()

        console.setFormatter(
            formatter
        )


        root=logging.getLogger()

        root.setLevel(logging.INFO)

        root.addHandler(file_handler)
        root.addHandler(console)
 

    return logger

logger = get_logger("Main")

class Robot(UltraArmP1):
    def __init__(self, port,robot_id="B", baudrate=1000000, timeout=0.05, debug=False, _internal_mode=False):
        super().__init__(port, baudrate, timeout, debug, _internal_mode)
        self.init_angle=[0,0,90,0]
        self.robot_speed=Robot_Speed
        self.row_count = 3
        self.col_count = 2
        self.layer_height=30
        self.block_size=30
        self.count=0
        self.robot_id=robot_id
        self.grab_offsets=60
        self.take_offsets=40
        self.place_offsets=30
        
        if self.robot_id=="B":
            self.temp_angle=[90, 0, 95, 0]
            self.palletizing_coord=B_Palletizing_Coord
            self.conveyor_coord=B_Conveyor_Grab_Coord
            self.z_offsets=B_Arm_Grab_Z_Offsets
            self.conveyor_place_angle=B_Conveyor_Place_Angle
    
        else:
            self.temp_angle=[-90, 0, 95, 0]
            self.palletizing_coord=A_Palletizing_Coord
            self.conveyor_coord=A_Conveyor_Grab_Coord
            self.z_offsets=A_Arm_Grab_Z_Offsets
            self.conveyor_place_angle=A_Conveyor_Place_Angle
        self.clear_error_status()
        self.set_pump_state(2)
        self.set_conveyor_stop()
        self.set_end_button_enable()
        for i in range(1,5):
            self.set_collision_threshold(i,30)
        logger.info(f"{self.robot_id}机械臂关节运动到初始点:{self.set_angles(self.init_angle,self.robot_speed)}")

    def grab(self,result):
        """用于机械臂对木块拆垛

        Args:
            result (list): 木块拆垛坐标
        """
        logger.info(f"{self.robot_id}机械臂关节运动到过度点:{self.set_angles(self.temp_angle,self.robot_speed)}")
        yaw=None
        while yaw is None:
            yaw=self.get_coords_info()[-1]
        result[2]+=self.z_offsets
        
        result.append(yaw)
        result=[round(x, 2) for  x in result]
        logger.info(f"{self.robot_id}机械臂拆垛垛坐标:{result}")
        result[2]+=self.grab_offsets
        logger.info(f"{self.robot_id}机械臂坐标运动到拆垛点上方:{self.set_coords(result,self.robot_speed)}")           
        result[2]-=self.grab_offsets
        logger.info(f"{self.robot_id}机械臂坐标运动到拆垛点:{self.set_coords(result,self.robot_speed)}")
        self.set_pump_state(0)
        logger.info(f"{self.robot_id}机械臂开启吸泵")
        time.sleep(2)
        result[2]+=self.grab_offsets
        logger.info(f"{self.robot_id}机械臂坐标运动到拆垛点上方:{self.set_coords(result,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关节运动到过度点:{self.set_angles(self.temp_angle,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关节运动到初始点:{self.set_angles(self.init_angle,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关节运动到传送带放料点:{self.set_angles(self.conveyor_place_angle,self.robot_speed)}")  
        logger.info(f"{self.robot_id}机械臂关闭吸泵")       
        self.set_pump_state(1)
        time.sleep(1)
        self.set_pump_state(2)
        time.sleep(1)
        logger.info(f"{self.robot_id}机械臂关节运动到初始点:{self.set_angles(self.init_angle,self.robot_speed)}")
        


    def take(self):
        """
        用于机械臂在传送带取走木块
        """
                
        logger.info(f"{self.robot_id}机械臂关节运动到初始点:{self.set_angles(self.init_angle,self.robot_speed)}")
        temp_coord=self.conveyor_coord.copy()
        temp_coord[2]+=self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂坐标运动到传送带取料点上方:{self.set_coords(temp_coord,self.robot_speed)}")
        temp_coord[2]-=self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂坐标运动到传送带取料点:{self.set_coords(temp_coord,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂开启吸泵")
        self.set_pump_state(0)
        time.sleep(2)
        temp_coord[2]+=self.take_offsets
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂坐标运动到传送带取料点上方:{self.set_coords(temp_coord,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关节运动到过度点:{self.set_angles(self.temp_angle,self.robot_speed)}")
        temp_coord=None 
        

    def place(self,x_offset=15,y_offset=15):
        """用于机械臂对木块码垛

        Args:
            x_offset (int, optional): X轴方向的码垛间距,默认为15毫米.
            y_offset (int, optional): Y轴方向的码垛间距,默认为15毫米.
        """
        
        if self.count>=12:
            raise ValueError("码垛的木块数量最多是12个")
        x_spacing=self.block_size+x_offset
        if self.robot_id=="B":
            y_spacing=-(self.block_size+y_offset)  
        else:
            y_spacing=self.block_size+y_offset
        layer = self.count // 6
        layer_index = self.count % 6
        col = layer_index // self.row_count
        row = layer_index % self.row_count
        temp_coord=self.palletizing_coord.copy()
        temp_coord[0] = (temp_coord[0]+ row * x_spacing)
        temp_coord[1] = (temp_coord[1]+ col * y_spacing)
        temp_coord[2] = (temp_coord[2] + layer * self.layer_height)
        temp_coord[2]+=self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂码垛坐标:{temp_coord}")
        logger.info(f"{self.robot_id}机械臂关节运动到过度点:{self.set_angles(self.temp_angle,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂坐标运动到码垛点上方:{self.set_coords(temp_coord,self.robot_speed)}")
        temp_coord[2]-=self.place_offsets
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂坐标运动到码垛点:{self.set_coords(temp_coord,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关闭吸泵")
        self.set_pump_state(1)
        time.sleep(1)
        self.set_pump_state(2)
        time.sleep(2)
        temp_coord[2]+=self.place_offsets+20
        temp_coord = [round(x, 2) for x in temp_coord]
        logger.info(f"{self.robot_id}机械臂坐标运动到码垛点上方:{self.set_coords(temp_coord,self.robot_speed)}")
        self.count+=1
        logger.info(f"{self.robot_id}机械臂关节运动到过度点:{self.set_angles(self.temp_angle,self.robot_speed)}")
        logger.info(f"{self.robot_id}机械臂关节运动到初始点:{self.set_angles(self.init_angle,self.robot_speed)}")
        temp_coord=None

    def reset_count(self):
        """复位码垛计数器
        """
        self.count=0


class Percipio_Camera():
    def __init__(self,host="127.0.0.1",port=50000):
        self.client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.client.connect((host, port))
        
    def photo(self,number=1):
        """触发相机工程

        Args:
            number (int, optional): 相机工程编号.

        Returns:
            Bool: 相机工程运行结果
        """         
        send_str = f"101,{number},0,0,0,0,0,0,0,0"
        expected_recv = "101,1102"
        self.client.send(send_str.encode())
        recv_data = self.client.recv(1024).decode("utf-8").strip()
        if recv_data != expected_recv:
            print("工程错误")
            return False
        return True

    def get_block_position(self,number=2):
        """获取目标抓取坐标

        Args:
            number (int, optional): 相机工程编号.

        Returns:
            list: 目标抓取坐标列表
        """
        photo_flag=self.photo(number)
        if photo_flag:
            send_str = f"102,{number}"
            self.client.send(send_str.encode())
            data = self.client.recv(1024).decode("utf-8").strip()
            if data.strip() == "102,1002":
                return []
            try:
                parts = data.strip().split(",")
            except Exception as e:
                print(f"数据错误：{e}")
                return []

            # 至少要有前 4 位
            if len(parts) < 4:
                print("数据错误：数据长度不足")
                return []

            try:
                group_count = int(parts[3])  # 第 4 位：组数
            except ValueError:
                print("数据错误：组数不是整数")
                return []

            # 每组 8 个数据，数据从第 5 位（索引 4）开始
            group_size = 8
            start_index = 4
            expected_len = start_index + group_count * group_size

            if len(parts) < expected_len:
                print(f"数据错误：期望至少 {expected_len} 个字段，实际 {len(parts)} 个")
                return []

            result = []
            for i in range(group_count):
                offset = start_index + i * group_size
                # 每组第 1 位是标志位，跳过；第 2、3、4 位才是 XYZ
                try:
                    x = float(parts[offset + 1])
                    y = float(parts[offset + 2])
                    z = float(parts[offset + 3])
                except ValueError:
                    print(f"数据错误：第 {i + 1} 组数据无法转换为浮点数")
                    return None
                result.append([x, y, z])

            return result
        else:
            return []


def workflow(depalletizing_robot,palletizing_robot,camera,conveyor_belt_direction=0):
    """用于实现机械臂拆码垛流程

    Args:
        depalletizing_robot : 拆垛机械臂
        palletizing_robot : 码垛机械臂
        camera: 相机
        conveyor_direction (int, optional): 传送带运动方向
    """
    palletizing_robot.reset_count()
    while 1:
        
        if depalletizing_robot.robot_id=="A":
            logger.info("A相机拍照识别")
           
            coords=camera.get_block_position(1)
        else:
            logger.info("B相机拍照识别")
            coords=camera.get_block_position(2)
            
            
        if len(coords)>0:
            
            logger.info(f"{depalletizing_robot.robot_id}机械臂开始拆垛")
            depalletizing_robot.grab(coords[0])
            B_Arm.set_conveyor_control(1,conveyor_belt_direction,125,0)
            logger.info("传送带启动")
            logger.info(f"{palletizing_robot.robot_id}传感器开始检测")
            deadline = time.monotonic() + 30
            while palletizing_robot.get_limit_switch_state()!=1:
                if time.monotonic() >= deadline:
                    B_Arm.set_conveyor_stop()
                    raise TimeoutError("接收端30秒未到位，本次搬运结束")
                time.sleep(0.1)
            time.sleep(3)
            logger.info("检测到木块，传送带停止")
            B_Arm.set_conveyor_stop()
            logger.info(f"{palletizing_robot.robot_id}机械臂开始码垛")
            palletizing_robot.take()
            palletizing_robot.place()
        else:
            return 1

if __name__=="__main__":
    try:
        answer = input("确认工位清空，输入y后，按回车键开始：").strip().lower()
        if answer != "y":
            raise SystemExit("已取消")
        logger.info("==============================")
        logger.info("程序启动")
        logger.info("==============================")
        A_Arm=Robot(A_Robot_Port,"A")
        B_Arm=Robot(B_Robot_Port,"B")
        Camera=Percipio_Camera()
          
        time.sleep(4)     
        while 1:
            workflow(B_Arm,A_Arm,Camera,1)
            logger.info("="*10)
            logger.info("换向拆码垛")
            logger.info("="*10)
            workflow(A_Arm,B_Arm,Camera,0)
            
            
    except Exception as error:
        print(f"捕获到错误: {error}")          
    finally:
        logger.info("="*10)
        logger.info(f"程序结束")
        logger.info("="*10)
        B_Arm.stop()
        B_Arm.set_conveyor_stop()
        A_Arm.stop()
        print("请确认设备已停；若吸盘持物，支撑物料后再人工释放。")




    


