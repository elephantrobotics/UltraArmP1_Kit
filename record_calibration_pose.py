from pymycobot import UltraArmP1 

Arm=UltraArmP1("com6")#填入要标定的机械臂串口号

if __name__=="__main__":
    try:
        Arm.set_end_button_enable()
        print("手动按住机械臂末端按钮即可手动拖动机械臂移动，松开机械臂末端按钮机械臂会锁住所有关节")
        print("将机械臂手动拖动到相机拍照区域")
        while 1:
            print("="*20)
            input("按下回车键后，获取机械臂位姿")
            data=Arm.get_coords_info()
            print(f"{(data[0],data[1],data[2])},{(0.0,0.0,data[3])}")
            print("将机械臂手动拖到到下一个标定位置")
    except Exception as error:
        print(f"捕获到错误: {error}")
    finally:
        Arm.set_joint_enable(0)


