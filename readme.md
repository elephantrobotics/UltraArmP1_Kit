# 智能工业流水线教育套件首次使用指南

本指南面向套件首次搭建与运行，目的为快速完成双向循环运行效果展示。

## 一、核对物料

### 1. 套件主体
| 类别 | 物料 | 数量 | 用途 |
| --- | --- | --- | --- |
| 执行设备 | P1机械臂 | 2台 | 拆垛与码垛 |
| 末端工具 | 垂直吸泵及气管 | 2套 | 吸取木块 |
| 视觉设备 | 图漾3D相机及支架 | 2套 | 获取物料抓取位姿 |
| 标定工具 | 标定板 | 1个 | 手眼标定 |
| 输送设备 | 传送带及驱动电机 | 1套 | 双向输送 |
| 检测设备 | 红外线传感器及固定槽 | 2套 | 检测两端物料 |
| 实训物料 | 木块 | 12个 | 搬运与码垛 |
| 控制设备 | PLC | 1个 | 控制 |
| 交互设备 | 按钮盒 | 1个 | 触发与接收信号 |

### 2. 供电、通信与授权附件

| 类别 | 配件明细 | 用途 |
| --- | --- | --- |
| P1连接附件 | 12 V电源适配器2套；USB长线4根；扩展坞1个； | 机械臂供电与通信 |
| 软件授权附件 | RVS加密狗1个 | 图漾视觉软件授权 |
| PLC连接附件 | 24 V电源适配器1套；杜邦线2套 | PLC供电与通信 |

## 二、硬件安装

### 1. 机械臂安装

将两个ultraArmP1用螺丝固定在底板上

<img src="./img/p0.png" style="zoom: 40%">

<img src="./img/p1.png" style="zoom: 40%">

### 2. 相机安装

将两个相机模组对准卡槽，再用螺丝固定

<img src="./img/p2.png" style="zoom: 40%">

<img src="./img/p3.png" style="zoom: 40%">

### 3. 吸泵安装

将机械臂末端的快换接头往上推，将吸泵对准位置，再将快换接头往下压

<img src="./img/p4.png" style="zoom: 40%">

<img src="./img/p5.png" style="zoom: 40%">

再把气管插入机械臂气管口

<img src="./img/p6.png" style="zoom: 40%">

### 4. 传送带安装

将传送带的四个脚架插入到固定槽中，注意传送带的电机要靠近B区一侧

<img src="./img/p7.png" style="zoom: 40%">

<img src="./img/p8.png" style="zoom: 40%">

<img src="./img/p9.png" style="zoom: 50%">

### 5. 线材整理

将传感器线和传送带线藏进线槽内

<img src="./img/p10.png" style="zoom: 40%">

注意相机的接口处要朝机台外侧，若是不对，需要调整一下，记录下相机的SN码，用于区分A、B区相机
<img src="./img/p11.png" style="zoom: 37%">

接入Type-C线，可用扎带将线进行整理

<img src="./img/p12.png" style="zoom: 40%">

将一侧传感器线和传送带线接入B区机械臂底座接口，再接入电源线和通讯线

<img src="./img/p13.png" style="zoom: 40%">

再将另一侧传感器线和接入A区机械臂底座接口，再接入电源线和通讯线

<img src="./img/p14.png" style="zoom: 40%">

整理好线后，把线槽盖板盖上

<img src="./img/p15.png" style="zoom: 40%">

把相机线和机械臂通讯线接入到拓展坞中，再把拓展坞接入到电脑

<img src="./img/p16.png" style="zoom: 40%">

### 6. 安装效果展示

<img src="./img/p17.png" style="zoom: 40%">


## 三、准备软件与环境

按下表链接完成Python开发环境和图漾RVS软件安装及授权。可使用PyCharm或VS Code打开Python程序；myStudio Pro用于点动、示教和图形化编程，运行本指南中的Python示例时可按需安装。

| 软件配置 | 用途 | 官方入口 |
| --- | --- | --- |
| Python环境搭建（必要） | 安装Python、PyCharm与pymycobot | [查看安装说明](https://docs.elephantrobotics.com/docs/ultraArm-P1-cn/C-FunctionsAndApplications/6-SoftwareDevelopment/6.1-python/1_download.html) |
| 图漾RVS安装与授权（必要） | 安装视觉软件并使用加密狗授权 | [查看安装与授权说明](https://doc.percipio.xyz/RVS2027/zh/latest/overview/install-and-license.html) |
| P1使用手册（首次运行中非必要） | 查阅设备操作与扩展应用 | [查看使用手册](https://docs.elephantrobotics.com/docs/ultraArm-P1-cn/) |
| P1 Python API（必要） | 查阅接口参数与返回值 | [查看API说明](https://docs.elephantrobotics.com/docs/ultraArm-P1-cn/C-FunctionsAndApplications/6-SoftwareDevelopment/6.1-python/2_API.html) |
| myStudio Pro（首次运行中非必要） | 基础控制与编程平台 | [查看首次使用说明](https://docs.elephantrobotics.com/docs/ultraArm-P1-cn/C-FunctionsAndApplications/5-BasicApplication/5.3-myStudioPro/5.3.1-firstUse.html) |

**软件文件夹说明**：

<img src="./img/p49.png" style="zoom: 40%">

**pymycobot库安装指令**：

```bash
pip install pymycobot== 4.0.7
```

## 四、机械臂功能自检

### 1. 机械臂串口号确认
打开设备管理器，通过拔插机械臂的通讯线，来确定A、B区机械臂的串口号

<img src="./img/p18.png" style="zoom: 40%">

打开u01_self_check.py脚本，填入A、B区机械臂的串口号，运行脚本，根据代码提示完成功能自检

<img src="./img/p45.png" style="zoom: 40%">


## 五、手眼标定


打开RVS相机工程，按照下面操作，根据SN码确定A、B相机，下面以A区相机为例，B区相机可按照此步骤操作

<img src="./img/7.png" style="zoom: 50%">

<img src="./img/8.png" style="zoom: 50%">

<img src="./img/9.png" style="zoom: 50%">

将标定板对准码垛区域的螺丝孔位卡住

<img src="./img/p19.png" style="zoom: 90%">

再根据下面的操作完成标定

<img src="./img/10.png" style="zoom: 50%">

<img src="./img/11.png" style="zoom: 50%">

<img src="./img/12.png" style="zoom: 50%">

<img src="./img/13.png" style="zoom: 50%">

<img src="./img/14.png" style="zoom: 50%">

这里以B相机标定为例，若标定A相机则选择A相机的SN码

<img src="./img/p22.png" style="zoom: 50%">

标定板类型选择RCCB-28

<img src="./img/p23.png" style="zoom: 50%">

<img src="./img/p24.png" style="zoom: 50%">

打开record_calibration_pose.py,将串口号修改成标定机械臂的串口号，然后运行脚本，按下键盘CTRL+C键可结束程序

<img src="./img/p35.png" style="zoom: 50%">

按住机械臂末端按钮，手动拖动机械臂依次到标定板上的标定点1，2，3，获取机械臂的位姿，标定时机械臂末端要稍微往下压,标定时标定板不能移动，否则会影响标定精度

<img src="./img/p36.png" style="zoom: 50%">

将机械臂的坐标填入此处

<img src="./img/p25.png" style="zoom: 50%">

将机械臂在标定板的标定点1，2，3获取的位姿填入到点1，2，3

<img src="./img/p26.png" style="zoom: 50%">

<img src="./img/p27.png" style="zoom: 50%">

<img src="./img/p28.png" style="zoom: 50%">

<img src="./img/p29.png" style="zoom: 50%">

在点击按钮前，要将机械臂移动到相机拍照区域以外，确保标定板能被完整拍到

<img src="./img/p30.png" style="zoom: 50%">

<img src="./img/p31.png" style="zoom: 50%">

<img src="./img/p32.png" style="zoom: 50%">


关闭标定窗口，根据相机的SN码和标定时间，加载标定文件

<img src="./img/p33.png" style="zoom: 50%">

<img src="./img/p34.png" style="zoom: 50%">


## 六、python 双向循环功能展示

将两个机械臂位姿调整至下图，避免限位或是发生碰撞，将12个木块人手码放在B区

<img src="./img/p17.png" style="zoom: 40%">

打开run_exhibition_cycle.py脚本，将A、B机械臂的实际串口号填入到脚本中，然后运行脚本即可

<img src="./img/p37.png" style="zoom: 40%">

**注意事项**：可按键盘的CTRL+C结束程序，若想重新运行程序，需要把12个木块人手码放在B区，并把机械臂调整到安全区域再运行程序



## 七、PLC&python 双向循环功能展示

### 1. PLC模块安装

将PLC和按钮控制盒放在两个机械臂中间

<img src="./img/p38.png" style="zoom: 40%">

可将两个机械臂先断电，然后再将杜邦线分别插进A、B机械臂底部的IO口

<img src="./img/p39.png" style="zoom: 40%">

根据接线图，将传送带两侧的传感器的线从机械臂拔出，接入到PLC上，再根据线号，把PLC接入到机械臂的杜邦线上，最后把线藏进线槽里面

<img src="./img/p40.png" style="zoom: 40%">

将两个机械臂位姿调整至下图，避免限位或是发生碰撞，将12个木块人手码放在B区

<img src="./img/p41.png" style="zoom: 40%">

打开run_plc_handshake.py脚本，将A、B机械臂的实际串口号填入到脚本中，然后运行脚本

<img src="./img/p42.png" style="zoom: 40%">

先长按按钮盒的复位键3秒，进行信号复位

<img src="./img/p43.png" style="zoom: 40%">

再长按按钮盒的启动键3秒，便触发启动信号，机械臂便开始工作

<img src="./img/p44.png" style="zoom: 40%">

**注意事项** ：可按键盘的CTRL+C或按住按钮控制盒的停止按钮结束程序，若想重新运行程序，需要把12个木块人手码放在B区，并把机械臂调整到安全区域再运行程序，之后依次按住复位键3秒，启动键3秒


## 八、点位调整
下面为A、B机械臂在码垛区域的坐标位置、传送带取料坐标位置、传送带放料关节角度位置的示意图，可根据实际运行效果，利用myStudio Pro的控制面板进行示教，对脚本的点位进行调整，坐标通常只需调整XYZ值，RZ值无需调整

码垛区域的坐标位置示意图

<img src="./img/p48.png" style="zoom: 40%">

传送带取料坐标位置示意图

<img src="./img/p47.png" style="zoom: 40%">

传送带放料关节角度位置示意图

<img src="./img/p46.png" style="zoom: 40%">

