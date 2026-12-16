# 第 4 步和第 5 步 MoveIt 与实物 CAN

规划配置已经接在现有模型和仿真上。这一份说明怎么在 RViz 和 Gazebo 里启动规划。实物 CAN 的批量测试见 [05-实物轨迹规划测试.md](05-实物轨迹规划测试.md)。适配器是 SLCAN，波特率用 `scripts/can0.sh` 设成 250 kbit/s，不要用下面示例里的 `ip link set ... bitrate`。

## 已经接上的部分

MoveIt 和 `joint_trajectory_controller` 已安装。`arm_controller` 是 `position_controllers/JointTrajectoryController`，动作服务器在：

```text
/arm_controller/follow_joint_trajectory
```

配置包是 `src/jxb_moveit_config`。规划组 `arm` 从 `base_link` 到 `tool0`，包含 joint1 到 joint6。运动学是 TRAC-IK，采样规划默认 RRTConnect。URDF 的根已经是 `world`，没有再加一条虚拟关节。

相邻连杆的网格在关节面上贴在一起，SRDF 里关掉了这些对的自碰撞。夹具还没加。

每次改完包都要重新编译并 source：

```bash
source /opt/ros/melodic/setup.bash
cd /home/li/desk_jxb
catkin_make
source devel/setup.bash
```

## 只在 RViz 里规划

不启动 Gazebo，轨迹只改显示：

```bash
roslaunch jxb_moveit_config demo.launch
```

RViz 左侧 MotionPlanning 里，Planning Group 选 `arm`。拖末端标记时只认位置，不锁定姿态：零位时 joint4 和 joint6 的轴重合，随意转动标记上的圆环通常没有逆解。标记旁边出现橙色的目标臂之后，再按 Plan，然后 Execute。也可以不拖标记，在 Query 里把 Goal State 选成 `ready` 或 `side`。末端盘的网格比较大，目标若插进前臂，规划会被拒绝。规划成功后，这个终端会逐点打印 joint1 到 joint6 的角度。

另开终端可以让它自己走三段：

```bash
source /home/li/desk_jxb/devel/setup.bash
rosrun jxb_moveit_config plan_demo.py
```

## 在 Gazebo 里执行规划结果

先关掉 `demo.launch` 和 `display.launch`。这个 launch 会自己打开 Gazebo，并用带规划插件的 RViz：

```bash
roslaunch jxb_moveit_config gazebo_planning.launch
```

无图形界面时：

```bash
roslaunch jxb_moveit_config gazebo_planning.launch gazebo_gui:=false use_rviz:=false
```

Plan 之后按 Execute，轨迹发给仿真里的 `arm_controller`。也可以在这个 launch 运行时执行 `plan_demo.py`。

不要和 `gazebo.launch` 再叠开一次。`gazebo_planning.launch` 已经包含它。

## 实物 CAN 的结构

六个电机都在同一条 CAN 总线上，每个电机一个节点号。ROS 侧建议做成一个硬件接口，而不是六个互不相关的节点。这样 `controller_manager` 和仿真用的是同一套控制器。

```
MoveIt 或 上位机
    | follow_joint_trajectory
arm_controller          关节空间轨迹，单位弧度
    |
controller_manager
    | read():  六个关节的位置、速度
    | write(): 六个关节的位置命令
jxb_hw                  以后新增的包
    | 弧度 <-> 电机内部单位
SocketCAN can0
    | 节点 1 .. 节点 6
六个电机
```

仿真时，`read/write` 的对面是 Gazebo。实物时，对面换成 `jxb_hw`。URDF、关节名、MoveIt 配置保持一份。

`jxb_hw` 里要做的事：

1. 打开 SocketCAN，例如 `can0`。
2. 按周期读每个节点的位置反馈，乘上方向和比例，加上零位偏移，得到弧度。
3. 把控制器写下的弧度按同一套比例编码，发给对应节点。
4. 某个节点超时或进故障时，向 `controller_manager` 报告，并停止继续发运动命令。

传动标签里的 `mechanicalReduction` 现在是 1。关节单位已经是输出轴弧度，减速比放在 `jxb_hw` 的换算里，避免 URDF 和驱动各乘一次。

## 协议两种走法

参数表见 [01-模型从哪来.md](01-模型从哪来.md) 的电机采集表。

**CANopen，电机支持 CiA 402 位置模式**

用 `ros_canopen`。每个节点一份 EDS，对象字典里的目标位置、实际位置按手册填写。这种电机通常自己做位置环，ROS 侧用位置接口即可，和现在的仿真接口一致。

**厂家私有 CAN 帧**

按手册写一个很薄的收发层。需要手册里的这些项：帧 ID 怎么由节点号算出来、位置命令的字节布局、反馈帧布局、单位、使能顺序、故障码。没有这些字节定义就无法安全驱动电机。

无论哪种，联调顺序都是：

1. `candump can0` 确认总线上有反馈，此时 ROS 不发运动命令。
2. 只给一个关节发很小的位置增量，例如 0.05 rad，看转向和 URDF 是否一致。
3. 六个关节都对上方向和零位之后，再接到 `arm_controller`。
4. 先低速走 `demo_motion.py` 里的姿态，再考虑 MoveIt。

总线本身示例（具体波特率以驱动器手册为准）：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
candump can0
```

波特率必须和驱动器一致。常见值是 500 kbit/s 或 1 Mbit/s，以你的电机设置为准。

## 这一步开始前请准备

1. 电机协议手册，或确认是 CANopen CiA 402。
2. 填好的电机采集表：节点号、减速比、方向、零位。
3. 填好的连杆尺寸，或 SolidWorks 导出的网格。尺寸仍然放在 `geometry.xacro`。
4. 急停和限位在驱动器里已经生效。软件限位是第二道，不能代替驱动器限位。
