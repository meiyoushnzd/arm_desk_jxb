# 第 2 步 Gazebo 仿真

这一步把同一份 URDF 放进 Gazebo，用 ros_control 锁住六个关节的位置，并走一段示例动作。

## 和 RViz 那一步的差别

`display.launch` 里的滑块只改显示。`gazebo.launch` 里的关节由控制器写入仿真器。

请先关掉第 1 步的 launch，再开仿真。两个 launch 都会发布 `/joint_states` 和 TF。

## 启动

```bash
source /opt/ros/melodic/setup.bash
source /home/li/desk_jxb/devel/setup.bash
roslaunch jxb_gazebo gazebo.launch
```

启动完成后终端里应出现：`Started controllers: joint_state_controller, arm_controller`。

这台机器在 VMware 里。Gazebo 窗口若出现 `VMware: vmw_ioctl_command error` 后 `Aborted (core dumped)`，是虚拟机显卡驱动把 `gzclient` 打崩了，模型和控制其实已经加载成功。`gazebo.launch` 里已经设置 `SVGA_VGPU10=0`，让窗口走兼容的显示路径。请在原来的终端按 Ctrl-C 停掉这次启动，再执行一次上面的命令。

下面这段日志可以留着，仿真仍然有效：

- `No p gain specified for pid`：插件先找 PID 参数。这里故意不提供 PID，随后改为直接锁定关节角。

窗口：

- Gazebo 里是带地面的空世界，臂固定在原点，水平前伸。
- RViz 显示同一台机器人。Fixed Frame 用 `world`。

无图形界面：

```bash
roslaunch jxb_gazebo gazebo.launch gui:=false use_rviz:=false
```

第一次启动 Gazebo 可能要几十秒。若它去网上拉模型卡住，可以在启动前执行：

```bash
export GAZEBO_MODEL_DATABASE_URI=""
```

## 让它动

保持仿真运行，另开终端：

```bash
source /opt/ros/melodic/setup.bash
source /home/li/desk_jxb/devel/setup.bash
rosrun jxb_gazebo demo_motion.py
```

示例程序依次走到四个姿态：零位、前伸下探、侧向、回到零位。每段大约 2 秒仿真时间。关节角都在占位限位以内。

也可以自己发一条轨迹。动作名是 `/arm_controller/follow_joint_trajectory`，关节顺序 joint1 到 joint6，单位弧度。`time_from_start` 是从轨迹起点到达该点的时间。

```bash
rostopic pub /arm_controller/follow_joint_trajectory/goal control_msgs/FollowJointTrajectoryActionGoal "goal:
  trajectory:
    joint_names: [joint1, joint2, joint3, joint4, joint5, joint6]
    points:
    - positions: [0.4, -0.3, 0.5, 0.0, 0.3, 0.0]
      time_from_start: {secs: 2, nsecs: 0}" -1
```

## 控制器说明

配置在 `src/jxb_gazebo/config/controllers.yaml`。

| 控制器 | 类型 | 作用 |
| --- | --- | --- |
| joint_state_controller | JointStateController | 以 50 Hz 发布 `/joint_states` |
| arm_controller | JointTrajectoryController | 执行 `/arm_controller/follow_joint_trajectory` |

URDF 里每个关节的传动接口是 `hardware_interface/PositionJointInterface`。Gazebo 按这个接口直接设置关节角。各连杆关闭了重力，所以臂不会因为占位惯性不准而塌下来。

这是运动学仿真：命令什么角度，关节就到什么角度。它用来确认方向和流程。惯量、摩擦、电机力矩环要等实物参数齐了，再改成力矩接口。

## 和 MoveIt 的关系

`arm_controller` 已经是轨迹控制器。MoveIt 规划出的关节轨迹直接发到 `/arm_controller/follow_joint_trajectory`。启动方式见 [04-MoveIt与实物CAN.md](04-MoveIt与实物CAN.md)。

## 这一步算通过的标准

1. `validate_model.py` 通过。
2. Gazebo 里能看到六轴臂，基座停在原点。
3. 运行 `demo_motion.py` 时，臂离开水平姿态，最后回到水平。
4. `/joint_states` 里六个关节的位置跟着命令变化。

查看反馈：

```bash
rostopic echo /joint_states
```
