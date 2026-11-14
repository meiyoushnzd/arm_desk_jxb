# 第 1 步 模型与 RViz

这一步确认六根轴的名字、方向和连杆顺序。关节由滑块直接发布，不经过 Gazebo。

## 模型怎么拆

| 文件 | 作用 |
| --- | --- |
| `urdf/geometry.xacro` | 长度、半径、质量、限位。改尺寸只改这里 |
| `urdf/arm.xacro` | 连杆、关节原点、关节轴 |
| `urdf/transmissions.xacro` | 每个关节一条位置传动，仿真和以后的实物都读它 |
| `urdf/gazebo.xacro` | Gazebo 插件。RViz 会忽略这些标签 |
| `urdf/jxb.urdf.xacro` | 把上面几份组装成机器人 `jxb` |

坐标系：

- `world`：地面原点。`base_link` 用固定关节焊在它上面。
- `base_link` … `link6`：连杆。
- `tool0`：法兰外端面中心，给以后的工具和 MoveIt 末端用。工具本身以后再加，不要把工具尺寸写进臂的连杆。

单位：米、千克、弧度。

xacro 文件里的注释只用英文。Melodic 的 `joint_state_publisher` 用 Python 2 解析 URDF，展开结果里若有中文，这个节点会退出。中文说明写在 `docs/` 里。

## 编译

```bash
source /opt/ros/melodic/setup.bash
cd /home/li/desk_jxb
catkin_make
source devel/setup.bash
```

每次新开终端都要重新 `source devel/setup.bash`。

## 检查模型

```bash
rosrun jxb_description validate_model.py
```

通过时会打印六个转动关节、轴方向，以及全零姿态下 `tool0` 的位置。占位尺寸下，全零时末端大约在 `x = 0.70`、`z = 0.22`、`y = 0`。

改完 xacro 再跑一次。这个检查不需要图形界面，也不需要 roscore。

## 打开 RViz

先关掉正在跑的 Gazebo 或别的 `roscore`，否则仿真时间会让 RViz 停住。

```bash
roslaunch jxb_description display.launch
```

你会看到：

1. 一个关节滑块窗口，里面是 joint1 到 joint6。
2. RViz 里的机械臂。基座是深灰色，往外依次是橙、蓝、绿、黄、紫、白，末端工具坐标是红色短圆柱。
3. 左侧 Fixed Frame 是 `world`。

拖一个滑块，只应有对应的那一段在转：

- joint1 带动整条臂绕竖直轴转。
- joint2、joint3、joint5 是俯仰。
- joint4、joint6 是绕手臂轴线滚转。

没有图形界面时可以只启动状态发布，不打开窗口：

```bash
roslaunch jxb_description display.launch gui:=false use_rviz:=false
```

另开终端：

```bash
source /home/li/desk_jxb/devel/setup.bash
rostopic echo -n 1 /joint_states
rosrun tf tf_echo world tool0
```

`tf_echo` 会持续打印。看到一组平移后按 Ctrl+C。

## 改完尺寸之后看什么

1. 滑块范围是否变成新的限位。
2. 全零姿态是否符合你定义的机械零位。
3. 单独转动每一轴时，转向是否和电机正方向一致。不一致就改 `arm.xacro` 里该关节的轴符号，例如把 `0 1 0` 改成 `0 -1 0`。关节名字保持不变。
