# 六轴机械臂 ROS 2 工程

从 `~/desk_jxb` 的 ROS Melodic 工程迁来。目标版本是 **ROS 2 Humble**（Ubuntu 22.04）。仿真用 gz-sim（Humble 上是 Gazebo Fortress）。关节名仍是 `joint1` … `joint6`，末端仍是 `tool0`。CAN 帧格式没有改。

拷到新电脑后再编译。RK3568（Ubuntu 22.04 arm64）的拷贝、安装、CAN 和图形界面见 [docs/10-移植到RK3568.md](docs/10-移植到RK3568.md)。不要把这边的 `build/`、`install/`、`log/` 拷过去。

## 安装

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-moveit \
  ros-humble-moveit-configs-utils \
  ros-humble-ros-gz \
  ros-humble-gz-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-joint-trajectory-controller \
  ros-humble-joint-state-broadcaster \
  ros-humble-xacro \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-trac-ik-kinematics \
  ros-humble-tf-transformations \
  ros-humble-kdl-parser-py \
  ros-humble-urdf-parser-py \
  python3-pykdl \
  python-is-python3 \
  can-utils
```

`trac_ik_kinematics/TRAC_IKKinematicsPlugin` 没装上时，把 `src/jxb_moveit_config/config/kinematics.yaml` 和 `kinematics_pose.yaml` 里的求解器改成 `kdl_kinematics_plugin/KDLKinematicsPlugin`。KDL 随 MoveIt 一起安装。

## 编译

```bash
source /opt/ros/humble/setup.bash
cd ~/desk_jxb_2
colcon build --symlink-install
source install/setup.bash
```

每个新终端都要 source 这两行。

## 运行

```bash
# 检查模型：六个转动关节、ros2_control、tool0
ros2 run jxb_description validate_model.py

# 滑块看模型。不要和 Gazebo 同时开
ros2 launch jxb_description display.launch.py

# Gazebo 位置仿真
ros2 launch jxb_gazebo gazebo.launch.py
# 另一个终端
ros2 run jxb_gazebo demo_motion.py

# 只在 RViz 里规划，关节由 mock 硬件执行
ros2 launch jxb_moveit_config demo.launch.py
ros2 run jxb_moveit_config plan_demo.py

# Gazebo 里执行 MoveIt 轨迹
ros2 launch jxb_moveit_config gazebo_moveit.launch.py

# 实物。can0 先设成 250 kbit/s
sudo ~/desk_jxb_2/scripts/can0.sh up
ros2 launch jxb_can can_plan.launch.py
ros2 run jxb_can plan_pose.py -- 0.30 0.00 0.25 0 90 0

# 只规划、不打开 CAN
ros2 launch jxb_can can_plan.launch.py dry_run:=true

# 没有视觉模块时自测人脸跟踪
ros2 run jxb_can track_self_test.py -- --offline
ros2 launch jxb_can can_plan.launch.py dry_run:=true use_rviz:=true payload:=false
ros2 run jxb_can track_self_test.py -- --socket
# 完整步骤见 docs/13-视觉跟随测试.md
# 没有 RViz 时用键盘移动假人脸
ros2 run jxb_can fake_face_keys.py

# 没有图形界面
ros2 launch jxb_gazebo gazebo.launch.py gui:=false use_rviz:=false
```

`ros2 run` 后面的脚本参数前面加 `--`，避免和 ROS 参数混在一起。

RViz 和 Gazebo 不要同时用 `display.launch.py`。两边都会发关节状态，模型会抖。看模型用 `display.launch.py`，做仿真用 `gazebo.launch.py` 或 `gazebo_moveit.launch.py`。

## 和 ROS1 工程的对应关系

| ROS1 | ROS2 |
| --- | --- |
| `roslaunch jxb_description display.launch` | `ros2 launch jxb_description display.launch.py` |
| `roslaunch jxb_gazebo gazebo.launch` | `ros2 launch jxb_gazebo gazebo.launch.py` |
| `roslaunch jxb_moveit_config demo.launch` | `ros2 launch jxb_moveit_config demo.launch.py` |
| `roslaunch jxb_moveit_config gazebo_planning.launch` | `ros2 launch jxb_moveit_config gazebo_moveit.launch.py` |
| `roslaunch jxb_can can_plan.launch` | `ros2 launch jxb_can can_plan.launch.py` |
| `gazebo_ros_control` + `JointTrajectoryController` | `gazebo_ros2_control` + `ros2_control` 的同名控制器 |
| `moveit_commander` | `/plan_kinematic_path`，执行走 `/arm_controller/follow_joint_trajectory` |
| `/move_group/display_planned_path` | `/display_planned_path` |

尺寸仍然只改 `src/jxb_description/urdf/geometry.xacro`。CAN 编解码在 `src/jxb_can/scripts/can_codec.py`，不依赖 ROS，可用 `ros2 run jxb_can test_can_codec.py` 自测。

`joint2` 的限位是 -81° 到 -30°，0 位在限位外。仿真和命名姿态 `home` 从 `joint2=-0.7` rad 起步。`ready` / `side` 里原先略微超限的 `joint3=0.4`、`joint2=-0.4` 改成了限位内的 `0.3` 和 `-0.6`。

`docs/` 里的协议和模型说明仍然有效。里面的 `roslaunch` 是旧工程命令，以本文件为准。桌子网格 `desk.STL` 没有被 URDF 引用，这次没有拷过来。
