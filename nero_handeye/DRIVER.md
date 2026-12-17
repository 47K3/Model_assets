# Ubuntu 首次接通 Nero 和 D435

首次只做第 1 至 3 步，确认能收到真机状态和图像。使用原生 Ubuntu、系统 Python 和 Bash。先核对 `/etc/os-release`，安装与系统匹配的 ROS 2 Desktop 和软件源。Ubuntu 22.04 用 [Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，24.04 用 [Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)。下文假定仓库已克隆到 `~/nero_calib_ws/src/Model_assets`。

## 1　一次性安装和构建

每个终端先执行以下两行。24.04 将第一行的 `humble` 改成 `jazzy`。本例用默认命名空间，确保域 69 内没有其他机械臂或控制程序。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=69
```

在新工作区执行一次。使用 [AgileX 官方驱动](https://github.com/agilexrobotics/agx_arm_ros/blob/747d0722074d4cebc095d8d44f3ef68d2023ba6f/README.md) 和固定版本 SDK。Jazzy 的 pip 安装限定在当前用户目录。

```bash
cd ~/nero_calib_ws
sudo apt update
sudo apt install git build-essential cmake python3-pip python3-scipy python3-numpy python3-opencv python3-colcon-common-extensions \
  can-utils ethtool iproute2 ros-${ROS_DISTRO}-moveit-core ros-${ROS_DISTRO}-realsense2-camera
opts=(--user)
if [[ "$ROS_DISTRO" == jazzy ]]; then opts+=(--break-system-packages); fi
python3 -m pip install "${opts[@]}" \
  'git+https://github.com/agilexrobotics/pyAgxArm.git@d90e234ba8e408cfa964b38aa9120b3131fc9f85'
git clone -b ros2 https://github.com/agilexrobotics/agx_arm_ros.git src/agx_arm_ros
git -C src/agx_arm_ros checkout --detach 747d0722074d4cebc095d8d44f3ef68d2023ba6f
git -C src/agx_arm_ros submodule update --init --recursive
colcon build --base-paths src/agx_arm_ros/src src/Model_assets/nero_d435_assets \
  src/Model_assets/nero_handeye/checker --packages-up-to agx_arm_ctrl nero_d435_assets nero_handeye_checker
```

构建成功后，每个终端再执行 `source ~/nero_calib_ws/install/setup.bash`。可先在工作区根目录运行 `python3 src/Model_assets/nero_handeye/checker/smoke_test.py`，无需接硬件。

## 2　先检查 CAN 和相机

固定底座、支架、相机和标定板，留足线缆余量，清空整条机械臂能扫到的区域，确认硬件急停可用。断电按设备说明接好 CAN H/L。首次只接一只[原装 USB-CAN](https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/docs/CAN_USER.md)，核对端口后再激活。其他模块或多适配器环境须先确认设备对应关系。

```bash
cd ~/nero_calib_ws/src/agx_arm_ros/scripts
bash find_all_can_port.sh
bash can_activate.sh can0 1000000
ip -details link show can0
```

确认接口 UP、速率 1 Mbit/s，再上电等待绿灯。按 [Nero 固件说明](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/nero/first_time_user_guide_can.md#L167-L199)，≥1.12 上电自动推送，≤1.11 在网页上位机打开 CAN 推送。执行 `timeout 5 candump -n 10 can0`，没有连续数据先排查接线、接口和推送设置。Windows 上位机能够连接只说明 Windows 通信正常，仍需在 Ubuntu 验证。

终端 A 接一台 D435，关闭其他占用相机的程序，按 [RealSense ROS 2 参数](https://github.com/realsenseai/realsense-ros/tree/ros2-master#usage-instructions) 启动彩色流。

```bash
ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=camera \
  enable_color:=true enable_depth:=false rgb_camera.color_profile:=1280x720x30
```

## 3　关闭运动入口，核对反馈

终端 B 启动单臂驱动。预览时它仍会查询固件、发送速度配置。禁止并行运行 MoveIt demo、关节滑条、第二个驱动或其他控制端。`effector_type:=none` 不操作夹爪，碰撞检查仍须填写实际开口。

```bash
ros2 launch agx_arm_ctrl start_single_agx_arm.launch.py can_port:=can0 arm_type:=nero \
  effector_type:=none auto_enable:=false control_enabled:=false speed_percent:=5 fast_mode:=false
```

终端 C 逐项检查。若使用 `ros2 topic hz`，观察频率后按 Ctrl+C 结束该检查。

```bash
ros2 topic echo /camera/camera/color/camera_info --once
ros2 topic hz /camera/camera/color/image_raw
ros2 topic echo /feedback/joint_states --once
ros2 topic echo /feedback/arm_status --once
ros2 topic echo /feedback/motor_status --once
ros2 topic info /control/joint_states --verbose
```

确认图像与内参分辨率一致，七轴反馈时间戳持续更新，首次启动时各轴 `enabled=false`，控制话题无意外发布者。`auto_enable:=false` 只跳过启动使能，需看反馈确认电机状态。**首次接通到此停止。**

## 4　仅在准备执行实机标定时放行

由熟悉设备的操作者使用厂商认可的低速方式，将机械臂置于相机完整看见标定板且远离限位、障碍和奇异位形的起始姿态，再退出示教和其他控制端。不要调用 `/move_home`。核对[状态字段](https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/README.md#L722-L782)，须为普通单臂 CAN 指令控制 `ctrl_mode=1`、`arm_status=0`、`err_status=0`、`motion_status=0`。若仍在待机或示教，按对应固件说明核对模式，禁止用试发动作切换。

检查场景、实测开口和预览路径，人员撤离，现场有人掌握急停。先单独使能。

```bash
ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /feedback/motor_status --once
```

确认服务成功、七轴均为 `enabled=true`、状态无异常且实机静止，确认只有预期程序可发指令后，才单独打开控制入口。

```bash
ros2 service call /control_enable std_srvs/srv/SetBool "{data: true}"
```

**正常结束**时先停止发送目标，确认已停稳且失能后有可靠支撑，再依次执行下列命令。确认七轴均为 `enabled=false` 后再退出驱动与相机。

```bash
ros2 service call /control_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: false}"
ros2 topic echo /feedback/motor_status --once
```

关闭入口只拦截新控制话题。5% 速度设置、Ctrl+C 和[软件急停服务](https://github.com/agilexrobotics/agx_arm_ros/blob/747d0722074d4cebc095d8d44f3ef68d2023ba6f/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py#L1170-L1203)均无法保证立即停机。异常运动时使用硬件急停。通信恢复后驱动[可能重新使能](https://github.com/agilexrobotics/agx_arm_ros/blob/ros2/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py#L526-L538)，中断后需重新核对现场与反馈。
