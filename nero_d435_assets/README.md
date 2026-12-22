# Nero 与腕部 D435

固定基座 Nero 七轴机械臂，配双指夹爪和腕部 D435。模型默认使用官方 `home` 姿态，七轴归零、夹爪闭合。

## 腕部 RGB 标定

[**下载标定包 v1.0.1 正式版**](https://github.com/47K3/Model_assets/releases/download/nero-d435-calibration-v1.0.1/nero_d435_calibration-1.0.1.zip) · [**定版参数 `nero_d435_20261219_v1`**](config/camera_calibration.json)

**设零后标定和手眼标定已通过项目验收。** 使用者于 2026 年 12 月 22 日确认。v1.0.1 新增可直接读取的验收记录，v1.0.0 的标定数值保持不变。[查看验收范围](validation/calibration_statement.md)

程序可从配置文件或 [资产清单](asset_manifest.json) 读取 `calibration_acceptance.status = "accepted"`。清单中的 `HARDWARE_ACCEPTANCE_PENDING` 描述整机装配与运行验证进度，与上述两项标定验收分开记录。

本版采用这套 Nero、支架和 D435 的三轮标定与联合补偿结果。在下载目录运行 `python3 nero_d435_calibration-1.0.1.zip --demo` 即可查看示例，无需解压、安装 ROS 或运行标定检验。

手动设零前后的固定棋盘跨视角位置均方根误差（RMS）分别为 **2.113 mm** 和 **2.223 mm**。设零后最大偏移为 **3.337 mm**，旋转 RMS 为 **0.233°**。[留出验证与复测记录](VALIDATION.md#腕部-rgb-标定复测)

**[标定精度声明](validation/calibration_statement.md)**　另做的两次静止观测中，视觉距离减去目测尺读数，X 向约为 **+1.5 mm**，Y 向约为 **−5.0 mm**。第一次观测的棋盘中心比名义桌面低约 **1.0 mm**。两次摆放不同，这些差值不能合成同一点的三维绝对误差。

本版用于 **1280 × 720 彩色图像离线定位**。拟合数据采于 2026-12-19 手动设零前，12 月 22 日复测沿用同一组参数。可直接使用[独立标定包](https://github.com/47K3/Model_assets/tree/main/nero_d435_calibration)，无需先运行复测。数值复测仍只报告误差。基座绝对定位精度和实际抓取落点尚未验证，自动执行保持关闭。

### 使用方法

从 `asset_manifest.json` 的 `entries.camera_calibration` 读取文件路径。**内参、畸变、七轴补偿和手眼矩阵须使用同一版本。**

1. 对原始彩色图像使用 `camera.K` 和 `camera.D`，畸变顺序为 `k1, k2, p1, p2, k3`。已去畸变的图像无需重复校正。深度光学系的三维点需先用本设备的流间外参转到彩色光学系。
2. 按 `joint1` 至 `joint7` 排列与图像同步的反馈角 `q`（弧度）。使用 `joint_compensation` 中的固定训练均值 `center_rad` 逐轴补偿。
3. 用[标定所用 URDF](urdf/nero_d435.ros.urdf) 计算从 `base_link` 到 `flange_link` 的正运动学。以下变换左乘齐次列向量，平移单位为米。

```text
q_eff = q + radians(bias_deg) + (q - center_rad) * slope_percent / 100
T_base_camera = FK(q_eff) @ T_flange_camera
p_base = T_base_camera @ p_color_optical
```

`T_flange_camera` 将 `nero_camera_color_optical_frame` 下的点变换到 `flange_link`。请勿再叠加名义相机 TF。关节补偿仅用于离线正运动学，不得写入控制器或用作关节指令。仿真与碰撞模型沿用[名义外参](config/camera_extrinsics_nominal.json)。

## 模型入口

![Nero 与腕部 D435 的 MuJoCo 预览](preview.png)

| 软件 | 入口 | 用途 |
| --- | --- | --- |
| URDF | [nero_d435.urdf](urdf/nero_d435.urdf) | 使用相对网格路径，可随包移动 |
| ROS 2 / RViz | [ROS URDF](urdf/nero_d435.ros.urdf) · [display.launch.py](launch/display.launch.py) | 预览模型、关节状态和 TF |
| MuJoCo | [模型](mujoco/nero_d435.xml) · [场景](mujoco/scene.xml) · [预览](mujoco/preview_scene.xml) | 固定基座、位置驱动、腕部模拟相机 |
| Gazebo Sim | [模型](gazebo/model.sdf) · [静态预览](gazebo/preview.sdf) · [动态世界](gazebo/world.sdf) | SDF 1.9，含通用 RGB-D 传感器 |
| Gazebo Classic | [静态预览](gazebo_classic/nero_d435.preview.sdf) | SDF 1.7 |
| Isaac Sim | [USD](isaac_sim/nero_d435.usd) · [USDA](isaac_sim/nero_d435.usda) | 自包含几何、刚体、关节及相机 |
| Isaac Lab | [配置](isaac_lab/model_cfg.py) · [兼容入口](isaac_sim/model_cfg.py) | 2.3.x 参考配置 `NERO_D435_CFG` |

手指关节为 `gripper_joint1` 和 `gripper_joint2`。总开口 `w = q1 - q2`，范围 0–0.10 m，对称目标为 `[w/2, -w/2]`。URDF 使用 mimic，MuJoCo 使用 equality，SDF 和 USD 需同时下发两指目标。详见[关节元数据](joint_metadata.json)。

### 预览与校验

在 `nero_d435_assets/` 目录运行所需命令。MuJoCo 预览依赖 `mujoco` 和 `numpy`，可用 `NERO_MODEL_ASSETS_PYTHON` 指定解释器。

```bash
bash view_in_mujoco.sh
bash view_in_mujoco.sh --view wrist
bash view_in_mujoco.sh --view camera_front

# ROS 2 Humble，脚本默认使用域 88，可通过 NERO_ROS_DOMAIN_ID 修改
bash view_in_rviz.sh
# 或直接加载源码
ros2 launch launch/display.launch.py

# Gazebo Sim Harmonic
export GZ_SIM_RESOURCE_PATH="$(dirname "$PWD")${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim gazebo/preview.sdf

# 仅依赖 Python 标准库的静态校验
python3 validate.py
```

如需通过 ROS 2 包名启动，在本包的父目录构建并加载环境。

```bash
colcon build --base-paths ./nero_d435_assets --packages-select nero_d435_assets
source install/setup.bash
ros2 launch nero_d435_assets display.launch.py
```

[模型验证范围](VALIDATION.md#模型校验) · [装配与转换说明](README.txt) · [文件索引](文件用途分类.csv) · [许可](licenses/) · [来源](provenance/)
