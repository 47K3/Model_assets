# Nero 与 D435 模型资产

固定基座 Nero 七轴机械臂、双指夹爪、适配支架和一台腕部 D435。默认采用官方 `home`：七个臂关节为零、夹爪闭合。

本包覆盖五类模型资产，并提供 [Nero 腕部 D435 的最终标定数据](config/camera_calibration.json)。Gazebo Sim、Isaac Sim 和 Isaac Lab 仍需在对应引擎中验收。控制器、训练环境和真实硬件驱动由使用项目接入。

![Nero 与 D435 的 MuJoCo 实际渲染](preview.png)

## 软件入口与用途

| 软件 | 入口 | 用途与验证范围 |
| --- | --- | --- |
| URDF | `urdf/nero_d435.urdf` | 相对网格路径，可复制到独立目录导入 |
| ROS 2 与 RViz | `urdf/nero_d435.ros.urdf`、`launch/display.launch.py` | 模型、关节状态及 TF 预览；已在本机 Humble 构建并启动 |
| MuJoCo | `mujoco/nero_d435.xml`、`mujoco/scene.xml` | 固定基座物理模型与场景；编译、运动学及短步进检查 |
| MuJoCo 外观预览 | `mujoco/preview_scene.xml`、`view_in_mujoco.sh` | 灯光、地面、阴影和三种视角，实际渲染见 `preview.png` |
| Gazebo Sim | `gazebo/model.sdf`、`gazebo/preview.sdf`、`gazebo/world.sdf` | SDF 1.9 动态模型、完整静态预览世界及动态世界；引擎运行待验收 |
| Gazebo Classic | `gazebo_classic/nero_d435.preview.sdf` | 本机 SDF 1.7 静态预览；转换和语法检查通过 |
| Isaac Sim 与 OpenUSD | `isaac_sim/nero_d435.usd`、`nero_d435.usda` | 自包含几何、刚体、关节和相机 prim；OpenUSD 检查不等于 PhysX 运行验收 |
| Isaac Lab | `isaac_sim/model_cfg.py`、`isaac_lab/model_cfg.py` | 两个入口共用一份 `NERO_D435_CFG`；面向 2.3.x 的配置参考，未运行训练环境 |

## 查看模型

MuJoCo 环境需提供 `mujoco`、`numpy`。在本机资产目录执行：

```bash
bash view_in_mujoco.sh
bash view_in_mujoco.sh --view wrist
bash view_in_mujoco.sh --view camera_front
```

移动到其他机器后，可设置 `NERO_MODEL_ASSETS_PYTHON` 指向已安装 MuJoCo 的 Python。鼠标拖动调整视角，滚轮缩放。预览只更新姿态，不步进动力学。

ROS 2 环境中可直接运行源码入口，不需要先注册资产包索引：

```bash
ros2 launch launch/display.launch.py
# 或：
bash view_in_rviz.sh
```

若通过包名启动，先在工作区构建并加载环境：

```bash
# 从资产包目录切换到其父目录，构建产物保存在资产包之外
cd ..
colcon build --base-paths ./nero_d435_assets --packages-select nero_d435_assets
source install/setup.bash
ros2 launch nero_d435_assets display.launch.py
```

源目录和安装目录均包含完整模型、许可证与校验资源。一键 RViz 脚本使用 ROS 域 88，可通过 `NERO_ROS_DOMAIN_ID` 覆盖。安装目录的 MuJoCo 脚本仍需指向正确的 Python 环境。

## Gazebo Sim

在安装了 Gazebo Sim Harmonic 的环境中，将本包父目录加入资源搜索路径：

```bash
export GZ_SIM_RESOURCE_PATH="$(dirname "$PWD")${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim gazebo/preview.sdf
# 动态世界：gz sim gazebo/world.sdf
```

`preview.sdf` 是包含地面、灯光、必要系统及静态机器人模型的完整 world。`model.sdf` 是供 world 引用的动态模型，底座仍与世界固定。模型包含一个通用 RGB-D sensor；关节控制器和 ROS 图像桥接需由使用项目配置。

本机安装的是 Gazebo Classic 和 libsdformat9，不能用其对 SDF 1.9 的转换错误判断 Gazebo Sim 运行通过。Classic 的预览文件单独保存在 `gazebo_classic/`。

## 关节与相机接口

- 七轴关节为 `joint1` 至 `joint7`，物理手指为 `gripper_joint1`、`gripper_joint2`。
- 总开口 `w=q1-q2`，对称目标为 `[w/2,-w/2]`，硬限位开口为 0 至 0.10 m。
- URDF 使用 mimic，MuJoCo 使用 equality；SDF 与 USD 需要同时下发两指目标。
- MuJoCo 为 9 个位置坐标、8 个独立位置驱动和 1 台模拟相机。它的动作接口不同于参考 Piper 的力矩驱动，策略不能直接互换。
- 关节类型、轴、限位、速度、力矩及父子链节见 `joint_metadata.json`。
- 相机坐标包括本体、camera link、颜色/深度及光学 frame。固定名义变换见 `config/camera_extrinsics_nominal.json`。

SDF 具备 RGB-D 传感器定义，USD 具备相机 prim，MuJoCo 具备模拟相机。RGB-D render products、ROS bridge、点云到抓取网络的数据接口仍需接入。各引擎的通用投影参数不是 D435 工厂内参，也未进行跨引擎成像标定。

## 腕部 RGB 标定

本次定版为 [`nero_d435_20261219_v1`](config/camera_calibration.json)，方法为 `fixed_center_affine`。在 `asset_manifest.json` 中通过 `entries.camera_calibration` 读取。适用于采集时这套 Nero、支架和 D435 的 1280 × 720 彩色图像离线定位。

**同一文件中的内参、畸变、关节补偿和手眼矩阵必须配套使用。** 原始彩色像素使用 `camera.K` 和 OpenCV 顺序的 `camera.D`（k1、k2、p1、p2、k3）。已去畸变的图像不要再次应用畸变。深度光学坐标下的点需要先用对应设备的流间外参转换到彩色光学坐标系。

计算时按 `joint1` 至 `joint7` 排列同一时刻的反馈角 `q`（弧度）。以 `joint_compensation` 中的固定训练均值为中心，逐轴计算。下式中 `FK` 取本包 URDF 从 `base_link` 到 `flange_link` 的正运动学，矩阵左乘齐次列向量，平移单位为米。

```text
q_eff = q + radians(bias_deg) + (q - center_rad) * slope_percent / 100
T_base_camera = FK(q_eff) @ T_flange_camera
p_base = T_base_camera @ p_color_optical
```

`T_flange_camera` 将 `nero_camera_color_optical_frame` 下的点变换到 `flange_link`。请勿再叠加名义相机 TF。补偿只用于上述计算，不能作为控制器零偏或关节指令。仿真与碰撞模型继续使用 [URDF 名义几何](config/camera_extrinsics_nominal.json)。

所有采集都在 2026-12-19 手动设零之前完成。设零后的基座坐标精度和实际抓取落点尚未验证，自动执行标志为关闭。[验证记录](VALIDATION.md#腕部-rgb-标定复测)列出了相对误差和适用范围。

## 装配与来源

以参考仓库的固定基座 `piper_d435_assets` 为对照；Go2 浮动基座、四足关节和头部相机不属于本包。

[参考仓库](https://github.com/JJLin00001/Model_assets)的比对提交为 `a87331b805feaea087477154d8a1f266e394345a`。支架通过 12 mm 双孔与贴合面刚性配准到 Nero；支架与 D435 采用源模型的 B 排名义装配。Nero 本体与关节使用官方 Nero 资产。

支架和夹爪本体采用凸分解碰撞体。安装接触对的保守代理会重叠，原始封闭网格相交检查见 `validation/actual_mesh_intersection.json`；SRDF 仅排除相邻链节及已核对的安装接触对。相机碰撞盒覆盖可视外形并外扩 1.5 mm。

用户提供的圆形连接件及其 SLDPRT、STL、OBJ、GLB、分面 STEP 单独保存在 `archived_parts/round_connector/`，不参与当前装配。该分面 STEP 不包含解析 CAD 特征；本包不提供整机的可加工 SolidWorks 装配。

源模型许可和来源记录分别在 `licenses/`、`provenance/`。相机与支架惯量含密度/质量估计，螺钉、公差及实际手眼变换仍须在实物上核对。

## 校验与交付范围

静态校验只依赖 Python 标准库，并且默认不修改包内文件：

```bash
python3 validate.py
```

在具有 MuJoCo、NumPy、SciPy 和 OpenUSD 的环境中：

```bash
python validate.py --physics --usd
```

`--physics` 不依赖 OpenUSD，`--usd` 可单独使用。`--skip-hashes` 仅用于修改过程，最终验收须检查哈希。验证细节和未执行项目见 [VALIDATION.md](VALIDATION.md)。详细 CAD 转换与本机路径说明保留在 [README.txt](README.txt)。

模型文件和软件配置齐全不代表完整抓取系统完成。Gazebo Sim、Isaac Sim/PhysX、Isaac Lab 原生运行、训练/抓取任务、真实 D435 图像链路及硬件动作尚未验收。当前保留在本地，等待用户验收后再上传。
