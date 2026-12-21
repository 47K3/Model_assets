# Nero 与 D435 校验记录

## 腕部 RGB 标定复测

经过三轮标定，[定版参数 `nero_d435_20261219_v1`](config/camera_calibration.json) 在本套设备的现有复测条件下精度最高。相比第三轮原始参数，联合补偿使同场复测的位置 RMS 降低 **47.8%**。

| 固定棋盘跨视角误差 | 位置 RMS | 最大位置偏移 | 旋转 RMS |
| --- | ---: | ---: | ---: |
| 定版参数，26 个留出位姿 | 1.192 mm | 2.357 mm | 0.176° |
| 第三轮原始参数，13 个复测位姿 | 4.049 mm | 5.739 mm | 0.357° |
| **定版参数，13 个复测位姿** | **2.113 mm** | **3.605 mm** | **0.260°** |
| 验收上限 | 1.500 mm | 3.000 mm | 0.200° |

留出验证达标，复测三项均超出验收上限。07、08、13 号视角的位置偏移超过 3 mm。

- **拟合**使用支架紧固后第二、三轮各 27 个位姿。棋盘图案实测为 219 × 153 mm，内角点为 9 × 6。`fixed_center_affine` 固定主点，联合估计焦距、径向畸变 k1、手眼外参和七轴补偿。
- **复测**于 2026-12-19 手动设零前完成。每个视角取 5 帧的平均位姿，02–14 号相对 01 号计算。15 号回到首姿，偏移 0.287 mm，单独统计。
- **适用范围**为固定棋盘的相对一致性。缺少独立基座坐标真值，设零后绝对定位及抓取落点尚未验证。原始图像与设备日志未随包发布。[参数使用方法](README.md#使用方法)

## 模型校验

| 项目 | 已检查内容 |
| --- | --- |
| ROS 2 Humble / RViz | URDF 解析、独立构建、源码与包名启动、9 个物理关节状态 |
| MuJoCo | 模型与场景编译、9 个位置坐标、8 个独立驱动、1 台相机、默认姿态 200 步数值检查及 EGL 渲染 |
| 装配与碰撞 | [支架配准](validation/reference_mount_registration.json)、[网格相交](validation/actual_mesh_intersection.json)与夹爪开口采样 |
| OpenUSD | [文件合规性](validation/usd_compliance.json)、坐标系、质量、关节及资源引用 |
| Gazebo Classic | SDF 1.7 转换和语法检查 |

Gazebo Sim Harmonic、Isaac Sim / PhysX 和 Isaac Lab 尚未在各自引擎中验收。深度精度、图像桥接、抓取控制及硬件动作需在应用中另行验证。

在资产包目录运行以下命令。文件校验检查数据完整性，标定精度取自上方实机记录。

```bash
python3 validate.py            # 标准库，检查哈希、资源及标定配置
python3 validate.py --physics  # MuJoCo、NumPy、SciPy，检查运动学和短步进
python3 validate.py --usd      # OpenUSD、NumPy、SciPy，检查 USD 几何及关节
```
