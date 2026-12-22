# Nero 与 D435 自动手眼标定

Ubuntu 原生 ROS 2，固定普通棋盘格，D435 刚性安装在腕部。采集程序读取七轴实测反馈和 RGB 原图，自动选取视角、检测碰撞、逐段低速执行、停稳拍照、求解外参并验证。首次接通真机请从[驱动和接线指南](DRIVER.md)开始。

**实机尚未验收。** 软件使用静态场景和离散碰撞检查。必须先核对实体装配、关节零位和方向、限位、线缆、夹爪开口与障碍物，按厂商要求设置独立防护和硬件急停。采集期间清空运动区域，操作者在区域外监护。请勿无人值守运行。

## 1　准备工作区和标定板

```bash
mkdir -p ~/nero_calib_ws/src
cd ~/nero_calib_ws/src
git clone --depth 1 https://github.com/47K3/Model_assets.git
cd Model_assets/nero_handeye
```

使用[配套 A4 棋盘格 PDF](Nero_Chessboard_A4_10x7_22mm.pdf)，横向，100% 实际大小，关闭适应页面和自动缩放。将打印件贴合至平整硬板，保留白边。PDF 设计尺寸为 220 × 154 mm，共 10×7 格，内角点 9×6。量取黑白图案全宽与全高，排除白边，在多个位置核对局部格距与平整度。

**标定程序默认使用实测 219 × 153 mm 的打印件。** 横向每格 219/10 = 21.9 mm，纵向每格 153/7 ≈ 21.857143 mm。程序保留两个方向的独立格距，以图案中心为原点，统一用于角点三维坐标、位姿求解、视野检查和棋盘碰撞盒。更换打印件后请重新测量。

安装依赖并构建后，在已 source 的终端执行以下无硬件检查。每次新开终端都按 [DRIVER.md](DRIVER.md) 设置系统 ROS、ROS_DOMAIN_ID 和工作区环境。

```bash
cd ~/nero_calib_ws/src/Model_assets/nero_handeye
python3 -m unittest discover -s tests -v
python3 checker/smoke_test.py
# 已有 site.json 时只更新棋盘参数，没有时首次配置
if [ -f site.json ]; then
    python3 -m nero_handeye update-board
else
    python3 -m nero_handeye setup
fi
```

`setup` 的宽、高两项直接回车即采用 219、153 mm，其他尺寸可手动输入。再按现场实测值输入夹爪总开口和基座高于工作台的距离，单位均为 mm。两向格距相差超过 0.2% 时中止，请检查纸张和量具。`setup` 不覆盖已有配置。

`update-board` 仅适用于 9×6 内角点。它会在修改前备份 `site.json` 为 `site.json.bak`，已有备份时另加时间戳，保留其他现场参数。配置已匹配时不写文件。其他实测尺寸可用 `python3 -m nero_handeye update-board --width-mm 220 --height-mm 154` 指定。需要多套配置时在子命令前加 `--config 文件名.json`。读取旧版配置优先使用 `measured_pitch_mm`，仅有 `square_mm` 时按等格距处理。

**升级后重新执行 `preview`，核对新计划。** 旧版计划不再接受。新计划和采集生成的 `result.json` 在 `board_geometry` 中记录格距和图案尺寸。历史 `samples.json` 已包含按原尺寸解算的位姿，单独重跑求解器无法修正旧位姿，需使用新几何参数重新采集。

棋盘图案与纸板边沿、支撑架不等大，板外支架、立柱、线缆支架、垫高块等均需另加障碍物。使用以 base_link 为基准的轴对齐包围盒，每行输入中心 XYZ 及完整长宽高 6 个数，预留实测误差、安全距离和轨迹跟踪余量。

默认 ROS 话题为 `/camera/camera/color/image_raw`、`/camera/camera/color/camera_info` 和 `/feedback/{joint_states,motor_status,arm_status}`。配置中 `image` 和 `info` 可改为其他原始彩色话题。若单臂驱动使用命名空间，填写如 `"/nero"`。请用系统 Python，对同一主机上的真实设备采集，禁用仿真时间、回放、虚拟关节发布和其他控制端。

## 2　预览

完成驱动指南前三步。按指南将相机置于能完整看到棋盘的安全起点，底座和棋盘此后保持固定。建议图案横向占画面 40% 至 70%，略带倾角，边缘有留白。保持夹爪静止、无负载，关节远离限位。控制入口保持关闭。

```bash
python3 -m nero_handeye preview
```

预览进程没有运动发布器。它用实测关节和仓库名义安装变换估计棋盘位置，在当前视野附近生成候选视角，以局部阻尼逆解求关节角。每个目标及段间插值状态都由单独的 MoveIt Core PlanningScene 检查。仅使用相邻角度较小的直达段，不会自动绕开障碍物。路径不足 24 个有效视角时停止。请检查本次 `sessions/时间戳/` 下的文件。

| 文件 | 核对内容 |
|---|---|
| preview.png | 54 个角点与真实棋盘对齐，没有遮挡或明显反光 |
| boxes.txt | base_link 下的障碍盒，列为中心和全长，单位 m。第一行是工作台，第二行是棋盘 |
| path.csv | 七轴目标角 rad、法兰中心 m、标定和验证分组。此表仅供检查 |
| plan.json | 30 分钟内有效的预览计划，包含起点、模型摘要、相机内参和实际配置 |

静态场景包含 3 m × 3 m 的水平工作台，顶面在输入桌面下方 2 mm，避免底座安装面接触。棋盘模型用预测图案包围盒向各方向外扩 45 mm。程序不读取其他 MoveIt 节点中的场景，也不会自动识别人员、线缆和障碍物。如实物不符请先修正场景或停止。碰撞查询间距不超过 0.005 rad/关节，无法保证离散点之间的连续安全。

## 3　先试一段，再自动采集

仅在预览和现场安全检查通过后，按 [DRIVER.md 第 4 步](DRIVER.md) 使能并开放唯一控制入口。以下命令会让真机运动。将路径替换成预览打印的实际文件名。程序还会在终端要求输入 `NERO`。

```bash
python3 -m nero_handeye run sessions/本次预览目录/plan.json --execute --pilot
```

先验收第一段。确认方向、速度、跟踪和停稳正常后关闭控制入口，在当前位置重新预览，核对新路径并按指南重新放行。使用**新的计划**执行全程。

```bash
python3 -m nero_handeye run sessions/新预览目录/plan.json --execute
```

程序不自行使能、回零、同步控制夹爪或下电。结束或中断后会停发新目标，最后一条指令仍可能执行。异常运动时直接使用独立硬件急停。正常停机请按驱动指南操作。若出现异常或重启，确认现场后重新预览，不自动续跑。

- 直接向官方单臂驱动的 `/control/move_j` 发送完整七轴小步目标，不启动 demo 或模拟控制器。检查驱动参数 speed_percent 在 1 至 5，限制软件目标序列速度约 0.085 rad/s、加速度约 0.20 rad/s²。实际响应依赖固件，这些数值不代表安全额定限速。
- 监测驱动诊断、真机反馈时效和跟踪偏差。每次曝光前后要求连续停稳至少 0.5 s，RGB 与 CameraInfo 时间戳完全匹配。底层 CAN 分帧各自的时间戳未全部暴露。采图反复失败、场景不符或通信异常则终止。
- 以仓库 URDF 和七轴实测角算 `base_link ← flange_link`，避免将 SDK 的 TCP 与模型法兰混用。用棋盘中心为原点，预测姿态只用于筛选和统一角点方向。最多 40 个视角，约三分之一固定留出，至少 15 组拟合及 8 组验证。
- `samples.json` 每个视角后更新，保留灰度原图和观测信息。程序用 PARK、HORAUD、ANDREFF 初始化，只用拟合集优化手眼外参和固定板位姿。求解器可单独复算，不连接硬件。

```bash
python3 -m nero_handeye.solver sessions/采集目录/samples.json
```

## 4　何时可以使用外参

使用现有 Nero 与 D435 正式版时，可直接读取[独立标定包](../nero_d435_calibration/README.md)。[标定精度声明](../nero_d435_assets/validation/calibration_statement.md)记录了两次不同摆放下的量尺结果。请勿将两次读数拼成同一参考点输入 `verify_points.py`。

`result.json` 中 `T_flange_camera` 是 4×4 齐次变换，平移单位 m，将 RGB 光学坐标系的列向量转换到 `flange_link`。实际光学帧名称见本次记录。请勿直接覆盖相机本体关节、叠加名义外参或重复发布同一子帧。原始深度点还需通过本台相机的流间外参转到彩色光学坐标系。

标定采用 `evaluation_mode = "report_only"`。留出集的位置 RMS、最大偏移和姿态 RMS 仅作记录，`consistency_pass` 为 `null`，不再输出 `check_limits`。查看 `check.per_pose` 可定位最差样本。正常完成返回 0，仅表示计算完成。采集或求解失败仍返回 1。工具不会自动安装外参。旧版结果中的布尔判定保留原意。

**绝对误差需要独立测量。** 在真实工作范围的中心、边缘和不同高度，用独立测量的已知基座坐标检验视觉定位点或实际工具落点，分开记录。将 `points_template.csv` 另存为 `measured.csv`，填写编号、独立参考 XYZ、待检 XYZ 和参考测量三维误差上界，均为 mm。不要用同一次标定反推的棋盘位置作真值。

```bash
python3 verify_points.py measured.csv
```

该命令默认只报告误差。上界未知可留空。若要复现旧版独立测点判定，请显式追加 `--limit-mm 3`。只有指定比较值时才按三维距离加参考上界判定，超出返回 1，未超出但上界不全返回 3。相机支架移动、拆装或发生碰撞后需复查。

## 排查

- 没有诊断或反馈不新鲜时，先检查 CAN 推送、固件、ROS_DOMAIN_ID、时钟与单臂驱动版本。若处于待机或示教，按对应固件操作手册进入普通 CAN 控制。
- 角点过小、近正视双解、画面截断或视角不足时，改变起始观察距离和倾角。起点碰撞请按报出的链节检查实际安装和夹爪开口，勿删除碰撞对或跳过检查。
- 如果缺少 ROS 包，请用 `ros2 pkg prefix nero_d435_assets` 和 `ros2 pkg prefix nero_handeye_checker` 核对当前 overlay。安装中若关节或夹爪定义不同，应先核对模型。
- 参考 [OpenCV 相机与手眼标定](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)、[MoveIt PlanningScene](https://moveit.picknik.ai/humble/api/html/planning_scene_overview.html) 和[松灵官方 ROS 2 驱动](https://github.com/agilexrobotics/agx_arm_ros/tree/ros2)。
