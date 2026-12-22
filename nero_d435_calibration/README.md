# Nero 腕部 D435 标定包 v1.0.1 正式版

[**下载正式版 ZIP**](https://github.com/47K3/Model_assets/releases/download/nero-d435-calibration-v1.0.1/nero_d435_calibration-1.0.1.zip) · [标定参数 `nero_d435_20261219_v1`](camera_calibration.json)

**[标定精度声明](https://github.com/47K3/Model_assets/blob/main/nero_d435_assets/validation/calibration_statement.md)**　现场两次静止观测的视觉量距与尺读数之差，X 向约 +1.5 mm，Y 向约 −5.0 mm。第一次棋盘中心相对名义桌面高度差约 −1.0 mm。两次摆放不同，不能将差值合成三维绝对误差或用作固定补偿。直接使用本包无需复测。

**项目验收通过。** 2026 年 12 月 22 日，使用者确认接受本套设备的设零后标定和手眼标定。v1.0.1 记录这项结论，沿用 v1.0.0 的全部数值参数。验收范围为 RGB 离线定位，未涵盖三维绝对精度、夹持中心 TCP 或真机自动执行。

在下载目录运行下面的示例。坐标转换只需 Python 3.8 或更高版本，无需解压、安装依赖、连接机械臂或重新标定。Windows 可将 `python3` 换成 `python`。

```bash
python3 nero_d435_calibration-1.0.1.zip --q 0.1 -1.1 -0.2 1.7 -0.1 -0.15 1.4 --pixel 800 420 0.4
```

示例使用模拟输入，结果 `point_base_m` 约为 `[-0.231114, 0.092149, 0.219499]` 米。使用时请把 `--q` 后的七个数换成同步反馈角（弧度），把 `--pixel` 后的三个数换成原始彩色像素 u、v 和对应的彩色光学 Z（米）。如果已经有彩色光学系三维坐标，改用 `--point X Y Z`，单位为米。

**直接使用**  输入本套设备同步的七轴反馈与 1280 × 720 原始彩色图像数据。无需运行标定或复测。参数在 2026-12-19 手动设零前拟合，12 月 22 日以同一组参数复测。本包仅用于离线计算，不连接机械臂，不下发指令。绝对定位和抓取落点尚未验证。

## 在解压目录或源码中运行

需要在 Python 项目中调用时，将 ZIP 解压到单独的文件夹，复制其中的 `nero_d435_calibration` 目录。在该目录的上一级运行。以下输入均为演示数据。

```bash
python3 nero_d435_calibration --demo
python3 nero_d435_calibration --q 0.1 -1.1 -0.2 1.7 -0.1 -0.15 1.4 --pixel 800 420 0.4
python3 nero_d435_calibration --q 0.1 -1.1 -0.2 1.7 -0.1 -0.15 1.4 --point 0.05 -0.03 0.4
```

只传 `--q` 即可得到 4×4 的 `T_base_camera`。指定 `--pixel` 或 `--point` 还会输出基座坐标 `point_base_m`。用 `--version` 可查看软件包版本。

## 在 Python 中调用

```python
import nero_d435_calibration as cal

q = [0.1, -1.1, -0.2, 1.7, -0.1, -0.15, 1.4]  # joint1 到 joint7，弧度
cfg = cal.load_calibration()
K, D = cfg["camera"]["K"], cfg["camera"]["D"]
T = cal.base_from_camera(q)
xyz = cal.point_to_base(q, [0.05, -0.03, 0.4])  # 彩色光学系三维点，米
xyz_from_pixel = cal.pixel_to_base(q, 800, 420, 0.4)  # 原始 RGB 像素及其光学 Z，米
```

- **关节角**使用曝光时刻的原始反馈。函数已应用七轴补偿与手眼外参，不要重复补偿、叠加名义 TF 或把补偿写入控制器。
- **像素**使用未裁剪、未缩放、未去畸变的原始彩色图像。最后一项是同一点在彩色光学系沿 Z 轴的深度（米）。只有二维像素无法确定三维位置。原始深度流中的点需先用本设备的流间外参转到彩色光学系，再调用 `point_to_base`。
- **点云**可对同一时刻的所有彩色光学系三维点复用 `T`。齐次列向量满足 `p_base = T @ p_color_optical`。函数返回 Python 列表，使用 NumPy 时可先调用 `np.asarray(T)`。

## 参数与复核

[camera_calibration.json](camera_calibration.json) 中的内参、畸变、七轴补偿和手眼矩阵与[原始定版文件](https://github.com/47K3/Model_assets/blob/f23653c6bbfff33a6d49c8b117c2ea4b2efac48a/nero_d435_assets/config/camera_calibration.json)一致，请配套使用。`T_flange_camera` 将彩色光学系的点变换到法兰系。

```text
q_eff = q + radians(bias_deg) + (q - center_rad) * slope_percent / 100
T_base_camera = FK(q_eff) @ T_flange_camera
```

[base_to_flange.urdf](base_to_flange.urdf) 从[原始 URDF](https://github.com/47K3/Model_assets/blob/f23653c6bbfff33a6d49c8b117c2ea4b2efac48a/nero_d435_assets/urdf/nero_d435.ros.urdf)提取 `base_link` 到 `flange_link` 的运动学链，仅用于正运动学。[模型许可](NERO_MIT_LICENSE.txt)

## 复算设零后的记录（可选）

普通定位不会读取复测数据。只有复算 85 帧观测才需要 NumPy、SciPy 和 OpenCV。若已有这三个库，直接运行第二行。缺少依赖时建议在独立虚拟环境运行第一行。

```bash
python3 -m pip install -r nero_d435_calibration/requirements-replay.txt
python3 nero_d435_calibration --replay
```

[观测数据](observations_20261222.json)仅含视角编号、曝光时的关节反馈 `q_rad` 和按棋盘方向统一排列的 54 个原图角点 `uv_px`。程序校验数据摘要，使用 219 × 153 mm 棋盘的 9 × 6 内角点求解 PnP，然后应用随包补偿与正运动学。数据中没有照片、时间戳、设备序列号或控制指令。

每个视角 5 帧，02–14 相对 01 的中心位置 RMS 为 **2.223 mm**，最大偏移 **3.337 mm**，旋转 RMS **0.233°**。15 返回 01 和 16 返回 00 的偏移分别为 1.228 mm 和 0.433 mm。设零前的位置 RMS 为 2.113 mm。[完整记录与静止复查](https://github.com/47K3/Model_assets/blob/main/nero_d435_assets/VALIDATION.md#腕部-rgb-标定复测)

配置中的 `validation.evaluation_mode` 为 `report_only`，`consistency_pass` 为 `null`，没有默认精度上限。退出码 0 表示计算完成。程序从 `calibration_acceptance` 读取项目验收结论。设零后标定和手眼标定已由使用者确认通过，绝对精度仍未独立测定。
