# Nero 腕部 D435 标定包

[定版参数 `nero_d435_20261219_v1`](camera_calibration.json) 是这套 Nero、支架和 D435 经三轮标定与联合补偿后，在现有条件下取得的最高精度版本。复制整个 `nero_d435_calibration` 目录即可使用。只需 Python 3.8 及以上版本，无需 ROS、网格或第三方库。

**适用范围**为 2026-12-19 手动设零前的同步关节反馈与 1280 × 720 RGB 图像。设零后的绝对定位和抓取落点尚未验证。本包只做离线计算，不连接机械臂或下发指令。

## 快速运行

在本目录的上一级运行，Windows 可将 `python3` 换成 `python`。以下输入均为演示数据。

```bash
python3 nero_d435_calibration --demo
python3 nero_d435_calibration --q 0.1 -1.1 -0.2 1.7 -0.1 -0.15 1.4 --pixel 800 420 0.4
python3 nero_d435_calibration --q 0.1 -1.1 -0.2 1.7 -0.1 -0.15 1.4 --point 0.05 -0.03 0.4
python3 -m unittest nero_d435_calibration.test_calibration
```

只传 `--q` 即可得到 4×4 的 `T_base_camera`。指定 `--pixel` 或 `--point` 还会输出基座坐标 `point_base_m`。上面第二条命令的结果约为 `[-0.231114, 0.092149, 0.219499]` 米。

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

[camera_calibration.json](camera_calibration.json) 与[原始定版文件](https://github.com/47K3/Model_assets/blob/f23653c6bbfff33a6d49c8b117c2ea4b2efac48a/nero_d435_assets/config/camera_calibration.json)一致。内参、畸变、关节补偿和手眼矩阵须配套使用，`T_flange_camera` 将彩色光学系的点变换到法兰系。

```text
q_eff = q + radians(bias_deg) + (q - center_rad) * slope_percent / 100
T_base_camera = FK(q_eff) @ T_flange_camera
```

[base_to_flange.urdf](base_to_flange.urdf) 从[原始 URDF](https://github.com/47K3/Model_assets/blob/f23653c6bbfff33a6d49c8b117c2ea4b2efac48a/nero_d435_assets/urdf/nero_d435.ros.urdf)提取 `base_link` 到 `flange_link` 的运动学链，仅用于正运动学。[模型许可](NERO_MIT_LICENSE.txt)

[固定棋盘复测](https://github.com/47K3/Model_assets/blob/f23653c6bbfff33a6d49c8b117c2ea4b2efac48a/nero_d435_assets/VALIDATION.md#腕部-rgb-标定复测)的位置 RMS 为 2.113 mm，最大偏移为 3.605 mm，旋转 RMS 为 0.260°。这些数值衡量跨视角一致性，复测三项均超出项目验收上限。
