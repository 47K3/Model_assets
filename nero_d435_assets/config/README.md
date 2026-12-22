# 腕部相机配置

| 文件 | 用途 |
| --- | --- |
| [camera_calibration.json](camera_calibration.json) | v1.0.1 实测 RGB 离线定位。内参、畸变、七轴补偿与手眼矩阵配套使用。 |
| [camera_extrinsics_nominal.json](camera_extrinsics_nominal.json) | URDF 名义装配几何。使用实测手眼矩阵时不要再叠加这份变换。 |

本套设备已通过使用者确认的设零后标定和手眼标定验收。项目结论见 `calibration_acceptance.status = "accepted"`。数值复测保留 `validation.consistency_pass = null`，因为没有使用固定阈值判定。三维绝对精度和自动执行仍分别为 `false`。

参见[使用方法](../README.md#使用方法)和[标定精度声明](../validation/calibration_statement.md)。两次量尺时棋盘位置不同，各方向读数仅供参考，不能合成为三维定位误差或写入补偿参数。
