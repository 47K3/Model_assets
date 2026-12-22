Nero 与 D435 装配及转换说明

模型入口和腕部 RGB 定版参数的用法见 README.md。复测结果见 VALIDATION.md。
现场量尺与桌面高度对照见 validation/calibration_statement.md。两次棋盘摆放不同，各方向差值不能合成为三维绝对误差。

装配依据
支架来自 https://github.com/JJLin00001/Model_assets
对应提交为 a87331b805feaea087477154d8a1f266e394345a。
原 STL 的 SHA256 为 ce6097392dd201a2d930a1772fc8799b675abdef460030c3e115f1fa28ccb439。
从参考支架提取直径 3.4 mm 的 12 mm 双孔。从 Nero 官方夹爪网格提取对应
直径 2.5 mm 的 12 mm 双孔，以孔中心和相反的贴合面法向进行刚性配准。
不缩放、不变形支架，不使用 Piper 机械臂的关节或控制程序。
配准记录见 validation/reference_mount_registration.json。
D435 与支架沿用参考模型的背部 45 mm 双 M3 孔 B 排名义装配关系。
相机本体采用 RealSense 官方 4.58.2 模型及坐标约定。
Nero 本体、关节限位和夹爪 TCP 沿用官方模型。

装配尺寸、螺钉规格、接触公差仍须实物核对。孔径不同不能直接推定螺纹规格。

模型与坐标
  urdf/nero_d435.exploded.urdf 仅供分解显示，相机组件横移 120 mm，不用于规划。
  config/camera_extrinsics_nominal.json 保存仿真装配的名义变换。
  config/camera_calibration.json 保存实机离线定位的定版标定参数。
  config/nero_d435.srdf 仅排除直接相邻链节及已核对的安装接触对。
  USD 默认 prim 为 /nero_d435，单位 m，Z 向上。USD 角度限位为度，
  URDF、MJCF 和 SDF 的角度单位为弧度。
  Isaac Lab 中 symmetric_finger_targets(w) 返回两指目标 [w/2, -w/2]。
  仿真相机使用通用投影参数。控制器、图像桥接和点云接口由应用配置。

网格与碰撞
  meshes/visual/nero_d435_mount.stl、obj、glb：适配到 Nero 法兰坐标的支架。
  meshes/source/reference_mount/piper_d435_wrist_mount.stl：未改动的参考原件。
  meshes/source/robot、meshes/source/d435：Nero 和 RealSense 官方原始资源。
  meshes/collision/：支架和夹爪本体的分解凸碰撞体。

支架采用 21 个凸体，外扩 0.25 mm。夹爪本体也进行凸分解，避免整体凸包
把安装空隙、导轨间隙填满。原始视觉网格、质量和惯量来源分别保留。
相机碰撞是完整可视外形外扩 1.5 mm 的实体盒，包含官方 DAE 的后侧突出部分。
凸分解覆盖及近邻检查见 validation/ 中相应报告。细小螺孔可能被碰撞代理填充。
原始封闭网格的实体相交检查仅在贴合面检出约 0.12 微米厚的数值薄片，
属于 STL/浮点残差。凸碰撞代理在该安装接触对的重叠另行标注，不能当作真实穿入。
支架质量按 2700 kg/m³ 均匀密度估算，相机质量按 72 g 估算，均未实测。
执行器参数仅供仿真使用，尚未做实机辨识。

原圆形连接件归档
archived_parts/round_connector/source_cad/connector.SLDPRT：原件逐字节副本。
archived_parts/round_connector/cad/connector_faceted.step：有效的分面 STEP，单位 mm。
archived_parts/round_connector/meshes/visual/connector_native.stl、obj、glb：单位 m。
该圆件直径 57 mm、厚 19 mm、四孔中心距 27.2 mm，不参与当前装配。
STEP 保留原件的显示三角网格，不包含可编辑的解析圆柱/孔特征。
SLDPRT 原件保留。分面 STEP 通过独立读取、表面网格和体积一致性检查。

转换与维护
  依赖见 requirements-conversion.txt，安装输入见 assembly_input.json。
  tools/adapt_reference_mount.py 通过双孔与贴合面计算支架变换。
  tools/process_mount_collision.py 将 V-HACD 输出转换为凸碰撞体。
  tools/build_bundle.py 从模板和资源生成 URDF、MJCF、SDF 与 USD。
  tools/build_interfaces.py 生成软件入口和分解显示。
  tools/convert_native.py 与 tools/faceted_step.py 用于归档圆件转换。
  mujoco/render_previews.py 生成预览图，渲染信息见 previews/render_info.json。
  修改资产后同步更新 asset_manifest.json 和 SHA256SUMS，再运行 python3 validate.py。

许可
  许可证和来源见 licenses/ 与 provenance/。请保留上游许可证及声明。
  请单独确认原始 CAD 的再分发授权，不能直接套用模型的 MIT 或 Apache 许可。
