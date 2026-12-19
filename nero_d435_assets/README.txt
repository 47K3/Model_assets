Nero 与 D435 本地模型验收包

当前状态
已按用户选择，使用参考仓库的 D435 支架适配 Nero；原圆形连接件单独归档。
本包保留名义 CAD 装配，另提供腕部 D435 实测 RGB 标定数据。
config/camera_calibration.json 为本次定版，使用范围和复测记录见 README.md 与 VALIDATION.md。

建议先查看
validation/nero_d435_wrist_review.png：实际 URDF 渲染的腕部装配。
validation/nero_d435_overview.png：整机预览。
preview.png：与示例仓库相同方式的 MuJoCo 实际渲染，带地面、灯光和阴影。
previews/wrist.png、previews/camera_front.png：MuJoCo 腕部和相机镜头侧特写。
validation/nero_d435_exploded.png：相机组件横移 120 mm 的分解显示，不是安装位姿。
urdf/nero_d435.urdf：主 URDF，使用相对路径，可随目录移动。
文件用途分类.csv：各仿真软件对应的入口。
validation/assembly_review.json：碰撞检查结果及适用范围。

装配依据
支架来自参考仓库固定提交 a87331b805feaea087477154d8a1f266e394345a。
原 STL 的 SHA256 为 ce6097392dd201a2d930a1772fc8799b675abdef460030c3e115f1fa28ccb439。
从参考支架提取直径 3.4 mm 的 12 mm 双孔；从 Nero 官方夹爪网格提取对应
直径 2.5 mm 的 12 mm 双孔，以孔中心和相反的贴合面法向进行刚性配准。
不缩放、不变形支架，不使用 Piper 机械臂的关节或控制程序。
配准记录见 validation/reference_mount_registration.json。
D435 与支架沿用参考模型的背部 45 mm 双 M3 孔 B 排名义装配关系。
相机本体采用本机 RealSense 官方 4.58.2 模型及坐标约定。
Nero 本体、关节限位和夹爪 TCP 均保留当前官方版本，没有为避让而移动夹爪。

装配尺寸、螺钉规格、接触公差仍须实物核对；孔径不同不能直接推定螺纹规格。
离线定位需配套使用 RGB 内参、畸变、七轴补偿和手眼矩阵。采集在手动设零前完成。
设零后未验证绝对精度，不用于自动执行。深度流仍需使用对应设备的参数。

文件用途
URDF / ROS 2 / RViz
  urdf/nero_d435.urdf：可移动的相对路径版本。
  urdf/nero_d435.ros.urdf：package://nero_d435_assets 路径版本。
  urdf/nero_d435.exploded.urdf：分解显示，不能用于规划。
  launch/display.launch.py：只发布模型和关节状态，不启动机械臂驱动或轨迹控制。
  7 个臂关节、2 个物理手指；URDF 中第二指 mimic 第一指，倍率 -1。
  config/nero_d435.srdf 仅排除直接相邻链节及已核对的支架/夹爪贴合接触对。
  未添加全局 Never 豁免；相机、支架对非安装链节和手指仍可做碰撞检测。
MuJoCo
  mujoco/nero_d435.xml、mujoco/scene.xml：模型与场景。
  9 个关节位置、8 个独立位置驱动、1 个腕部模拟相机。
  两指 equality 约束 q2=-q1；总开口 w=q1-q2，对称指令为 [w/2,-w/2]。
  mujoco/preview.py 只查看审查姿态，不步进物理、不执行抓取任务。
Gazebo Sim
  gazebo/model.sdf：SDF 1.9，固定基座动态模型。
  gazebo/preview.sdf：包含地面、灯光、系统和静态机器人的完整预览 world。
  gazebo/world.sdf：示例世界，包含 RGB-D sensor 所需系统。
  尚未提供关节控制器或 ROS bridge，手指需同步发送成对目标。
Gazebo Classic（本机）
  gazebo_classic/nero_d435.preview.urdf、nero_d435.preview.sdf。
  静态预览及 gazebo_ros_camera 配置；SDF 1.7 转换和语法检查已通过。
  不包含机械臂运动控制器。
Isaac Sim / OpenUSD
  isaac_sim/nero_d435.usd：二进制、自包含网格的模型。
  isaac_sim/nero_d435.usda：等价文本版本。
  默认 prim 为 /nero_d435，m 单位，Z 向上；带刚体、惯量、关节限位、驱动和碰撞。
  光学相机 prim 已提供；RGB/深度 render products 与 ROS bridge 需另行配置。
  USD 角度限位为度；URDF/MJCF/SDF 的角度为弧度。
  两个手指在 USD 中独立，需下发成对目标；未写入 PhysX mimic 扩展。
Isaac Lab
  isaac_lab/model_cfg.py：面向 2.3.x 的配置参考，复用同一 USD。
  isaac_sim/model_cfg.py：与示例仓库相同位置的兼容入口，转入同一份配置。
  symmetric_finger_targets(w) 输出显式的 [w/2,-w/2]。
  本机未安装 Isaac Sim/Isaac Lab，尚未做其引擎内运行验收。
通用网格
  meshes/visual/nero_d435_mount.stl、obj、glb：适配到 Nero 法兰坐标的支架。
  meshes/source/reference_mount/piper_d435_wrist_mount.stl：未改动的参考原件。
  meshes/source/robot、meshes/source/d435：Nero 和 RealSense 官方原始资源。
  meshes/collision/：支架和夹爪本体的分解凸碰撞体。

碰撞与动力学
支架采用 21 个凸体，外扩 0.25 mm；夹爪本体也进行凸分解，避免整体凸包
把安装空隙、导轨间隙填满。原始视觉网格、质量和惯量来源分别保留。
相机碰撞是完整可视外形外扩 1.5 mm 的实体盒，包含官方 DAE 的后侧突出部分。
凸分解覆盖及近邻检查见 validation/ 中相应报告；细小螺孔可能被碰撞代理填充。
原始封闭网格的实体相交检查仅在贴合面检出约 0.12 微米厚的数值薄片，
属于 STL/浮点残差。凸碰撞代理在该安装接触对的重叠另行标注，不能当作真实穿入。
支架质量按 2700 kg/m³ 均匀密度估算；相机质量按 72 g，均未实测。
执行器参数仅供仿真起步，不是已辨识的实机参数。

原圆形连接件归档
archived_parts/round_connector/source_cad/connector.SLDPRT：原件逐字节副本。
archived_parts/round_connector/cad/connector_faceted.step：有效的分面 STEP，单位 mm。
archived_parts/round_connector/meshes/visual/connector_native.stl、obj、glb：单位 m。
该圆件直径 57 mm、厚 19 mm、四孔中心距 27.2 mm，并非当前采用的相机支架。
STEP 保留原件的显示三角网格，不包含可编辑的解析圆柱/孔特征。
SLDPRT 原件保留；分面 STEP 通过独立读取、表面网格和体积一致性检查。
解析 STEP 的失败尝试与原先圆件装配草案保存在归档目录，仅用于追溯。

本机查看方法
已建立独立预览工作区 /home/zyw/nero_lab/model_assets_review_ws。
打开 RViz 与关节滑块，使用独立 ROS_DOMAIN_ID=88：
  bash /home/zyw/nero_lab/model_assets_local/nero_d435_assets/view_in_rviz.sh
脚本默认加载源码目录，关节初值取自 joint_metadata.json 的 initial_pose。
默认采用 Nero 官方 home：joint1–joint7 全为 0，两指均为 0（夹爪闭合）。
关节滑块只改变显示模型。
也可在只 source /opt/ros/humble/setup.bash 的终端直接启动源码文件：
  cd /home/zyw/nero_lab
  ros2 launch model_assets_local/nero_d435_assets/launch/display.launch.py
源码方式自动在内存中解析网格路径，不依赖 nero_d435_assets 的包索引。
若采用包名启动，则先加载已构建的预览工作区：
  source /home/zyw/nero_lab/model_assets_review_ws/install/setup.bash
  ros2 launch nero_d435_assets display.launch.py
只加载 /opt/ros/humble 时，使用包名查找自建包会报 PackageNotFoundError。
RViz 的 RobotModel 中勾选 Collision Enabled 可显示碰撞体。
MuJoCo 效果预览（与示例仓库的 preview.png 使用相同渲染器）：
  bash /home/zyw/nero_lab/model_assets_local/nero_d435_assets/view_in_mujoco.sh
默认显示整机，可用鼠标旋转、平移和滚轮缩放。
预设腕部特写：
  bash /home/zyw/nero_lab/model_assets_local/nero_d435_assets/view_in_mujoco.sh --view wrist
预设相机镜头侧特写：
  bash /home/zyw/nero_lab/model_assets_local/nero_d435_assets/view_in_mujoco.sh --view camera_front
以上只更新可视化姿态，不进行动力学步进。模型默认采用 Nero 官方 home 位姿。
重新生成三张真实模型效果图：
  /home/zyw/nero_lab/.venv-model-assets/bin/python /home/zyw/nero_lab/model_assets_local/nero_d435_assets/mujoco/render_previews.py
灯光场景位于 mujoco/preview_scene.xml，视角预设位于 mujoco/preview_common.py。
渲染器及图像信息保存在 previews/render_info.json。
不要把 Gazebo Sim 的 SDF 1.9 直接当作本机 Gazebo Classic 的入口。
在安装 Gazebo Sim 的机器上，设置 GZ_SIM_RESOURCE_PATH 为本包父目录后加载 world.sdf。

验证范围
validation/format_validation.json：资源闭合、关节数量、16 组 URDF/MJCF/SDF/USD 运动学。
validation/usd_compliance.json：OpenUSD 验证器结果，不等价于 PhysX 引擎运行验收。
validation/gazebo_validation.json：本机 Classic 检查及 Gazebo Sim 的验证边界。
validation/reference_mount_registration.json：孔中心及贴合面配准。
validation/assembly_review.json：安装附近的碰撞代理检查。
原始圆件转换的验证报告已随圆件归档。
独立 ROS 包构建和 URDF 解析已通过；MuJoCo 编译和短步数值检查已通过。
这些检查不是完整抓取任务的成功证明。本轮没有重跑抓取、训练或硬件实验。

重新生成
转换环境为 /home/zyw/nero_lab/.venv-model-assets，未修改 EdgeGrasp 环境。
依赖见 requirements-conversion.txt。所有 CAD 转换均在本地进行。
tools/adapt_reference_mount.py：从双孔和贴合面计算参考支架适配关系。
assembly_input.json：名义安装输入，修改后须重新生成并验证全部格式。
tools/process_mount_collision.py：处理本地 V-HACD 输出，生成凸碰撞文件。
tools/build_bundle.py：从随包模板和资源统一生成 URDF/MJCF/SDF/USD。
tools/build_interfaces.py：生成软件入口和分解显示。
config/camera_extrinsics_nominal.json 保存新模型的法兰至各相机坐标系变换。
后续接入 EdgeGrasp 应从新模型读取 TF，不能沿用原近似支架配置中的安装偏移。
validate.py：标准库、只读校验 SHA256、资源和文件完整性。
validate.py --physics --usd：分别增加 MuJoCo/SDF 及 OpenUSD 的数值校验。
完整的对照说明和验证范围见 README.md、VALIDATION.md。
tools/convert_native.py 与 tools/faceted_step.py：复现归档圆件的转换。
SHA256SUMS 和 asset_manifest.json 记录本地验收版本。

装配验收与许可
请先核对预览、安装面、孔位、相机朝向、夹爪开合间隙和目标软件导入效果。
许可证和来源保存在 licenses/ 与 provenance/。参考仓库原许可证及声明完整保留。
用户原始 CAD 的再分发许可未被推定为 MIT 或 Apache。
