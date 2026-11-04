Nero 与 D435 本地模型转换及装配验收说明

当前状态
文件转换已完成首版，装配状态为 REVIEW_DRAFT_FACE_CONTACT_ONLY。
本目录尚未上传、提交或推送到任何仓库；用户尚未验收。
相机和机械臂均未连接；本次未启动硬件驱动或 CAN。

重要装配发现
用户原始连接件是直径 57 mm、总厚 19 mm 的圆形零件。
原始坐标单位 mm，圆盘平面为 XZ，光滑面 y=0，背面凸台端面 y=-19。
四个贯穿孔直径 4 mm，孔中心 (x,z)=(±13.6,±13.6) mm，方形孔距 27.2 mm。
凸台端的沉孔直径 5.6 mm。上述尺寸来自原文件解析，而非原来的近似支架。
D435 官方背部双 M3 孔距为 45 mm，现有圆件孔位不能直接配准。

按用户选择，相机背面先与连接件背面凸台端面接触。
Nero 端安装位姿尚未给出，本版仅以末端法兰居中放置制作审查草案；
保留官方夹爪原位，未擅自平移夹爪或修改其 TCP。
此放置下相机碰撞包络与夹爪本体穿入约 42.5 mm，连接件也存在干涉。
这是当前假定安装位姿的检查结果，不能证明所有可能的装配方式都不可行。
仅指定一个接触面不能确定全部六自由度装配位姿或螺栓配准。
在确认安装结构、孔位和避让方式之前，本模型不可作为抓取实验的最终模型。

先看哪些文件
1. validation/connector_native_views.png：真实原文件转换后的零件三视图。
2. validation/nero_d435_wrist_review.png：实际居中贴合草案，可观察干涉。
3. validation/nero_d435_exploded.png：将相机组件横移 120 mm 以便查看。
   分解图的平移仅用于显示，不是实际安装位置。
4. validation/assembly_review.json：具体干涉对和当前待确认项。
5. 文件用途分类.csv：按仿真软件查找入口文件。

文件分类
source_cad/connector.SLDPRT
  用户原件的逐字节副本。保留可编辑的原始 SolidWorks 文件。
cad/connector_faceted.step
  有效的 FACETED_BREP 分面 STEP，单位 mm；由原件的显示三角网格生成。
  通过独立 OpenCASCADE 读取、表面网格生成、体积比对。
  不包含可编辑圆柱/孔的解析 CAD 特征，不能替代原件作为加工设计依据。
cad/connector.cadir.json
  原件本地解码的几何中间数据，单位 mm，用于复现网格提取。
meshes/visual/connector_native.stl、obj、glb
  从 SLDPRT 内置显示网格直接提取，单位 m，1670 个三角面，封闭且法向一致。
meshes/collision/connector_conservative_hull.stl
  连接件的保守凸包，会填充孔和凹槽；不是螺栓装配的精确接触几何。
meshes/source/robot、meshes/source/d435
  Nero 官方及 RealSense 官方原始网格和既有转换件；来源见 provenance/sources.json。
  相机视觉使用官方 D435 网格；碰撞使用包含整个外形并外扩 1.5 mm 的实体盒。

urdf/nero_d435.urdf
  相对路径、可独立移动的主 URDF，包含真实连接件、D435 可视和碰撞模型。
urdf/nero_d435.ros.urdf
  同一模型的 ROS package:// 路径版本，ROS 2/RViz 的入口。
urdf/nero_d435.exploded.urdf
  仅供查看分解关系，不能用于规划或验证安装位姿。
mujoco/nero_d435.xml、mujoco/scene.xml
  MuJoCo MJCF。9 个物理关节坐标、8 个独立位置驱动、1 个腕部模拟相机。
  两指通过 equality 约束 q2=-q1；标准网格接触按 MuJoCo 凸包处理。
  无默认物体抓取任务，也不代表抓取成功。
gazebo/model.sdf、gazebo/preview.sdf、gazebo/world.sdf
  Gazebo Sim 的 SDF 1.9，分别为固定基座动态模型、静态预览和示例世界。
  提供 RGB-D sensor 定义；相机和关节控制器的 ROS bridge 尚未配置。
  SDF/Usd 两指需发送成对目标，本版没有随模型安装控制系统。
  本机只有旧版 libsdformat9，不能把其对 SDF 1.9 的退出码 0 当作验证通过。
gazebo_classic/nero_d435.preview.urdf、nero_d435.preview.sdf
  针对本机 Gazebo Classic 的静态预览，SDF 1.7 转换及语法检查已通过。
  URDF 带 gazebo_ros_camera 预览插件，不包含运动控制器。
isaac_sim/nero_d435.usd、nero_d435.usda
  二进制及文本 OpenUSD；嵌入全部网格，默认 prim /nero_d435，m 单位，Z 向上。
  含刚体、质量/惯量、关节限制、驱动、保守碰撞及光学相机 prim。
  OpenUSD 检查不等于 Isaac Sim/PhysX 运行验证。
  RGB/深度 render product 及 ROS bridge 需在 Isaac Sim 中配置。
isaac_lab/model_cfg.py
  Isaac Lab 2.3.x 配置参考，复用上面的 USD；本机未安装 Isaac Lab，未运行验收。
  提供 symmetric_finger_targets(w) 输出 [w/2,-w/2]，USD 内未写入 PhysX mimic。

查看方法
本机已构建独立预览工作区：/home/zyw/nero_lab/model_assets_review_ws。
执行以下脚本打开 RViz 和关节滑块；使用 ROS_DOMAIN_ID=88：
  bash /home/zyw/nero_lab/model_assets_local/nero_d435_assets/view_in_rviz.sh
这只发布模型与关节状态，不启动机械臂驱动、轨迹执行器或抓取程序。
RViz 中勾选 RobotModel 的 Collision Enabled 可查看保守碰撞包络。

MuJoCo 本地只读预览：
  /home/zyw/nero_lab/.venv-model-assets/bin/python /home/zyw/nero_lab/model_assets_local/nero_d435_assets/mujoco/preview.py

在装有 Gazebo Sim 的机器上，父目录加入 GZ_SIM_RESOURCE_PATH 后再加载：
  export GZ_SIM_RESOURCE_PATH=/path/to/model_assets_local
  gz sim /path/to/model_assets_local/nero_d435_assets/gazebo/world.sdf
本机安装的是 Gazebo Classic，这条 Gazebo Sim 命令尚未在本机运行。
不要将 Gazebo Sim 的 1.9 文件直接当作本机 Classic 的预览入口。

本轮验证
validation/native_mesh_summary.json：封闭、单连通、法向一致。
validation/faceted_step_validation.json：1 个实体，分面 STEP 与 STL 体积相对差约 1e-12。
validation/format_validation.json：资源闭合、关节数量、16 组 URDF/MJCF FK、SDF/USD 零位变换。
validation/usd_compliance.json：OpenUSD 26.8 的 28 个 validator，0 个错误。
validation/gazebo_validation.json：Classic 转换检查及未运行的平台边界。
独立 ROS 预览包 colcon 构建通过，launch 参数检查通过。
MuJoCo 200 步数值有限仅为基础格式检查；不作为装配无干涉或抓取成功证明。
质量参数：连接件按铝密度 2700 kg/m³ 估算，相机 72 g；材料和载荷均未实测。

转换复现
转换环境独立保存于 /home/zyw/nero_lab/.venv-model-assets，未修改 EdgeGrasp 环境。
requirements-conversion.txt 记录 Python 依赖。cadmpeg v0.6.7 是单独本地 CLI。
tools/convert_native.py：从 cadir 恢复原生三角网格，可通过 --cadmpeg 指定本地 CLI。
tools/faceted_step.py：从封闭原生网格写入和检查分面 STEP。
tools/build_bundle.py：从随包保存的模板和网格生成 URDF/MJCF/SDF/USD。
assembly_input.json 是安装位姿输入；改动后重新生成全部格式并重做验收。
tools/build_interfaces.py：生成软件入口和分解预览。
validate.py --physics：执行模型文件一致性检查。
tools/review_assembly.py：渲染并检查指定干涉对，--exploded 输出分解图。
原生解析 STEP 导出仍有拓扑/缝合问题，失败结果保存在 validation/failed_analytic_step。
该失败路径与已验证的分面 STEP 分开存放，没有伪装成解析 CAD 转换成功。

验收与后续上传
先验收原件外形、安装面、实际孔位、相机朝向、与夹爪的避让和各软件导入效果。
当前尚需确认：改用参考仓库的相机支架、另做转接结构，或先只验收转换件。
待用户明确验收后，再按其指示整理上传范围与仓库目标。
源 CAD 的再分发条款未被推定为 MIT/Apache；官方 Nero 和 D435 许可证分别保存。
