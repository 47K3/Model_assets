# Nero 与 D435 校验记录

对照 `JJLin00001/Model_assets` 的固定基座 Piper 单 D435 资产，范围为模型与配置交付，不包含 Go2 或完整抓取控制系统。比对提交为 `a87331b805feaea087477154d8a1f266e394345a`。

## 文件与配置

URDF 两种资源路径、MJCF 模型和场景、SDF 模型与完整预览 world、USD/USDA、Isaac Lab 配置、预览图、关节元数据、来源、许可证及 SHA256 清单均已提供。Isaac Lab 在 `isaac_sim/model_cfg.py` 提供与参考仓库相同位置的入口。

默认姿态为 Nero 官方 home：七个臂关节为零，夹爪闭合。ROS 预览、MuJoCo home key、Isaac Lab 初值及预览图片使用同一默认约定。

## 已完成的软件检查

- URDF 原生解析、独立 ROS 2 Humble 工作区构建、源码路径及包名 launch 入口检查。
- RViz 和关节发布节点启动；只读收到 9 个物理关节状态。
- MuJoCo 模型、动态场景和展示场景编译；9 个位置坐标、8 个独立位置驱动、1 台模拟相机。
- 默认 home 的 200 步短时物理检查，状态有限；不作为抓取成功证明。
- MuJoCo EGL 离屏渲染；整机、腕部及镜头侧图片已目视检查。
- 参考支架与 Nero 的双孔及贴合面配准；原始网格安装接触检查和夹爪开口采样检查。
- OpenUSD 打开、单位、层级、关节框架、质量和资源闭包检查；验证器记录见 `validation/usd_compliance.json`。
- Gazebo Classic SDF 1.7 转换和原生语法检查。

本轮静态、跨格式运动学、独立复制和安装包校验的工具输出保存在本机 `nero_lab/runs/model_assets_comparison_20261104/`。可用 `validate.py --physics --usd` 重新执行，不依赖原始资产工作区。

## 验证命令

```bash
# 标准库、只读：文件哈希、清单、资源闭包、默认姿态、关节元数据和预览入口
python3 validate.py

# MuJoCo 与 URDF/SDF 的多姿态运动学、质量/质心及短步进
python validate.py --physics

# OpenUSD 与 URDF 的零位、关节数学运动学及质量
python validate.py --usd
```

USD 关节数学运动学检查只验证文件中的轴和局部关节框架，不执行 PhysX 动力学。

## 尚未验收的用途

| 项目 | 当前边界 |
| --- | --- |
| Gazebo Sim Harmonic | SDF 1.9 文件、world、传感器定义已生成；本机没有对应引擎，未原生运行 |
| Isaac Sim 与 PhysX | OpenUSD 文件检查通过；未在 Isaac Sim GUI 或 PhysX 中步进 |
| Isaac Lab | 提供 2.3.x 配置参考；未加载实际 Isaac Lab 环境或开始训练 |
| 相机数据链路 | 需要配置 USD render products、ROS bridge 和抓取网络输入；未验证真实 D435 内参及图像流 |
| 完整抓取与硬件 | 未执行当前资产版本的完整抓取、螺钉/公差验收或实际手眼标定 |

Gazebo Classic 的检查不能代替 Gazebo Sim 1.9 运行验收。当前引擎未验证项与参考仓库的声明范围一致；不能将“已生成全部格式”表述为“全部仿真与抓取用途已运行通过”。
