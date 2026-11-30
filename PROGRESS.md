# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案；严格按「开源数据集验证 → 四足仿真环境跑通与退化验证 → 自录实机数据验证 → 真机部署」主线推进。
- **当前阶段**：`Phase 2/3 并行推进 — Task 7（数据集下载与评测）& Task 9（四足 Gazebo 仿真搭建与验收）`
- **当前状态**：`Task 8 已完成（rtk_sim_degrader 3/3 pytest 通过）；Task 7 数据集后台拉取中，同步推进 Task 9 四足仿真搭建`
- **最后更新**：2026-11-30

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `已完成` | 冻结方案 v1.1、实施计划、WSL2(E盘) + ROS 2 Humble + GTSAM 4.2 + Gazebo 11 冒烟通过 |
| **Phase 2** | 开源数据集基线与融合验证 | `进行中` | `FAST_LIO_ROS2` 定制、`rtk_slam_backend`（GTSAM 4.2 + 单元测试）、`rtk-slam-dataset` 4 组基线评测 |
| **Phase 3** | 四足 Gazebo 仿真与退化工况验证 | `待开始` | ROS 2 Humble + Gazebo 四足狗仿真（LiDAR+IMU+可控退化 RTK 插件），完成 Fix/Float/失锁/多径全工况验证 |
| **Phase 4** | 自录数据验证 & 真机部署准备 | `待开始` | 适配自录实机 rosbag、标定/外参验证、输出真机部署清单与仓库收口清理 |

---

## 3. 本机实测环境事实（2026-11-30）

- **操作系统**：Windows
- **硬件配置**：AMD Ryzen 7 5700U（16 逻辑核心）、16 GB 内存（可用 13.9 GB）、AMD Radeon 核显（2 GB 共享显存，**无 NVIDIA 独显**）；磁盘可用空间：`C: 66.9 GB`、`D: 57.7 GB`、`E: 81.1 GB`。
- **已安装工具**：Git 2.55.0、Python 3.12.5（含 `numpy`、`scipy`、`matplotlib`、`opencv-python`、`PyYAML`、`pynmeagps`、`pyrtcm`）、VS Code。
- **未安装环境**：WSL2、Docker、ROS/ROS2、CMake、C/C++ 编译器。

---

## 4. 决策账本

### 已确认决策
| 编号 | 决策内容 | 确认时间 |
| :--- | :--- | :--- |
| D-01 | 建立清爽文件体系，建立规则文档与可接手进度文档，严格按进展推进 | 2026-11-30 |
| D-02 | 参考 `rtk-slam-dataset.github.io` 等开源数据集与主流论文/工程方案作为验证基准 | 2026-11-30 |
| D-03 | 开发与仿真环境采用 **WSL2 Ubuntu 22.04 + ROS 2 Humble** | 2026-11-30 |
| D-04 | 目标载体为 **四足机器狗**，主传感器组合为 **LiDAR + IMU + RTK** | 2026-11-30 |
| D-05 | 核心验证主线：**开源数据集验证 → 仿真跑通与退化测试 → 自录实机数据验证 → 真机部署** | 2026-11-30 |
| D-06 | 融合架构定案为 **方案 A**：紧耦合 LIO 前端（FAST-LIO2）+ 自研 ROS 2 Humble GTSAM 状态感知鲁棒 RTK 因子图后端 | 2026-11-30 |
| D-07 | 真机覆盖多款四足/轮足机型（云深处 M20、宇树 Go2 等），算法层通过 YAML 配置与载体解耦 | 2026-11-30 |
| D-08 | 传感器目标规格：40 线或等效固态 LiDAR（≥ 10 Hz，ROS 2 驱动）+ IMU + RTK（水平 0.8 cm + 1 ppm） | 2026-11-30 |
| D-09 | 执行顺序：先完成并审定详细技术实施方案，再进行 WSL2/ROS 2 环境安装与开发 | 2026-11-30 |
| D-10 | WSL2 Ubuntu 22.04 虚拟磁盘放 `E:\WSL\Ubuntu-22.04`（81.1 GB 空闲），下载 `rtk-slam-dataset` 后瘦身（滤除相机）并删除原大包 | 2026-11-30 |
| D-11 | Phase 1–3 先跑通通用单天线模式与 ≥ 10 Hz（与雷达同频）`odom -> base_link`；高频 IMU 预测与双天线航向留待 Phase 4 真机按需扩展 | 2026-11-30 |
| D-12 | `docs/02_technical_design.md` (v1.1) 批准冻结，进入按 `docs/03_implementation_plan.md` 实施阶段 | 2026-11-30 |

### 待与用户协商决策
| 编号 | 待定问题 | 影响范围 |
| :--- | :--- | :--- |
| Q-11 | 确认 `docs/03_implementation_plan.md` 及执行方式（Native 单会话连续推进 vs Subagent-driven），并在 Windows 管理员终端执行 WSL2 `E:` 盘安装命令 | 启动 Task 1（本机非管理员终端无法自动提权安装 WSL2） |

---

## 5. 当前工作区文件清单

| 路径 | 用途 | 状态 |
| :--- | :--- | :--- |
| [`PROJECT_RULES.md`](./PROJECT_RULES.md) | 项目协作原则、工程标准、文件清理与接手规范 | 生效中 |
| [`PROGRESS.md`](./PROGRESS.md) | 实时项目进度、环境事实、决策账本与接手入口 | 生效中 |
| [`docs/01_literature_and_engineering_survey.md`](./docs/01_literature_and_engineering_survey.md) | RTK-SLAM 论文、成熟工程框架、数据集与仿真方案调研 | 已完成 |
| [`docs/02_technical_design.md`](./docs/02_technical_design.md) | Phase 1 详细技术实施方案 v1.1 | 已批准冻结 |
| [`docs/03_implementation_plan.md`](./docs/03_implementation_plan.md) | Phase 1B–Phase 3 完整分步实施计划（Task 1–Task 9） | 执行中（Native） |
| [`scripts/setup_wsl_ros2.sh`](./scripts/setup_wsl_ros2.sh) | WSL2 Ubuntu 22.04 ROS 2 Humble + GTSAM + Gazebo 11 一键配置脚本 | 已验证 |
| [`.gitignore`](./.gitignore) / [`.gitattributes`](./.gitattributes) | 仓库卫生规则与 LF 换行保障 | 生效中 |
| [`ros2_ws/src/FAST_LIO_ROS2/`](./ros2_ws/src/FAST_LIO_ROS2/) | 定制版 FAST-LIO2 前端（强制重力对齐 + `deskew_enable` + 合法 `odom->base_link` TF） | 已通过 GTest (3/3) |
| [`ros2_ws/src/rtk_slam_backend/`](./ros2_ws/src/rtk_slam_backend/) | 自研 GTSAM 4.2 鲁棒 RTK-SLAM 因子图后端（含节点与 launch，全部功能就绪） | 已通过 GTest (11/11) |
| [`ros2_ws/src/rtk_sim_degrader/`](./ros2_ws/src/rtk_sim_degrader/) | 可控 4 区 RTK 退化/持续 NLOS 欺骗/隧道失锁仿真节点 | 已通过 Pytest (3/3) |
| [`configs/sim_degrader_4zone.yaml`](./configs/sim_degrader_4zone.yaml) | 仿真 4 区（开阔/持续假固定解/长隧道/坡道）RTK 退化剧本配置 | 生效中 |
| [`scripts/slim_and_inspect_bag.py`](./scripts/slim_and_inspect_bag.py) | ROS 2 `.db3` 剔除相机话题瘦身与传感器字段/协方差自动探查脚本 | 就绪 |

---

## 6. 下一步行动（Next Action）

1. 执行 Task 4–6：按 TDD 顺序完成自研 C++ 后端 `rtk_slam_backend`（核心数学/杆臂因子 → 4-DoF 初始化与距离界重捕获 → iSAM2/重力约束/GICP 回环/稠密导出与 ROS 2 节点）。
2. 执行 Task 7：`rtk-slam-dataset` 瘦身探查与 4 组基线定量评测。
3. 进入 Phase 3（Task 8–9：四足 Gazebo 仿真与 4 区可控 RTK 退化验收）。

---

## 7. 变更日志

- **2026-11-30 (11)**：Task 8 完成——实现可控 4 区 RTK 退化仿真节点 `rtk_sim_degrader` 与 `configs/sim_degrader_4zone.yaml`，TDD RED(0/3) → GREEN(3/3) 全部通过；同时对齐 `rtk-slam-eval` 的 `[lat,lon,alt]` `enu_origin.json` 格式并通过全部 11/11 后端 GTest。
- **2026-11-30 (10)**：Task 6 完成——实现 `PoseGraphManager`（iSAM2 + `Pose3AttitudeFactor` + `Huber(2.8)` 强制重线性化重捕获 + `PriorFactor` 索引移除 + GICP `Cauchy(2.8)` 回环 + 停机全量 LM 批精化）、`TrajectoryExporter`、`rtk_slam_backend_node` 与统一 `rtk_slam.launch.py`，全部 11/11 GTest 零警告通过。
- **2026-11-30 (9)**：Task 5 完成——实现 4-DoF 重力约束初始化器（`GlobalInitializer`）与抗持续 NLOS 距离界重捕获状态机（`RecaptureManager`），TDD RED → GREEN 4/4 通过（累计 8/8 零警告通过）。
- **2026-11-30 (8)**：Task 4 完成——实现 `rtk_slam_backend` 核心数学层（`GeoConverter`、`LioInterpolator`、`RtkLeverArmFactor` 解析雅可比、`RtkQualityGate`），TDD RED(0/4) → GREEN(4/4) 零警告通过。
- **2026-11-30 (7)**：Task 3 完成——定制 `FAST_LIO_ROS2`（`livox_ros_driver2` 可选编译、斜坡重力对齐、Gazebo 无 `time` 瞬时扫描 `deskew_enable`、REP-105 `odom -> base_link` TF、修正原版发布前未填协方差 bug），`colcon build` 与 GTest 3/3 全部通过。

- **2026-11-30 (6)**：Phase 1B 完成——WSL2 Ubuntu 22.04.5 部署至 `E:\WSL\Ubuntu-22.04\ext4.vhdx`，ROS 2 Humble + CycloneDDS + GTSAM 4.2a9 + GeographicLib + Gazebo 11.10.2 安装及 C++ 冒烟测试全部通过（`geo_err=2.5e-10`）；建立 `~/rtk_slam_ws/src -> /mnt/d/RTK_SLAM/ros2_ws/src` 快速编译软链；进入 Phase 2 Task 3。

- **2026-11-30 (5)**：用户批准设计方案 v1.1 及 E 盘落盘/先单天线 10 Hz 跑通决策（`D-10 ~ D-12`）；确认本机 Windows 11 Build 26200 硬件虚拟化已开启（`VirtualizationFirmwareEnabled=True`）且需管理员权限安装 WSL2；编写完整实施计划 `docs/03_implementation_plan.md`（Task 1–Task 9），更新进度文档。

- **2026-11-30 (4)**：独立 SLAM 工程审查发现 6 项高危数学/ROS 2/Gazebo/数据集契约隐患（`Cauchy` 重捕获卡死、`FAST-LIO2` 斜坡重力未对齐、Gazebo 瞬时扫描去畸变失真、持续 NLOS 绕过重捕获、1 Hz 插值缺陷、TF2 双父节点及 `rtk-slam-eval` 契约），已全部修正升级为 `docs/02_technical_design.md` v1.1，并核查全盘空间，提交终审。
- **2026-11-30 (3)**：Phase 0 收尾完成（记入 `D-06 ~ D-09`）；起草完整 Phase 1 技术实施方案 `docs/02_technical_design.md`，更新进度与文件清单，待评审。

- **2026-11-30 (2)**：记录用户确认的运行环境（WSL2 Ubuntu 22.04 + ROS 2 Humble）、载体（四足狗）、主传感器（LiDAR + IMU + RTK）及四阶段落地主线；补充 `rtk-slam-dataset` ROS 2 话题与四足 Gazebo/ROS 2 工具链核查结果；聚焦收尾 3 个技术确认项。
- **2026-11-30 (1)**：初始化工作区，完成本机环境摸底与 RTK-SLAM 论文/工程/数据集调研；创建 `PROJECT_RULES.md`、`PROGRESS.md`、`docs/01_literature_and_engineering_survey.md`；提出关键选型问题等待用户协商。
