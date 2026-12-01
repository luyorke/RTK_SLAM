# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案；严格按「开源数据集验证 → 四足仿真环境跑通与退化验证 → 自录实机数据验证 → 真机部署」主线推进。
- **当前阶段**：`Phase 1–3 已全部完成并通过修复后全量回归与独立验收，准备进入 Phase 4（真机自录数据验证与部署）`
- **当前状态**：`35/35 自动化单测/集成测试通过（含 MALLOC_PERTURB_=181）；Phase 2 双公开序列（construction_seq1 开发 0.249 m、stadtgarten_seq1 冻结配置独立验证 0.106 m，16/16 与 36/36 全点覆盖）与 Phase 3（wheeled_proxy 全闭环 0.0188 m + 12-DOF 足式 champ_go2 0.0160 m）全部归档`
- **最后更新**：2026-12-01

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `已完成` | 冻结方案 v1.1、实施计划、WSL2(E盘) + ROS 2 Humble + GTSAM 4.2 + Gazebo 11 冒烟通过 |
| **Phase 2** | 开源数据集基线与融合验证 | `已完成` | `FAST_LIO_ROS2` (5/5 PASS)、`rtk_slam_backend` (26 项汇总含 `MALLOC_PERTURB_=181` & ROS 2 节点集成测试 PASS)、`rtk-slam-dataset` 双序列可复现评测（[`results/phase2_dataset_benchmark.md`](./results/phase2_dataset_benchmark.md)） |
| **Phase 3** | 四足 Gazebo 仿真与退化工况验证 | `已完成` | `rtk_sim_degrader` (4/4 PASS) + `quadruped_sim_bringup`（`wheeled_proxy` 全闭环 4 区消融 + 12-DOF 足式 `champ_go2` 实测，[`results/phase3_sim_benchmark.md`](./results/phase3_sim_benchmark.md)） |
| **Phase 4** | 自录数据验证 & 真机部署准备 | `就绪待启动` | 适配云深处 M20 / 宇树 Go2 自录实机 rosbag、标定/外参验证、按需接入双天线航向与高频预测（见第 6 节真机录制检查表） |

---

## 3. 本机实测环境事实（2026-11-30）

- **操作系统**：Windows 11（Build 26200）+ WSL2 `Ubuntu-22.04.5 LTS`（`E:\WSL\Ubuntu-22.04\ext4.vhdx`，配置 10 GB RAM / 12 cores / 4 GB swap / mirrored network）
- **硬件配置**：AMD Ryzen 7 5700U（16 逻辑核心）、16 GB 内存（可用 13.9 GB）、AMD Radeon 核显（**无 NVIDIA 独显**）；磁盘可用空间：`C: 66.9 GB`、`D: 57.7 GB`、`E: 81.1 GB`。
- **已安装工具链**：ROS 2 Humble Desktop、`rmw_cyclonedds_cpp`、GTSAM `4.2a9`、GeographicLib、PCL、Eigen3、Gazebo Classic `11.10.2`、`velodyne_gazebo_plugins`、`ros2_control`、Git 2.55.0、Python 3.12（Windows）/ 3.10（WSL2）。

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
| — | 当前 Phase 1–3 无未决阻塞项；Phase 4 真机实测前需确认具体真机（M20 / Go2）的 LiDAR/IMU/RTK 外参与是否启用双天线定向 | Phase 4 |

---

## 5. 当前工作区文件清单

| 路径 | 用途 | 状态 |
| :--- | :--- | :--- |
| [`PROJECT_RULES.md`](./PROJECT_RULES.md) | 项目协作原则、工程标准、文件清理与接手规范 | 生效中 |
| [`PROGRESS.md`](./PROGRESS.md) | 实时项目进度、环境事实、决策账本与接手入口 | 生效中 |
| [`docs/01_literature_and_engineering_survey.md`](./docs/01_literature_and_engineering_survey.md) | RTK-SLAM 论文、成熟工程框架、数据集与仿真方案调研（已修正 IC-GVINS 分类） | 已完成 |
| [`docs/02_technical_design.md`](./docs/02_technical_design.md) | Phase 1 详细技术实施方案 v1.1 | 已批准冻结 |
| [`docs/03_implementation_plan.md`](./docs/03_implementation_plan.md) | Phase 1B–Phase 3 完整分步实施计划（Task 1–Task 9） | 已全部完成 |
| [`scripts/setup_wsl_ros2.sh`](./scripts/setup_wsl_ros2.sh) | WSL2 Ubuntu 22.04 ROS 2 Humble + GTSAM + Gazebo 11 一键配置脚本 | 已验证 |
| [`scripts/slim_and_inspect_bag.py`](./scripts/slim_and_inspect_bag.py) | 多分包 ROS 2 `.db3` 瘦身、完整性核验与传感器探查脚本 | 已通过单测 |
| [`scripts/download_parallel.py`](./scripts/download_parallel.py) | 支持 SHA-256 校验与原子替换的断点并行下载脚本 | 已通过单测 |
| [`scripts/test_bag_tools.py`](./scripts/test_bag_tools.py) | `slim_and_inspect_bag` / `download_parallel` 单元测试套件 | 5/5 PASS |
| [`scripts/replay_public_dataset.py`](./scripts/replay_public_dataset.py) | 公开数据集单前端共享四后端可复现回放、决策核对与官方评测脚本 | 已验证 |
| [`scripts/eval_sim_benchmark.py`](./scripts/eval_sim_benchmark.py) | Phase 3 无 SE(3) 对齐全局 4 区、1 s RPE、关节行程与决策审计脚本 | 已验证 |
| [`.gitignore`](./.gitignore) / [`.gitattributes`](./.gitattributes) | 仓库卫生规则与 LF 换行保障 | 生效中 |
| [`ros2_ws/src/FAST_LIO_ROS2/`](./ros2_ws/src/FAST_LIO_ROS2/) | 定制版 FAST-LIO2 前端（重力对齐 + Mid-360 `offset_time` + `deskew_enable` + `rosPoseCovariance` + REP-105 TF） | 5/5 GTest PASS |
| [`ros2_ws/src/rtk_slam_backend/`](./ros2_ws/src/rtk_slam_backend/) | 自研 GTSAM 4.2 鲁棒 RTK-SLAM 因子图后端（含 `rtk_decisions.csv`、`/rtk_slam/map_cloud`、快照导出与节点集成测试） | 21 项测试 PASS |
| [`ros2_ws/src/rtk_sim_degrader/`](./ros2_ws/src/rtk_sim_degrader/) | 可控 4 区 + `quality_transitions`（Fix/Float/Single/假固定解/隧道）RTK 退化仿真节点 | 4/4 Pytest PASS |
| [`ros2_ws/src/quadruped_sim_bringup/`](./ros2_ws/src/quadruped_sim_bringup/) | 共享传感架 `rtk_rig.xacro` + `wheeled_proxy` / 12-DOF 足式 `champ_go2` 仿真与 4 区校园世界 | 已通过 Phase 3 验收 |
| [`configs/rtk_slam_dataset.yaml`](./configs/rtk_slam_dataset.yaml) | `rtk-slam-dataset` 冻结配置文件（双公开序列实测通过） | 已冻结验证 |
| [`configs/sim_degrader_4zone.yaml`](./configs/sim_degrader_4zone.yaml) | 仿真 4 区 + 可选 Float/Single 切换 RTK 退化剧本配置 | 生效中 |
| [`configs/sim_quadruped.yaml`](./configs/sim_quadruped.yaml) | 四足仿真统一算法栈配置文件（与真机完全同构） | 已验证 |
| [`results/phase2_dataset_benchmark.md`](./results/phase2_dataset_benchmark.md) / [`phase2_dataset_metrics.json`](./results/phase2_dataset_metrics.json) | Phase 2 双公开序列可复现评测报告与 SHA-256 溯源指标 | 已通过全部门禁 |
| [`results/phase3_sim_benchmark.md`](./results/phase3_sim_benchmark.md) / [`phase3_sim_metrics.json`](./results/phase3_sim_metrics.json) / [`phase3_champ_go2_metrics.json`](./results/phase3_champ_go2_metrics.json) | Phase 3 四轮代理闭环与 12-DOF 足式 `champ_go2` 定量验收报告与指标 | 已通过全部门禁 |

---

## 6. 下一步行动（Phase 4：自录实机数据验证 & 真机部署准备）

进入 Phase 4 前无需修改任何核心算法代码，只需为每款真机（如云深处 M20、宇树 Go2）新建一份 YAML 配置（复制 `configs/rtk_slam_dataset.yaml` 或 `configs/sim_quadruped.yaml` 修改外参/话题）并完成以下实机录制检查：

1. **必备录制话题（ROS 2 `ros2 bag record`）**：
   - 3D LiDAR 点云（`sensor_msgs/msg/PointCloud2`，≥ 10 Hz，保留点内时间字段 `time` / `offset_time` / `timestamp`）；
   - IMU（`sensor_msgs/msg/Imu`，100–200 Hz，先用 `scripts/slim_and_inspect_bag.py` 核验加速度单位是 `g` 还是 `m/s²`）；
   - RTK（`sensor_msgs/msg/NavSatFix`，1–10 Hz，核验 `status.status` 枚举、有效 `position_covariance_type != 0` 与非零对角方差）。
2. **外参实测与时间同步检查**：
   - 精确测量 `T_base_imu`、`T_imu_lidar`、`lever_arm_imu`（`imu_link -> RTK 天线相位中心` 精确至 1 cm）与 `T_imu_eval_base`；
   - 确认雷达/IMU/GNSS 统一对时（PTP/PPS/NTP），如存在固定时延填写 `extrinsics.time_offset_gnss`；
   - 真机起步静止 `2–3 s` 完成重力对齐初始化，随后在开阔天空低速直行 `≥ 3–5 m` 完成 4-DoF 全球自动初始化。
3. **可选增强项（按需与用户协商开启）**：
   - 若真机运控/规划需要 `100–200 Hz` `odom -> base_link`，再启用 IMU 前向预测发布；
   - 若真机配备双天线定向 RTK 且驱动输出航向角话题，可在 `rtk_slam_backend` 挂载单自由度航向因子实现静止冷启动。

---

## 7. 变更日志

- **2026-12-01 (13)**：完成 Codex 深度审查后的全量 P0/P1 修复与双阶段复核——修复 `PoseGraphManager::addKeyframe()` 扩容悬空引用（`MALLOC_PERTURB_=181` 回归锁定）、静止重复 Fix 先验移除条件（`rtk_span_m >= 0.5`）、`FAST_LIO_ROS2` 协方差轴映射、`RtkQualityGate` `covariance_type` 校验、纳秒级点云-里程计精确配对、`/rtk_slam/map_cloud` 定时发布、`rtk_decisions.csv` 逐条审计、非破坏性快照导出、多 `.db3` 瘦身与 SHA-256 下载校验，以及 12-DOF 足式 `champ_go2` + `quality_transitions` 集成；全量 **35/35 自动化测试通过**；完成 Phase 2 双公开序列共享单前端复测（`construction_seq1` 离线 `0.249 m`、`stadtgarten_seq1` 官方 SHA-256 校验后冻结配置独立验证离线 `0.106 m` vs `naive_rtk` `2.747 m` / `lio` `1.267 m` / `RTK` `13.975 m`，36/36 全点覆盖）与 Phase 3 修复后双载体复评（`wheeled_proxy` 离线 `0.0188 m` / 在线 `0.0684 m` + 12-DOF 足式 `champ_go2` 离线 `0.0160 m` / 在线 `0.1355 m`，Zone B 809/809 100% 拒绝），归档 [phase2_dataset_benchmark.md](./results/phase2_dataset_benchmark.md) 与 [phase3_sim_benchmark.md](./results/phase3_sim_benchmark.md)。
- **2026-11-30 (12)**：Task 9（Phase 3）初版验收完成——构建 `quadruped_sim_bringup` 4 区仿真环境并完成 9 路点闭环确定性 4 组消融评测，归档 `results/phase3_sim_benchmark.md`。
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
