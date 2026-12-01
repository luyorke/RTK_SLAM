# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案；严格按「开源数据集验证 → 四足仿真环境跑通与退化验证 → 自录实机数据验证 → 真机部署」主线推进。
- **当前阶段**：Phase 3 审查中可复现问题的首轮改进和验证已归档。足式上下坡和 Phase 4 仍按 D-13 暂缓。
- **当前状态**：`ee43794` 构建通过四个 ROS 2 包及 34/34 独立测试。四轮 SLAM TF 首趟完成 9/9，终版复跑在最后一段转向前完成 8/9。Go2 终版回放 6,081 条 RTK 时间戳全部匹配且回环数为 0。出口假 Fix 压力场景与 Stadtgarten 零回退条件未达标。原始 Phase 2/3 基准归档保留。
- **最后更新**：2026-12-01

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `已完成` | 冻结方案 v1.1、实施计划、WSL2(E盘) + ROS 2 Humble + GTSAM 4.2 + Gazebo 11 冒烟通过 |
| **Phase 2** | 开源数据集基线与融合验证 | `原基准保留，审查回归有差项` | `ee43794` 冻结配置离线 `0.2227 m` / `0.1018 m`，全点匹配。Stadtgarten 旧基准 `0.0820 m`，两次审查跑离线均高于该值（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 3** | 四足 Gazebo 仿真与退化工况验证 | `标准工况有实证，新增压力项待解` | 四轮完成 SLAM TF 首趟闭环，终版复跑到 8/9。Go2 回放覆盖至坡口。出口 `1.5 m` 假 Fix 复现误接纳，足式上下坡与全闭环按 D-13 待补（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 4** | 自录数据验证 & 真机部署准备 | `暂缓` | 用户确认当前继续仿真，录制和标定检查保留在第 6 节 |

---

## 3. 本机实测环境事实（2026-11-30）

- **操作系统**：Windows 11（Build 26200）+ WSL2 `Ubuntu-22.04.5 LTS`（`E:\WSL\Ubuntu-22.04\ext4.vhdx`，配置 10 GB RAM / 12 cores / 4 GB swap / mirrored network）
- **硬件配置**：AMD Ryzen 7 5700U（16 逻辑核心）、16 GB 内存（可用 13.9 GB）、AMD Radeon 核显（**无 NVIDIA 独显**）；磁盘可用空间：`C: 66.9 GB`、`D: 57.7 GB`、`E: 81.1 GB`。
- **已安装工具链**：ROS 2 Humble Desktop、`rmw_cyclonedds_cpp`、GTSAM `4.2a9`、GeographicLib、PCL、Eigen3、Gazebo Classic `11.10.2`、`velodyne_gazebo_plugins`、`ros2_control`、Git 2.55.0、Python 3.12（Windows）/ 3.10（WSL2）。
- **外部叠加工作空间**：
  - `~/rtk_slam_ws`：Linux ext4 编译目录，`src -> /mnt/d/RTK_SLAM/ros2_ws/src`；
  - `~/rtk_champ_ws`：12-DOF 足式 Go2 仿真叠加包，`~/rtk_champ_ws/src/go2` 固定来源 `https://github.com/anujjain-dev/unitree-go2-ros2`（commit `fdac259518930c8f03e79189c4d0fdd00fc47483`，干净检出，未修改上游源码）。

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
| D-13 | 暂缓真机自录验证，先收口已覆盖的 SLAM 仿真验证，将足式上下坡与全闭环列为待补项 | 2026-12-01 |
| D-14 | 按可复现故障与当前仿真验收执行审查，控制部署工程复杂度 | 2026-12-01 |

### 待与用户协商决策
| 编号 | 待定问题 | 影响范围 |
| :--- | :--- | :--- |
| — | 首款真机型号、可用自录包、LiDAR/IMU/RTK 安装与驱动信息；是否需要双天线定向或高频预测由实际设备和下游接口决定 | Phase 4 |

---

## 5. 当前工作区文件清单

| 路径 | 用途 | 状态 |
| :--- | :--- | :--- |
| [`PROJECT_RULES.md`](./PROJECT_RULES.md) | 项目协作原则、工程标准、文件清理与接手规范 | 生效中 |
| [`PROGRESS.md`](./PROGRESS.md) | 实时项目进度、环境事实、决策账本与接手入口 | 生效中 |
| [`docs/01_literature_and_engineering_survey.md`](./docs/01_literature_and_engineering_survey.md) | RTK-SLAM 论文、成熟工程框架、数据集与仿真方案调研（已修正 IC-GVINS 分类） | 已完成 |
| [`docs/02_technical_design.md`](./docs/02_technical_design.md) | Phase 1 详细技术实施方案 v1.1 | 已批准冻结 |
| [`docs/03_implementation_plan.md`](./docs/03_implementation_plan.md) | Phase 1B–Phase 3 完整分步实施计划（Task 1–Task 9） | 已全部完成 |
| [`docs/04_critical_audit_and_optimization_roadmap.md`](./docs/04_critical_audit_and_optimization_roadmap.md) | 基线审查、证据、改进工作包与本轮执行记录 | 本轮归档 |
| [`scripts/setup_wsl_ros2.sh`](./scripts/setup_wsl_ros2.sh) | WSL2 Ubuntu 22.04 ROS 2 Humble + GTSAM + Gazebo 11 一键配置脚本 | 已验证 |
| [`scripts/slim_and_inspect_bag.py`](./scripts/slim_and_inspect_bag.py) | 多分包 ROS 2 `.db3` 瘦身、完整性核验与传感器探查脚本 | 已通过单测 |
| [`scripts/download_parallel.py`](./scripts/download_parallel.py) | 支持 SHA-256 校验与原子替换的断点并行下载脚本 | 已通过单测 |
| [`scripts/test_bag_tools.py`](./scripts/test_bag_tools.py) | 数据工具测试，含 WSL2 Windows 挂载盘的并发目录发布回归 | WSL2 7/7 PASS |
| [`scripts/replay_public_dataset.py`](./scripts/replay_public_dataset.py) | 公开数据集单前端共享四后端可复现回放、决策核对与官方评测脚本 | 已验证 |
| [`scripts/eval_sim_benchmark.py`](./scripts/eval_sim_benchmark.py) | Phase 3 无 SE(3) 对齐全局 4 区、1 s RPE、`max_gt_rel_jump_m`、关节行程与决策审计脚本 | 已验证 |
| [`.gitignore`](./.gitignore) / [`.gitattributes`](./.gitattributes) | 仓库卫生规则与 LF 换行保障 | 生效中 |
| [`ros2_ws/src/FAST_LIO_ROS2/`](./ros2_ws/src/FAST_LIO_ROS2/) | 定制 FAST-LIO2 前端，含可选静止 IMU 初始化与 REP-105 TF | 6/6 GTest PASS |
| [`ros2_ws/src/rtk_slam_backend/`](./ros2_ws/src/rtk_slam_backend/) | GTSAM RTK 后端，含启动共识、异步回环与离线轨迹插值 | 16/16 唯一测试 PASS |
| [`ros2_ws/src/rtk_sim_degrader/`](./ros2_ws/src/rtk_sim_degrader/) | 四区与隧道出口压力剧本 RTK 退化器 | 5/5 Pytest PASS |
| [`ros2_ws/src/quadruped_sim_bringup/`](./ros2_ws/src/quadruped_sim_bringup/) | 两载体 Gazebo 仿真与可选 SLAM TF 巡航 | 四轮 SLAM 闭环实跑完成 9/9 |
| [`configs/rtk_slam_dataset.yaml`](./configs/rtk_slam_dataset.yaml) | `rtk-slam-dataset` 冻结配置文件（双公开序列实测通过） | 已冻结验证 |
| [`configs/sim_degrader_4zone.yaml`](./configs/sim_degrader_4zone.yaml) | 仿真 4 区 + 可选 Float/Single 切换 RTK 退化剧本配置 | 生效中 |
| [`configs/sim_degrader_recapture.yaml`](./configs/sim_degrader_recapture.yaml) | 隧道失锁后西出口注入 `1.5 m` 偏置的专项仿真 | 单测已通过 |
| [`configs/sim_quadruped.yaml`](./configs/sim_quadruped.yaml) | 四轮和足式 Gazebo 共用的算法栈配置 | 已验证 |
| [`results/phase2_dataset_benchmark.md`](./results/phase2_dataset_benchmark.md) / [`phase2_dataset_metrics.json`](./results/phase2_dataset_metrics.json) | Phase 2 双公开序列可复现评测报告与 SHA-256 溯源指标 | 已通过全部门禁 |
| [`results/phase3_sim_benchmark.md`](./results/phase3_sim_benchmark.md) / [`phase3_sim_metrics.json`](./results/phase3_sim_metrics.json) / [`phase3_champ_go2_metrics.json`](./results/phase3_champ_go2_metrics.json) | Phase 3 两载体评测报告、原始指标和复算命令 | 两个 JSON 均通过逐字节复算 |

---

## 6. 下一步行动

优先隔离 Stadtgarten 的 2 cm 离线回退，在同一路前端输入下对照回环候选和图更新。重捕获实验复用 `configs/sim_degrader_recapture.yaml`，以真 Fix 恢复时延和全局 RMSE 判断改动。四轮西北角转向有两次实跑及短程控制诊断，可据此复验闭环重复性。记录位于 `data/validation_audit/`。

按 D-13 收口后，若后续重启足式全闭环验证，先用现有 8° 场景验收 Go2 上下坡，再从原起点录制四区全程并复算。原步态、抬脚高度、机身俯仰和延长支撑时长四组短跑均停在坡口附近，诊断归档在 `data/champ_go2/ramp_diagnostics/`。公开复验的 manifest 与轨迹在 `data/validation_final/`。

### 真机录制检查表（Phase 4 暂缓）

Phase 4 从首款真机的离线回放开始。取得实际安装参数和驱动话题后，参考冻结配置的键结构编写单机 YAML，实机配置使用对应雷达的逐点时间和去畸变设置。

1. **必备录制话题（ROS 2 `ros2 bag record`）**：
   - 3D LiDAR 点云（`sensor_msgs/msg/PointCloud2`，≥ 10 Hz，保留点内时间字段 `time` / `offset_time` / `timestamp`）；
   - IMU（`sensor_msgs/msg/Imu`，100–200 Hz，用静止段核验加速度单位是 `g` 还是 `m/s²`）；
   - RTK（`sensor_msgs/msg/NavSatFix`，1–10 Hz，保存接收机原始解状态或厂商诊断话题，核验 `status.status` 映射、协方差类型与 ENU 方差）。
   - 同时保存 `/tf_static`，如机器人自带里程计则记录其话题和 TF 发布关系。使用 `ros2 bag info <bag>` 核对存储格式、话题类型、消息数与时长。
2. **外参实测与时间同步检查**：
   - 精确测量 `T_base_imu`、`T_imu_lidar`、`lever_arm_imu`（`imu_link -> RTK 天线相位中心` 精确至 1 cm）与 `T_imu_eval_base`；
   - 确认雷达/IMU/GNSS 统一对时（PTP/PPS/NTP），如存在固定时延填写 `extrinsics.time_offset_gnss`；
   - 真机起步静止 `2–3 s` 完成重力对齐初始化，随后在开阔天空低速直行 `≥ 3–5 m` 完成 4-DoF 全球自动初始化。
3. **首包回放验收**：核对 RTK 决策与 bag 消息守恒、初始化和恢复时间、`odom -> base_link` 连续性及 TF 单父节点；记录运行负载。若需要声明全局绝对误差，录制路线时提供独立测量的控制点或参考轨迹。
4. **可选增强项（按需与用户协商开启）**：
   - 若真机运控/规划需要 `100–200 Hz` `odom -> base_link`，再启用 IMU 前向预测发布；
   - 若真机配备双天线定向 RTK 且驱动输出航向角话题，可在 `rtk_slam_backend` 挂载单自由度航向因子实现静止冷启动。

---

## 7. 变更日志

- **2026-12-01 (16)**：按 D-14 落地回环门控与异步配准、关键帧点云按需解码、静止 IMU 启动选项、RTK 启动内点筛选和稠密轨迹插值，新增出口假 Fix 剧本及 SLAM TF 巡航。`ee43794` 34 项测试通过，冻结数据、Go2 回放与四轮实跑结果已归档，保留未达标项。

- **2026-12-01 (15)**：以终审修复后的同一后端重放两条公开序列，保持配置与输入 SHA-256 一致，归档了 `0.225 m` 和 `0.082 m` 的离线控制点 RMSE。复算两组 Phase 3 JSON 并核对所有消融的 RTK 时间戳。复现 Go2 坡口停滞，按 D-13 将足式上下坡及全闭环列为待补。瘦身包在 WSL2 Windows 挂载盘以 Windows 目录移动接口防并发覆盖，含回归共 30 个独立测试通过。

- **2026-12-01 (14)**：完成独立全分支审查的 1 项 Critical + 4 项 Important 修复与回归重验——（1）为 `GlobalInitializer` 增加 `min_sample_spacing_m = 0.10 m` 空间抽稀及 TDD 回归 `SlowWalkTenHzNoLivelock`，彻底消除慢速四足/高频 RTK 初始化活锁；（2）将 `/rtk_slam/map_cloud` 地图拼接移至独立 `MutuallyExclusive` 回调组 + 2 线程 `MultiThreadedExecutor`，仅在版本号或订阅数变更时于锁外变换并体素降采样发布，同时清理超过 50 个关键帧的陈旧 `waiting_kf_clouds_`；（3）统一 `publishGlobalOutputsLocked()` 以 `smoothed_T_map_odom_` 发布 TF、`/rtk_slam/odom_global` 与 `traj_online.txt`；（4）在 `eval_sim_benchmark.py` 新增真实真值相对跳变 `max_gt_rel_jump_m` 与 `closing(sqlite3.connect(...))`；（5）修复 `slim_and_inspect_bag.py` 在 WSL2 9p 下 `renameat2(RENAME_NOREPLACE)` 返回 `EINVAL` 的回退路径及零消息声明话题校验（新增单测验证）；（6）统一文档中精确唯一测试计数（**29/29 PASS**）与 `~/rtk_champ_ws` 固定上游 commit 溯源，并全量重跑 Phase 3 双载体验证（`wheeled_proxy` 离线 `0.0189 m` / 在线 `0.0684 m`、`champ_go2` 3.05 m 起步初始化后离线 `0.0159 m` / 在线 `0.1353 m` 且首次在线实测 `approach_float` 14 帧一致接入 / 77 帧噪声拦截对比 `fix_only`）。
- **2026-12-01 (13)**：完成 Codex 深度审查后的全量 P0/P1 修复与双阶段复核——修复 `PoseGraphManager::addKeyframe()` 扩容悬空引用（`MALLOC_PERTURB_=181` 回归锁定）、静止重复 Fix 先验移除条件（`rtk_span_m >= 0.5`）、`FAST_LIO_ROS2` 协方差轴映射、`RtkQualityGate` `covariance_type` 校验、纳秒级点云-里程计精确配对、`/rtk_slam/map_cloud` 定时发布、`rtk_decisions.csv` 逐条审计、非破坏性快照导出、多 `.db3` 瘦身与 SHA-256 下载校验，以及 12-DOF 足式 `champ_go2` + `quality_transitions` 集成；完成 Phase 2 双公开序列共享单前端复测（`construction_seq1` 离线 `0.249 m`、`stadtgarten_seq1` 官方 SHA-256 校验后冻结配置独立验证离线 `0.106 m` vs `naive_rtk` `2.747 m` / `lio` `1.267 m` / `RTK` `13.975 m`，36/36 全点覆盖）与 Phase 3 修复后双载体复评，归档 [phase2_dataset_benchmark.md](./results/phase2_dataset_benchmark.md) 与 [phase3_sim_benchmark.md](./results/phase3_sim_benchmark.md)。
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
