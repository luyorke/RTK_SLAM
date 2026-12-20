# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案，并通过公开数据集在线 ATE 与自录实测轨迹/点云建图横评，确定最适配项目的最终技术基线。
- **当前阶段**：**Phase 4B — 开源基线横评、点云侧视错层/错位实检与主基线选型（已完成）**。已整合全部 5 套方案（自研改进 RTK-SLAM、FAST-LIO-SAM、MOLA 3.6、GLIM 1.2 CPU、LIO-SAM Mid-360）在公开数据集 `rtk-slam-dataset` 双核心序列与杭州 676 m 实测环路的统一横评，彻底摒弃旧版 45° 斜俯视图与旧报告框架，全面切换至**全景正交侧视图 + 4 m 纯路面侧视显微剖面 + 墙体水平薄片 + 五方案同图真实多径抗干扰对比**，重新撰写交付精简 5 页 Word 选型报告，并清理全部临时重跑目录与中间缓存。
- **当前状态**：最新优化的 6 页 Word 报告 [`results/RTK_SLAM_开源基线横评与选型汇报.docx`](./results/RTK_SLAM_开源基线横评与选型汇报.docx) 已前置补充「第 2 节 自研改进 RTK-SLAM 算法原理与核心设计」（含原创架构融合原理框图与四大痛点-机理-收益对照表），并通过 Microsoft Word 导出 PDF 逐页核查排版（6 页均衡、零断表、零溢出、零孤行）；工作区与 WSL2 临时缓存均已彻底清理。
- **最后更新**：2026-12-06

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `已完成` | 冻结方案 v1.1、实施计划、WSL2(E盘) + ROS 2 Humble + GTSAM 4.2 + Gazebo 11 冒烟通过 |
| **Phase 2** | 开源数据集基线与融合验证 | `原基准保留，审查回归有差项` | `ee43794` 冻结配置离线 `0.2227 m` / `0.1018 m`，全点匹配。Stadtgarten 旧基准 `0.0820 m`，两次审查跑离线均高于该值（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 3** | 四足 Gazebo 仿真与退化工况验证 | `标准工况有实证，新增压力项待解` | 四轮完成 SLAM TF 首趟闭环，终版复跑到 8/9。Go2 回放覆盖至坡口。出口 `1.5 m` 假 Fix 复现误接纳，足式上下坡与全闭环按 D-13 待补（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 4A** | 自录实测验证与工作区收束 | `已完成` | 完成 `run-20261201-110651.tar.zst` 自改方案 vs `RightTr/FAST-LIO-SAM` 对照与详版 Word 报告，工作区收束至真机移植核心集 |
| **Phase 4B** | 开源基线横评与项目最终选型 | `已完成` | 完成五方案公开集双序列与实测 676 m 环路满程横评，切换正交侧视图与显微切片定量实检错层/错位及真实多径抗干扰，锁定**自研改进 RTK-SLAM**为主基线；重写交付精简 5 页汇报版 Word 报告与指标 JSON，清理全部临时缓存 |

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
| D-15 | 开源基线横评新增 3 套不同路线方案：**`GLIM (CPU) + glim_ext(GNSS)`**、**`MOLA`（`mola_lidar_odometry` + `mola_state_estimation_smoother`）**、**`LIO-SAM`（ROS 2 Mid-360 版）**，连同自改方案与 `FAST-LIO-SAM` 共同服务最终基线选型 | 2026-12-02 |
| D-16 | `rtk-slam-dataset` 评测采用 **方案 A**（`construction_seq1` + `stadtgarten_seq1`，官方 `eval.py` **无 SE(3) 对齐在线 ATE** 为核心指标）；`FAST-LIO-SAM` 在公开数据集上直接引用论文官方发布值 | 2026-12-02 |
| D-17 | 自录实测包 `run-20261201-110651.tar.zst` 点云视觉对比升级为**全景正交侧视图 + 4 m 纯路面显微侧视切片 + 墙体水平薄片**（前后半程蓝橙双色叠加、零事后 SE(3) 对齐），直观定量检视地面 Z 轴错层与墙体 XY 错位 | 2026-12-06 |
| D-18 | 最终交付物为**精简工作汇报型 Word 报告（`.docx`）**，聚焦核心指标、直观图表与基线选型结论，避免长篇堆砌；评测完成后清理 WSL2 临时大文件与下载包 | 2026-12-02 |
| D-19 | 综合公开集在线 ATE（`0.215 / 0.249 m` 唯一单天线双序列 `<0.25 m`）、实测 676 m 环路 3D 一致度（`6.2 cm`，抗多径零拉偏）与纯 CPU 算力（`<0.3 GiB`，`>2×` 实时），**锁定自研改进 RTK-SLAM 为项目主基线**进入真机移植阶段 | 2026-12-03 |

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
| [`README.md`](./README.md) | 项目架构、移植部署与运行说明 | 生效中 |
| [`docs/01_literature_and_engineering_survey.md`](./docs/01_literature_and_engineering_survey.md) | RTK-SLAM 论文、成熟工程框架、数据集与仿真方案调研 | 已完成 |
| [`docs/02_technical_design.md`](./docs/02_technical_design.md) | Phase 1 详细技术实施方案 v1.1 | 已批准冻结 |
| [`docs/03_implementation_plan.md`](./docs/03_implementation_plan.md) | Phase 1B–Phase 3 完整分步实施计划 | 已完成 |
| [`docs/04_critical_audit_and_optimization_roadmap.md`](./docs/04_critical_audit_and_optimization_roadmap.md) | 基线审查、证据、改进工作包与执行记录 | 已归档 |
| [`scripts/setup_wsl_ros2.sh`](./scripts/setup_wsl_ros2.sh) | WSL2 Ubuntu 22.04 ROS 2 Humble + GTSAM 一键配置脚本 | 已验证 |
| [`scripts/slim_and_inspect_bag.py`](./scripts/slim_and_inspect_bag.py) | 多分包 ROS 2 `.db3` 瘦身、完整性核验与传感器探查脚本 | 已验证 |
| [`.gitignore`](./.gitignore) / [`.gitattributes`](./.gitattributes) | 仓库卫生规则与 LF 换行保障 | 生效中 |
| [`ros2_ws/src/FAST_LIO_ROS2/`](./ros2_ws/src/FAST_LIO_ROS2/) | 定制 FAST-LIO2 前端（含静止 IMU 初始化与 REP-105 TF） | 真机移植核心 |
| [`ros2_ws/src/rtk_slam_backend/`](./ros2_ws/src/rtk_slam_backend/) | 自研 GTSAM 状态感知鲁棒 RTK 后端 | 真机移植核心 |
| [`configs/rtk_slam_dataset.yaml`](./configs/rtk_slam_dataset.yaml) | `rtk-slam-dataset` 冻结配置文件 | 已冻结验证 |
| [`configs/sim_quadruped.yaml`](./configs/sim_quadruped.yaml) | 四足通用仿真/算法栈配置模板 | 已验证 |
| [`results/phase2_dataset_benchmark.md`](./results/phase2_dataset_benchmark.md) / [`phase2_dataset_metrics.json`](./results/phase2_dataset_metrics.json) | Phase 2 双公开序列可复现评测报告与 SHA-256 溯源指标 | 已归档 |
| [`results/RTK_SLAM_算法架构与实测建图汇报报告.docx`](./results/RTK_SLAM_算法架构与实测建图汇报报告.docx) | 前序自改方案 vs `FAST-LIO-SAM` 详版汇报报告 | 已归档 |
| [`results/RTK_SLAM_开源基线横评与选型汇报.docx`](./results/RTK_SLAM_开源基线横评与选型汇报.docx) | Phase 4B 终版 6 页 Word 选型报告（前置自研算法原理框图 + 正交侧视错层/错位显微实检 + 五方案同图多径对比） | 最新交付 |
| [`results/baseline_comparison_metrics.json`](./results/baseline_comparison_metrics.json) | Phase 4B 全部公开集与实测集开源基线横评原始指标汇总 JSON | 最新归档 |
| [`run-20261201-110651.tar.zst`](./run-20261201-110651.tar.zst) | 实录杭州环线数据（Mid-360 + 200 Hz IMU + 10 Hz 单天线 S-RTK） | 实测对比输入 |

---

## 6. 下一步行动

**当前阶段已完成（2026-12-06）**：Phase 4B 开源基线横评、五方案正交侧视点云错层/错位实检与全新重写 5 页 Word 选型报告已交付，所有 WSL2 临时重跑目录与中间缓存均已清理。后续可直接按报告表 4 落地（优先调宽 `fix_sigma_z_min` 压紧局部路面至 ~2 cm、固化真机外参 YAML 与实机录包联调），或按需处理下方 Phase 2/3 遗留项。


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

- **2026-12-06 (21)**：按用户要求在前置章节补充自研算法原理并优化全篇叙事——在 `results/RTK_SLAM_开源基线横评与选型汇报.docx` 中新增第 2 节「自研改进 RTK-SLAM 算法原理与核心设计」（独立占第 2 页），绘制高分辨率双坐标系紧耦合架构与四层抗多径融合原理框图（图 1），配套精炼的「四大工程痛点 → 开源短板 → 自研核心机理 → 实测收益」对照表（表 2），同步顺延更新全篇图表与章节编号；经 Microsoft Word 导出 PDF 逐页视觉审查确认 6 页均衡、零断表零孤行，并彻底清理临时生成缓存。

- **2026-12-06 (20)**：按用户要求全面升级点云诊断视角并大胆摒弃旧版重撰 Word 报告——在临时 WSL2 目录全量重跑全部 5 套方案满程 632 s 杭州 676 m 实测包，以同一组 3,158 帧 Mid-360 扫描在零事后 SE(3) 对齐下生成**全景正交侧视图（图 2）**、**4 m 纯路面侧视显微切片 + 墙体水平薄片（图 3）**及**五方案全程高程与 `t=580.4 s` 真实 `-38.6 cm` 多径同图对比（图 4）**。实检定量证实：5 套完跑方案均无双墙水平错位重影（外墙错位中位统一 `2.1 cm`，`<15 cm` 占比 `96.6%~97.9%`）及大尺度双层断裂；全景侧视暴露 `GLIM 1.2` 西坡整体翘起 `+0.65~0.85 m`（Z `52.3 cm`）；显微剖面溯源紧跟随 RTK 方案（自研 `7.2 cm` / FAST-LIO-SAM `6.1 cm`）往返路面微偏移对应输入 S-RTK 自身 10 分钟 `-6.1 cm` 垂直基线漂移（可通过调宽 `fix_sigma_z_min` 压至 `~2 cm`）；真实多径尖刺中仅自研改进实现 `0.0 cm` 零拉偏（4 套开源基线净拉偏 `-26.1~-34.9 cm`）。全新重写交付精简 5 页 Word 报告并通过 Microsoft Word PDF 逐页审查；同步更新 `baseline_comparison_metrics.json` 并彻底清理 WSL2 `~/rtk_sideview` 及全部临时渲染文件。

- **2026-12-06 (19)**：按用户反馈全面重构 Word 选型报告并清理全部中间文件——取消生硬的“一页速览”横幅/卡片与割裂的“第六节补丁”，改用干净自然的常规四节文档结构与经典三线表（居中标题、页码页脚、无多余分页与重复废话）；将 FAST-LIO-SAM 实测 45° 斜俯视点云无缝整合进全局（图 4）与起终点放大（图 5）五方案统一对比图，并新增真实多径对比小图（图 3）；经 Microsoft Word 导出 PDF 逐页确认共 5 页、零跨页断表与零溢出；同步删除 `scripts/*flsam*`、`scripts/__pycache__`、`configs/fast_lio_sam_real.yaml` 及 `results/fast_lio_sam_real/`（~34 MiB）等全部中间文件。

- **2026-12-04 (18)**：按用户要求补齐 FAST-LIO-SAM 点云报告缺项。固定 `RightTr/FAST-LIO-SAM@bfe9453c55e90b791d00ed2e5edae062b3976aa8`，同一实测包全程重跑，输出 6,311 帧里程计（631.699 s）、625 个优化关键帧、1,981,686 个原生地图点及 596,770 个 0.20 m 体素代表点。新增同视角全局/局部点云和 XY/Z 轨迹补充页；本次离线稠密轨迹一致度 3D 0.1334 m / XY 0.1068 m / Z 0.0798 m（+0.160 s、杆臂修正），与历史指标分开归档。报告明确辅助航向、融合输入 RTK 一致度及论文引用边界。Word 导出核查为六页，原生导出 ZIP 和数据 SHA-256 校验通过，临时编译/解包目录已清理。

- **2026-12-03 (17)**：完成 Phase 4B 开源基线横评与选型定案——在 WSL2 ROS 2 Humble（纯 CPU）完整编译/部署并实跑 `MOLA 3.6`、`GLIM 1.2 (CPU) + glim_ext`、`LIO-SAM (ROS 2 Mid-360 ±2 曲率适配)`，覆盖官方 `rtk-slam-dataset` 双核心序列（`construction_seq1`、`stadtgarten_seq1`，官方 `eval.py` Online ATE）与杭州 676 m 实测环路（含统一 45° 斜俯视 3D 点云地图与局部闭环放大对比）。实测验证自研改进 RTK-SLAM 在公开集在线 ATE（`0.215 / 0.249 m` vs MOLA `0.536 / 3.312 m`、GLIM CPU `0.695 / 37.070 m`、LIO-SAM 双序列发散）、实测建图精度（`6.2 cm` 抗真实多径零拉偏）与纯 CPU 资源占用（`<0.3 GiB` vs MOLA `3.2–3.8 GiB` / GLIM `4.1 GiB`）全面胜出，正式锁定为主基线（D-19）；交付精简汇报版 [`results/RTK_SLAM_开源基线横评与选型汇报.docx`](./results/RTK_SLAM_开源基线横评与选型汇报.docx) 与 [`results/baseline_comparison_metrics.json`](./results/baseline_comparison_metrics.json)，并彻底清理 WSL2 临时评测目录 `~/rtk_bench`。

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
