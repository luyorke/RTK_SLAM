# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案；严格按「开源数据集验证 → 四足仿真环境跑通与退化验证 → 自录实机数据验证 → 真机部署」主线推进。
- **当前阶段**：`Phase 1B — Task 2：WSL2 内安装 ROS 2 Humble + GTSAM 4.2 + Gazebo 11`
- **当前状态**：`Task 1 已完成（Ubuntu 22.04.5 WSL2 已部署至 E:\WSL\Ubuntu-22.04\ext4.vhdx，9.7 GB RAM / 4 GB Swap）；正在执行 Task 2 安装 ROS 2 Humble 依赖`
- **最后更新**：2026-11-30

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `进行中` | 详细设计文档（`docs/02_technical_design.md`）、WSL2 Ubuntu 22.04 + ROS 2 Humble + GTSAM 环境搭通 |
| **Phase 2** | 开源数据集基线与融合验证 | `待开始` | 在 `rtk-slam-dataset`（`.db3`）上跑通纯 LIO vs 纯 RTK vs RTK-SLAM，产出无 SE(3) 对齐绝对精度报告 |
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
| [`docs/03_implementation_plan.md`](./docs/03_implementation_plan.md) | Phase 1B–Phase 3 完整分步实施计划（Task 1–Task 9） | 待确认启动 |

---

## 6. 下一步行动（Next Action）

1. 等待用户审阅 `docs/03_implementation_plan.md`、选择执行方式，并在 Windows 管理员 PowerShell 中安装 WSL2 Ubuntu 22.04 至 `E:\WSL\Ubuntu-22.04`。
2. WSL2 就绪后立即执行 Task 1 收尾与 Task 2（ROS 2 Humble + CycloneDDS + GTSAM 4.2 + GeographicLib + Gazebo Classic 11 安装与冒烟验证），随后按计划顺序推进 Phase 2（开源数据集验证）与 Phase 3（四足 Gazebo 仿真验证）。

---

## 7. 变更日志

- **2026-11-30 (5)**：用户批准设计方案 v1.1 及 E 盘落盘/先单天线 10 Hz 跑通决策（`D-10 ~ D-12`）；确认本机 Windows 11 Build 26200 硬件虚拟化已开启（`VirtualizationFirmwareEnabled=True`）且需管理员权限安装 WSL2；编写完整实施计划 `docs/03_implementation_plan.md`（Task 1–Task 9），更新进度文档。

- **2026-11-30 (4)**：独立 SLAM 工程审查发现 6 项高危数学/ROS 2/Gazebo/数据集契约隐患（`Cauchy` 重捕获卡死、`FAST-LIO2` 斜坡重力未对齐、Gazebo 瞬时扫描去畸变失真、持续 NLOS 绕过重捕获、1 Hz 插值缺陷、TF2 双父节点及 `rtk-slam-eval` 契约），已全部修正升级为 `docs/02_technical_design.md` v1.1，并核查全盘空间，提交终审。
- **2026-11-30 (3)**：Phase 0 收尾完成（记入 `D-06 ~ D-09`）；起草完整 Phase 1 技术实施方案 `docs/02_technical_design.md`，更新进度与文件清单，待评审。

- **2026-11-30 (2)**：记录用户确认的运行环境（WSL2 Ubuntu 22.04 + ROS 2 Humble）、载体（四足狗）、主传感器（LiDAR + IMU + RTK）及四阶段落地主线；补充 `rtk-slam-dataset` ROS 2 话题与四足 Gazebo/ROS 2 工具链核查结果；聚焦收尾 3 个技术确认项。
- **2026-11-30 (1)**：初始化工作区，完成本机环境摸底与 RTK-SLAM 论文/工程/数据集调研；创建 `PROJECT_RULES.md`、`PROGRESS.md`、`docs/01_literature_and_engineering_survey.md`；提出关键选型问题等待用户协商。
