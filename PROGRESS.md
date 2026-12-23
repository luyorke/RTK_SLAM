# RTK-SLAM 项目进展与接手文档

> **新对话接手指南**：开始工作前请先阅读 [`PROJECT_RULES.md`](./PROJECT_RULES.md) 与本文件，严格从第 6 节「下一步行动」继续推进，不要违背已确认决策或重复已完成调研。

---

## 1. 项目概览

- **2026-12-23 文档复核**。公开仓库为单天线定位与建图基线，机载集成和平台回传另行维护。两段演示分别展示外场行走与平台航点跟踪。公开序列以 `ee43794` 的冻结复跑为准，旧报告保留历史数值。复跑 21 项 C++ 测试与 1 项 ROS 2 节点集成测试均通过。未重新进行实机验收。下述部署版本为当时的核验记录。

- **总目标**：面向四足机器狗真机部署，基于 **WSL2 Ubuntu 22.04 + ROS 2 Humble** 构建并验证一套高精度、高鲁棒的 **LiDAR + IMU + RTK** SLAM 方案，并通过公开数据集在线 ATE 与自录实测轨迹/点云建图横评，确定最适配项目的最终技术基线。
- **当前阶段**：**Phase 5（D1 与 K2 实机部署 + 四模型交叉审查全部整改落地、重启与实机出流核验完成；待室外开展双天线标定与原生 2D RTK 建图验收）**。
- **当前状态**：经明确授权已完成 D1 与 K2 实机部署、四模型联合部署审计整改与现网重启复核（零新建容器/镜像、零改同事基线分支、零接管 SDK/零运动）：
  - **Gitee 双新分支**：`origin/unified-robot-rtk @ d6a35ca`、`origin/unified-platform-rtk @ c65bd93`（同事基线分支 `refactor/unified-robot @ b464f53`、`refactor/unified-platform @ a222bf4` 截至 2026-12-22 零改动）。
  - **D1 实机（`100.64.0.14`）**：`/home/yqzt/robot-unified/source` 已同步至 `origin/unified-robot-rtk @ d6a35ca`；在既有容器 `robot-unified-d1-current` 内（CPU `4-7`、并发≤4）重新增量编译并原子替换 6 个整改 ARM64 包（全量 35 个 ELF `AArch64`/`ldd -r`/0 脏 RUNPATH、0 残留 staging 路径），更新 `run.sh` 与 `runtime/active-git.json`；重启 `robot-unified.service` 后经官方 `collect_receipts` 审计全部 **15/15 活跃配置回执角色（12/12 活跃节点，含新纳入的 `/unified_entry_d1/input/gnss_ingress`）`VERIFIED`**（0 `MISMATCH`），ARM64 `test_backend_node.py` **7/7 通过**；Mid-360 已恢复 `9.982 Hz` 出流，Domain 225 实时 `FAST-LIO2` `/unified_entry_d1/input/local_odometry`（`9.989 Hz`）与 `registered_cloud`（`9.91 Hz`）均正常稳定输出。
  - **K2 平台（`100.64.0.2:18189`）**：从 `origin/unified-platform-rtk @ c65bd93` 同步 6 个后端/前端文件与 2 个 RTK 测试文件，`index.html` 升级 `?v=rtk-stages-2`（完整保留同事 12-18 `handoff-20261218b` 与相机模板），清理临时文件 `/tmp/k2_state_check.txt`；重启 `robot-autonomy-unified-18189.service`（`active`）后 HTTPS 与全队 `/api/live/state` 正常，D1 已以新 `boot_id` 在线回传 `rtk_assist` 与 `rtk_slam`（`proto_errs=0`、`faults=0`、`mode=REMOTE`/`STOPPED`），其余 3 台 0-天线狗零泄漏。
- **最后更新**　2026-12-23（文档复核，部署记录截至 12 月 22 日）

---

## 2. 阶段路线图

| 阶段 | 名称 | 状态 | 核心交付物 |
| :--- | :--- | :---: | :--- |
| **Phase 0** | 文献/工程调研 & 需求对齐 | `已完成` | 规则文档、进度文档、调研报告、确认全部核心需求 |
| **Phase 1** | 详细技术方案设计 & 环境就绪 | `已完成` | 冻结方案 v1.1、实施计划、WSL2(E盘) + ROS 2 Humble + GTSAM 4.2 + Gazebo 11 冒烟通过 |
| **Phase 2** | 开源数据集基线与融合验证 | `原基准保留，审查回归有差项` | `ee43794` 冻结配置离线 `0.2227 m` / `0.1018 m`，全点匹配。Stadtgarten 旧基准 `0.0820 m`，两次审查跑离线均高于该值（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 3** | 四足 Gazebo 仿真与退化工况验证 | `标准工况有实证，新增压力项待解` | 四轮完成 SLAM TF 首趟闭环，终版复跑到 8/9。Go2 回放覆盖至坡口。出口 `1.5 m` 假 Fix 复现误接纳，足式上下坡与全闭环按 D-13 待补（[执行记录](./docs/04_critical_audit_and_optimization_roadmap.md)） |
| **Phase 4A** | 自录实测验证与工作区收束 | `已完成` | 完成 `run-20261201-110651.tar.zst` 自改方案 vs `RightTr/FAST-LIO-SAM` 对照与详版 Word 报告，工作区收束至真机移植核心集 |
| **Phase 4B** | 开源基线横评与项目最终选型 | `已完成` | 完成五方案公开集双序列与实测 676 m 环路满程横评，切换正交侧视图与显微切片定量实检错层/错位及真实多径抗干扰，锁定**自研改进 RTK-SLAM**为主基线；重写交付精简汇报版 Word 报告与指标 JSON，同步推送 GitHub (`82313e4`) |
| **Phase 5** | D1/K2 统一全链路 RTK-SLAM 接通、验证与真机部署 | `D1/K2 部署、四模型审计整改与实机出流核验完成；待室外标定与原生 2D 建图验收` | D1（`d6a35ca`，原容器原子部署，15/15 活跃回执 `VERIFIED` 含 `gnss_ingress`，35 ELF 0 脏 RUNPATH，ARM64 `test_backend_node` 7/7，实机 FAST-LIO2 `9.99 Hz` 出流）与 K2（`c65bd93`，保留 12-18 热更，D1 实时回传 `rtk_assist`/`rtk_slam` 0 错误）均已上线；待室外开展双天线标定与原生 2D RTK 建图验收 |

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
| D-20 | Phase 5 放弃在旧离线标定地图上继续打补丁，改为用 RTK-SLAM 原生建立新地图；全链路打通建图/重定位/持续定位/导航中的 RTK 作用，覆盖室内外切换与 0/1/2 天线，并在 K2 网页端直观可见 | 2026-12-21 |
| D-21 | Phase 5 坚持最小侵入原则（凡涉及同事代码/系统其他部分或重启先协商），使用 CodeBuddy（`deepseek-v4.1-flash` + `minimax-m4`）执行多模型子任务分发与交叉审查 | 2026-12-21 |
| D-22 | Phase 5 实施决策冻结：基于 Gitee 双 worktree（`c5e8963` / `a222bf4`）先本地接通两段式 RTK-SLAM 并保留 `fast_livo2_lio` 回退、暂不推送或改动 D1/K2；0/1/2 天线默认 `heading_calibrated=false`；地理参考严格 Tier-0 写入 `map.json`（仅 2D）；4A 仅在已验证 2D RTK 新图双源失锁时停车并取消当前导航；K2 隔离状态栏展示 WGS84 与全阶段 RTK 状态 | 2026-12-21 |
| D-23 | Phase 5 Step 2C 全部 10 项决策拍板并落地：共享连续跟踪参数逐字节还原 `c5e8963`（仅留 RTK 种子刷新）；`fast_lio` 保留精简首方包并隔离 `fast_livo2` 构建；D1 双天线默认 `heading_calibrated=false` 待室外标定；`rtk_fix3_node` 启用 `heading_cov_topic=auto`、`STATUS_GBAS_FIX(2)/SBAS_FIX(1)` 与无效高方差帧；保持主机收包时间并全链路透传 `rtk_time_offset_s`；保留 D-22 已拍板的 `agibot_d1_safety` 4A 双源失锁停车门禁，暂不改动解锁逻辑与 `kSuspect`；2D 重投影紧凑 16B 点 25M/40k 上限、45s 导出与高度带重过滤；支持 0 天线 `local_first`、后台恢复 RTK 先验与 K2 折叠 7 位 WGS84；开新分支 `unified-robot-rtk` / `unified-platform-rtk`；清理过时补丁/旧报告并将权威文档统一收敛到 `D:\RTK_SLAM\` | 2026-12-22 |

### 待决阻塞项
| 编号 | 事项 | 所需动作 |
| :--- | :--- | :--- |
| B-01 | Mid-360 雷达间歇性告警观察（已恢复） | 此前 `0x02180003` 异常在后续重启后已恢复，当前 `/d1/sensors/lidar/raw/points`（`9.982 Hz`）与 `/unified_entry_d1/input/local_odometry`（`10.01 Hz`）均正常出流；室外验收时如再现需排查供电/线束 |
| B-02 | S-RTK FIX3 室外差分固定解（已恢复，单天线就绪） | 室外已进入 `receiver_fix_type=5`（22 星、`status=2`、`σ_E=2.1 cm / σ_N=2.3 cm`、`rtk_accuracy_m=0.022 m`）；双天线 `heading_valid` 仍为 `false`（`heading_accuracy_deg=87.85°`），继续保持**单天线 RTK 模式**开展原生 2D 建图验收 |

---

## 5. 当前工作区文件清单

| 路径 | 用途 | 状态 |
| :--- | :--- | :--- |
| [`PROJECT_RULES.md`](./PROJECT_RULES.md) | 项目协作原则、工程标准、文件清理与接手规范 | 生效中 |
| [`PROGRESS.md`](./PROGRESS.md) | 实时项目进度、环境事实、决策账本与接手入口 | 生效中 |
| [`README.md`](./README.md) | 项目架构、移植部署与运行说明 | 生效中 |
| [`media/`](./media/) | 四足机器人外场跟拍与 2026-12-22 导航平台航点跟踪，含无声 MP4 和 GIF 预览 | 已更新 |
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
| [`results/phase2_dataset_benchmark.md`](./results/phase2_dataset_benchmark.md) / [`phase2_dataset_metrics.json`](./results/phase2_dataset_metrics.json) | Phase 2 早期双序列评测报告与 SHA-256 溯源指标 | 已归档 |
| [`results/RTK_SLAM_算法架构与实测建图汇报报告.docx`](./results/RTK_SLAM_算法架构与实测建图汇报报告.docx) | 前序自改方案 vs `FAST-LIO-SAM` 详版汇报报告 | 已归档 |
| [`results/RTK_SLAM_开源基线横评与选型汇报.docx`](./results/RTK_SLAM_开源基线横评与选型汇报.docx) | Phase 4B 终版 6 页 Word 选型报告（前置自研算法原理框图 + 正交侧视错层/错位显微实检 + 五方案同图多径对比） | 最新交付 |
| [`results/baseline_comparison_metrics.json`](./results/baseline_comparison_metrics.json) | Phase 4B 全部公开集与实测集开源基线横评原始指标汇总 JSON | 最新归档 |
| `run-20261201-110651.tar.zst`（原始数据未入库） | 实录杭州环线数据（Mid-360 + 200 Hz IMU + 10 Hz 单天线 S-RTK） | 实测对比输入 |

---

## 6. 下一步行动

**当前执行焦点（Phase 5 — D1 单天线 RTK 已进固定解 `2.2 cm` 且全链路核验就绪，准备在 K2 开展原生 2D RTK 建图验收，2026-12-22）**：
1. 在 K2 页面发起原生 **2D 建图**（单天线模式直线行进 ≥ 3 m 自动完成 4-DoF ENU 航向锚定，可覆盖室外→室内→室外切换并形成闭环），验收封包生成 `[RTK 基准图]` 标识与 `map.json` 地理参考持久化。
2. 在新建原生 2D RTK 地图上验收：RTK 局部先验重定位、持续定位与室内外切换退化兜底、自主导航执行，以及 K2 网页端折叠 RTK 全阶段状态栏实时可见性。
3. 室外验收通过后，视需要评估从 `unified-robot-rtk` / `unified-platform-rtk` 打包发布测试版 Release 或与同事对接基线合并策略。

---

### 历史阶段留档说明（Phase 2–4 参考）

- **Phase 4B 选型收口**：已完成全部 5 套开源基线对比与 6 页汇报 Word，工作区已推至 `origin/main`（`82313e4`）。
- **真机外设与录包检查要点**：D1 实机开发依托 `E:\Downloads\robot-autonomy-refactor-unified-robot` 统一代码仓与 D1 `/home/yqzt/robot-unified/runtime`；遵循其 `AGENTS.md`（不按机型分叉、隔离限核编译、ABI 校验、原子替换、未经授权不重启/不接管 SDK/不运动）。

---

## 7. 变更日志

- **2026-12-22 (28)**：完成四模型并行部署交叉审查（Codex #2、A1、A3、CodeBuddy `deepseek-v4.1-flash`）并全量落地已实锤缺陷整改与现网重验——（1）**机器人端（`origin/unified-robot-rtk @ d6a35ca`）**：为 `fast_lio` 增加 `input.max_pending_lidar_scans`（默认 2）与 IMU 队列上限 2000 防断流积压并修复 `time_sync_en` 单位 bug；为 `rtk_slam_backend` / `map_workflow_ros` 接通 `gnss_fix/heading_reliability` QoS 并在 `ERROR` 瞬时态保留同会话采集上下文支持 `finish` 重试；为 `localization_node` 修复 2D 采集启动 TF 竞态、跨图切换重置 `rtk_lever_arm_ok_` 并支持无图/建图期间被动跟踪实时经纬度与航向供 K2 显示；为 `online_mapper` 2D 重投影补齐批优化 `final_pose` 回写 `frozen_pose_`；在 `agibot_robot_bringup` 接通 `lio_voxel_size_m -> filter_size_map`、补齐 `/unified_entry_d1/input/gnss_ingress` 配置回执审计、清理 gateway/task_runtime 冗余参数，并在 `build_container_image.sh` / `Dockerfile.runtime` 补齐 `rtk_slam` 构建选项。在 D1 原容器 CPU `4–7` 重编 6 个受影响 ARM64 包、以 `-DCMAKE_SKIP_BUILD_RPATH=TRUE` 彻底清零 35 个 ELF 脏 RUNPATH 与全部 staging 文本路径、补全 `run.sh` 与精确重写 `runtime/active-git.json`（含 `verified_utc` 与 13 包 939 文件校验和）；重启 `robot-unified.service` 后 **15/15 活跃回执角色（含 `gnss_ingress`）`VERIFIED`**（0 `MISMATCH`），ARM64 `test_backend_node.py` **7/7 通过**，Mid-360 恢复 `9.982 Hz` 且实时 `FAST-LIO2` `local_odometry`（`9.989 Hz`）/`registered_cloud`（`9.91 Hz`）稳定出流；（2）**K2 平台端（`origin/unified-platform-rtk @ c65bd93`）**：修复查看已保存 3D 图或页面刷新后 3D 采集中 `#rtk-status` 误显示、修正 `rtkStatus()` `unconfigured` 优先序与 `waiting_fix`/重连窗口告警色调、对齐 `hasRtkReference()` 完整字段校验、移除死状态 `'STARTING'` 并升 `?v=rtk-stages-2`（保留同事 12-18 热更）、删除残留 `/tmp/k2_state_check.txt` 并同步测试文件；重启 `robot-autonomy-unified-18189.service` 后 D1 新 `boot_id` 在线回传正常、0 错误、3 台 0-天线狗零泄漏；（3）澄清 D-23 关于 `agibot_d1_safety` 4A 门禁的文字表述。

- **2026-12-22 (27)**：经负责人明确授权，完成 D1（`100.64.0.14`）与 K2（`100.64.0.2:18189`）实机部署、服务重启与端到端运行态核验——（1）**D1**：在既有容器 `robot-unified-d1-current` 内（零新建容器/镜像）将 `/home/yqzt/robot-unified/source` Git 同步至 `origin/unified-robot-rtk @ 4e7a64f`，在 CPU `4-7` 限核（并发≤4）增量编译 9 个受影响 ARM64 包，全量 `readelf -h`（AArch64）/`ldd -r`/Python 导入核验通过后原子替换 `/runtime/packages/*`；更新 `run.sh`、`local-estimator.yaml`（`backend: rtk_slam`，保留 `fast_livo2_lio` 回退）与 `device.json`（修正 `gnss` 为 `NavSatFix`、补齐 `gnss_heading` 且默认 `heading_calibrated=false`）；重启 `robot-unified.service` 后经官方 `collect_receipts` 审计全部 14 个活跃组件回执 `VERIFIED`（0 `MISMATCH`，含 `local_estimator`、`rtk_slam_backend`、`online_occupancy_mapper`、`localization`、`platform_gateway`、`source_ingress`），`rtk_fix3_node` → `gnss_ingress` 实时桥接 Domain 226→225，`/unified_entry_d1/estimation/rtk_slam/status` 1 Hz 正常，全程零 SDK 接管/零运动（`mode=REMOTE`, `safety_mode=STOPPED`）；（2）**K2**：由 `origin/unified-platform-rtk @ 4df6a87` 同步 6 个文件并增量合入 `index.html`（完整保留同事 12-18 `handoff-20261218b`），模板校验通过后重启 `robot-autonomy-unified-18189.service`，HTTPS 静态资源与 `/api/live/state` 全通过——D1 在线回传 `rtk_assist`（`antennas=2`）与 `rtk_slam`（8 键），`proto_errs=0`、`faults=0`，M20Pro/Go2/虚拟狗 0-天线零字段泄漏；（3）**硬件取证**：现场 Mid-360（`192.168.168.104`）处于 `cur_work_state=0x04 (ERROR)`、HMS `0x02180003`，未发点云/IMU UDP 包，已列为 B-01 待现场重启/检修雷达。

- **2026-12-22 (26)**：完成 Phase 5 Step 2C 全量修复、精简、WSL2 集成验证、四模型独立交叉审查（Codex #1、Codex #2、DeepSeek、Antigravity；0 P0，7 项 P1 全修并补齐回归测试）与双新分支本地提交——（1）还原共享连续跟踪参数至 `c5e8963` 并删 `tracking_recovery_policy.hpp`，修通 `localization_node` 跨地图切换锚点保留与 `fastlio_map_matcher_node` ACK 超时后 RTK 种子刷新；（2）升级 `rtk_fix3_node` 双天线 `PoseWithCovarianceStamped` 输出与 `Fix/Float` 映射，全链路透传 `rtk_time_offset_s`，精简 `fast_lio` 与 `SLAM_BACKEND` 构建脚本，保留 3D `spatial_loop_closure`；（3）补齐 `rtk_slam_backend` 0 天线 `local_first`、静态 KF0 点云回退、3D 采集后无托管恢复重置与双天线 8° 旋转补偿（7/7 节点测试 + 24/24 GTest 全通过）；（4）修复 `online_mapper` 2D 重投影 16B 紧凑存储、25M/40k 上限、45s 导出与地图高度带重过滤（3/3 GTest 全通过）；（5）修复 K2 平台 `age_s` 兼容、3D 采集隐藏、`mapping.js`/`editor.js` 无障碍与折叠状态保持（99+6 单测与页面模板校验全通过）；（6）清理全部确认废弃文件与临时目录，创建并推送独立新分支 `origin/unified-robot-rtk @ 4e7a64f`、`origin/unified-platform-rtk @ 4df6a87`（同事基线分支零改动）。

- **2026-12-21 (25)**：完成本地双 Gitee worktree（`E:\Downloads\unified-robot-rtk @ c5e8963`、`E:\Downloads\unified-platform-rtk @ a222bf4`）完整两段式 RTK-SLAM + K2 全链路接通与离线/活体闭环验证（未推送、未触碰 D1/K2）——移植 `fast_lio`（14/14 GTest）并打通 `estimation.py` / `gateway.py` / `robot.launch.py` 两段式装配及 `fast_livo2_lio` 完整回退；补齐 `rtk_slam_backend` 1 Hz 8 键 `publish.status_topic`（23/23 GTest + 4/4 节点测试）与 `rtk_fix3_node` Float 映射；完成 `localization_node` / `rtk_fallback_tracker` / `safety_node` / `navigation_inputs_ros` 4A 双源失锁安全门禁（12/12 GTest + 活体测试）；完成 `gateway` 与 K2 平台 `platform_protocol.py` 1:1 协议校验（99+4+3 用例全通过）及两段式实时 ROS 2 联调（33 帧 LIO + 17/18 RTK 锚定 `fit_rmse_m=0.00042 m`）；经 CodeBuddy `deepseek-v4.1-flash` 全量交叉审查（0 P0），修复全部 5 项 P1 与 9 项 P2/Nit 并全量复测通过，清理 `/tmp/unified-rtk-1221` 与全部缓存。

- **2026-12-21 (24)**：完成 CodeBuddy 双模型（`deepseek-v4.1-flash` 与 `minimax-m4`）四任务闭环审计与双向交叉审查，并核验 K2 `capture_archive.py` / `map_keepout.py` 确认 `map.json` 扩展字段随正式入库与地图编辑自动保留。交叉审查收敛出核心实锤项并成功拦截误改：（1）**建图新图地理参考**：确认 Tier 0 写入 `map.json`（不改 4 文件 zip，跨机/编辑持久化）为最优解；（2）**双天线与驱动**：实锤 `heading_calibrated=false` 仍误融合航向因子、倒车 ≥2.5 m 永久锁死航向、`urdf_yaw` 四处不一致、`rtk_fix3_node` 压掉 Float 且对 `NaN` 航向精度 fail-open、三处硬编码 `0.00122` 方差；（3）**重定位**：实锤单帧 Fix 无稳定性门控（改用 N 帧静止离散度+协方差环形缓冲，否决 LIO 位移门控与种子静默回退 RTK，否决 L1 ±π 误报）；（4）**持续定位与室内外切换**：否决静压 `0.75 m` 与 `status=="ok"` 门控，改用**脱离 LiDAR 锚点距离自适应 LIO 漂移预算 + 累计修正限幅**，否决 `now()` TF 时间戳（改由下一拍 `odom_callback` 统一单调发布），确认无需改 Nav2/Safety；（5）**建图与网页可视化**：确认需在 `rtk_slam_backend_node` 增加 1 Hz 实时状态发布并经 `platform_gateway_node` 透传至 K2。已向用户提交 4 项核心决策等待确认。

- **2026-12-21 (23)**：完成 D1（`100.64.0.14`）与 K2（`100.64.0.2:18189`）严格只读现网取证——实锤发现：（1）同事已于 12-18~12-21 引入 Git 同步约束（`9bd7413` 禁止 `scp` 覆盖）并于今日 16:00~19:16 基于 `origin/refactor/unified-robot @ ed06bde` 完成整栈重建与单容器整合（`container-consolidation-20261221`，释放磁盘至 45 GB 可用），同时将 `local-estimator.yaml` 切回 `fast_livo2_lio`，导致 12-15~17 全部 RTK-SLAM 二进制/Python 增量均被覆盖（仅未运行的旧 `fastlio_mapping`/`rtk_slam_backend_node` 残留在 `/runtime/packages/`）；（2）`rtk_fix3_node` 已整合进主容器（Domain 226，`/dev/rtk` 10 Hz，输出 fix/status/heading），URDF 仍含 `gnss_link`（`-0.270, 0.080, 0.057`），但 `device.json` 目前将 `gnss` 配为 `drdds/msg/NavSat`（且有同事正在 `vim device.json`），导致 Domain 225 无 `gnss_fix`；（3）同事 `ed06bde` 已自行恢复 `robot_task_runtime_node` 中的 `tracking_cloud_file`；（4）K2 现网（PID 3713081）仍保留 12-15 上线的 `rtk_assist`/`rtk_prior` 协议与 `editor.js` 显示逻辑，且验证 `map_archive.py` 强制 4 文件 zip 但 `saved-map.v2` `map.json` 支持扩展元数据字段。同步已收回 CodeBuddy `minimax-m4` 审计报告，等待 `deepseek-v4.1-flash` 完成后启动双模型交叉审查。

- **2026-12-21 (22)**：正式进入 **Phase 5（D1 实机全链路 RTK 审查、新图重建与 K2 网页可视化落地）**——更新 [`PROJECT_RULES.md`](./PROJECT_RULES.md)（写入第 5 节：全链路 RTK 生效、0/1/2 天线与室内外切换、新图原生建图不再修补旧图、K2 网页直观可视化、最小侵入与协商红线、CodeBuddy 双模型分工交叉审查规则）与本进度文档；完成前序 D1/K2 线程上下文梳理与 K2 线上 `editor.js?v=rtk-assist-1` 只读探查；发起 D1/K2 访问凭据请求并同步派发 CodeBuddy（`deepseek-v4.1-flash` + `minimax-m4`）本地统一仓全链路只读审计。

- **2026-12-06 (21)**：按用户要求在前置章节补充自研算法原理并优化全篇叙事——在 `results/RTK_SLAM_开源基线横评与选型汇报.docx` 中新增第 2 节「自研改进 RTK-SLAM 算法原理与核心设计」（独立占第 2 页），绘制高分辨率双坐标系紧耦合架构与四层抗多径融合原理框图（图 1），配套精炼的「四大工程痛点 → 开源短板 → 自研核心机理 → 实测收益」对照表（表 2），同步顺延更新全篇图表与章节编号；经 Microsoft Word 导出 PDF 逐页视觉审查确认 6 页均衡、零断表零孤行，并彻底清理临时生成缓存。

- **2026-12-06 (20)**：按用户要求全面升级点云诊断视角并大胆摒弃旧版重撰 Word 报告——在临时 WSL2 目录全量重跑全部 5 套方案满程 632 s 杭州 676 m 实测包，以同一组 3,158 帧 Mid-360 扫描在零事后 SE(3) 对齐下生成**全景正交侧视图（图 2）**、**4 m 纯路面侧视显微切片 + 墙体水平薄片（图 3）**及**五方案全程高程与 `t=580.4 s` 真实 `-38.6 cm` 多径同图对比（图 4）**。实检定量证实：5 套完跑方案均无双墙水平错位重影（外墙错位中位统一 `2.1 cm`，`<15 cm` 占比 `96.6%~97.9%`）及大尺度双层断裂；全景侧视暴露 `GLIM 1.2` 西坡整体翘起 `+0.65~0.85 m`（Z `52.3 cm`）；显微剖面溯源紧跟随 RTK 方案（自研 `7.2 cm` / FAST-LIO-SAM `6.1 cm`）往返路面微偏移对应输入 S-RTK 自身 10 分钟 `-6.1 cm` 垂直基线漂移（可通过调宽 `fix_sigma_z_min` 压至 `~2 cm`）；真实多径尖刺中仅自研改进实现 `0.0 cm` 零拉偏（4 套开源基线净拉偏 `-26.1~-34.9 cm`）。全新重写交付精简 5 页 Word 报告并通过 Microsoft Word PDF 逐页审查；同步更新 `baseline_comparison_metrics.json` 并彻底清理 WSL2 `~/rtk_sideview` 及全部临时渲染文件。

- **2026-12-06 (19)**：按用户反馈全面重构 Word 选型报告并清理全部中间文件——取消生硬的“一页速览”横幅/卡片与割裂的“第六节补丁”，改用干净自然的常规四节文档结构与经典三线表（居中标题、页码页脚、无多余分页与重复废话）；将 FAST-LIO-SAM 实测 45° 斜俯视点云无缝整合进全局（图 4）与起终点放大（图 5）五方案统一对比图，并新增真实多径对比小图（图 3）；经 Microsoft Word 导出 PDF 逐页确认共 5 页、零跨页断表与零溢出；同步删除 `scripts/*flsam*`、`scripts/__pycache__`、`configs/fast_lio_sam_real.yaml` 及 `results/fast_lio_sam_real/`（~34 MiB）等全部中间文件。

- **2026-12-04 (18)**：按用户要求补齐 FAST-LIO-SAM 点云报告缺项。固定 `RightTr/FAST-LIO-SAM@bfe9453c55e90b791d00ed2e5edae062b3976aa8`，同一实测包全程重跑，输出 6,311 帧里程计（631.699 s）、625 个优化关键帧、1,981,686 个原生地图点及 596,770 个 0.20 m 体素代表点。新增同视角全局/局部点云和 XY/Z 轨迹补充页；本次离线稠密轨迹一致度 3D 0.1334 m / XY 0.1068 m / Z 0.0798 m（+0.160 s、杆臂修正），与历史指标分开归档。报告明确辅助航向、融合输入 RTK 一致度及论文引用边界。Word 导出核查为六页，原生导出 ZIP 和数据 SHA-256 校验通过，临时编译/解包目录已清理。

- **2026-12-03 (17)**：完成 Phase 4B 开源基线横评与选型定案——在 WSL2 ROS 2 Humble（纯 CPU）完整编译/部署并实跑 `MOLA 3.6`、`GLIM 1.2 (CPU) + glim_ext`、`LIO-SAM (ROS 2 Mid-360 ±2 曲率适配)`，覆盖官方 `rtk-slam-dataset` 双核心序列（`construction_seq1`、`stadtgarten_seq1`，官方 `eval.py` Online ATE）与杭州 676 m 实测环路（含统一 45° 斜俯视 3D 点云地图与局部闭环放大对比）。实测验证自研改进 RTK-SLAM 在公开集在线 ATE（`0.215 / 0.249 m` vs MOLA `0.536 / 3.312 m`、GLIM CPU `0.695 / 37.070 m`、LIO-SAM 双序列发散）、实测建图精度（`6.2 cm` 抗真实多径零拉偏）与纯 CPU 资源占用（`<0.3 GiB` vs MOLA `3.2–3.8 GiB` / GLIM `4.1 GiB`）全面胜出，正式锁定为主基线（D-19）；交付精简汇报版 [`results/RTK_SLAM_开源基线横评与选型汇报.docx`](./results/RTK_SLAM_开源基线横评与选型汇报.docx) 与 [`results/baseline_comparison_metrics.json`](./results/baseline_comparison_metrics.json)，并彻底清理 WSL2 临时评测目录 `~/rtk_bench`。

- **2026-12-01 (16)**：按 D-14 落地回环门控与异步配准、关键帧点云按需解码、静止 IMU 启动选项、RTK 启动内点筛选和稠密轨迹插值，新增出口假 Fix 剧本及 SLAM TF 巡航。`ee43794` 34 项测试通过，冻结数据、Go2 回放与四轮实跑结果已归档，保留未达标项。

- **2026-12-01 (15)**：以终审修复后的同一后端重放两条公开序列，保持配置与输入 SHA-256 一致，归档了 `0.225 m` 和 `0.082 m` 的离线控制点 RMSE。复算两组 Phase 3 JSON 并核对所有消融的 RTK 时间戳。复现 Go2 坡口停滞，按 D-13 将足式上下坡及全闭环列为待补。瘦身包在 WSL2 Windows 挂载盘以 Windows 目录移动接口防并发覆盖，含回归共 30 个独立测试通过。

- **2026-12-01 (14)**：完成独立全分支审查的 1 项 Critical + 4 项 Important 修复与回归重验——（1）为 `GlobalInitializer` 增加 `min_sample_spacing_m = 0.10 m` 空间抽稀及 TDD 回归 `SlowWalkTenHzNoLivelock`，彻底消除慢速四足/高频 RTK 初始化活锁；（2）将 `/rtk_slam/map_cloud` 地图拼接移至独立 `MutuallyExclusive` 回调组 + 2 线程 `MultiThreadedExecutor`，仅在版本号或订阅数变更时于锁外变换并体素降采样发布，同时清理超过 50 个关键帧的陈旧 `waiting_kf_clouds_`；（3）统一 `publishGlobalOutputsLocked()` 以 `smoothed_T_map_odom_` 发布 TF、`/rtk_slam/odom_global` 与 `traj_online.txt`；（4）在 `eval_sim_benchmark.py` 新增真实真值相对跳变 `max_gt_rel_jump_m` 与 `closing(sqlite3.connect(...))`；（5）修复 `slim_and_inspect_bag.py` 在 WSL2 9p 下 `renameat2(RENAME_NOREPLACE)` 返回 `EINVAL` 的回退路径及零消息声明话题校验（新增单测验证）；（6）统一文档中精确唯一测试计数（**29/29 PASS**）与 `~/rtk_champ_ws` 固定上游 commit 溯源，并全量重跑 Phase 3 双载体验证（`wheeled_proxy` 离线 `0.0189 m` / 在线 `0.0684 m`、`champ_go2` 3.05 m 起步初始化后离线 `0.0159 m` / 在线 `0.1353 m` 且首次在线实测 `approach_float` 14 帧一致接入 / 77 帧噪声拦截对比 `fix_only`）。
- **2026-12-01 (13)**：完成 Codex 深度审查后的全量 P0/P1 修复与双阶段复核——修复 `PoseGraphManager::addKeyframe()` 扩容悬空引用（`MALLOC_PERTURB_=181` 回归锁定）、静止重复 Fix 先验移除条件（`rtk_span_m >= 0.5`）、`FAST_LIO_ROS2` 协方差轴映射、`RtkQualityGate` `covariance_type` 校验、纳秒级点云-里程计精确配对、`/rtk_slam/map_cloud` 定时发布、`rtk_decisions.csv` 逐条审计、非破坏性快照导出、多 `.db3` 瘦身与 SHA-256 下载校验，以及 12-DOF 足式 `champ_go2` + `quality_transitions` 集成；完成 Phase 2 双公开序列共享单前端复测（`construction_seq1` 离线 `0.249 m`、`stadtgarten_seq1` 官方 SHA-256 校验后冻结配置独立验证离线 `0.106 m` vs `naive_rtk` `2.747 m` / `lio` `1.267 m` / `RTK` `13.975 m`，36/36 全点覆盖）与 Phase 3 修复后双载体复评，归档 [phase2_dataset_benchmark.md](./results/phase2_dataset_benchmark.md) 与 [phase3_sim_benchmark.md](https://github.com/luyorke/RTK_SLAM/blob/3a962ea0e6cc2504945db900694e77c916c2858a/results/phase3_sim_benchmark.md)。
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
