# RTK-SLAM 论文、工程应用、数据集与仿真方案调研

> 调研日期：2026-11-30  
> 目的：为本项目技术选型提供严谨依据，覆盖学术前沿、成熟开源工程、公开基准数据集及仿真平台约束。

---

## 1. 学术论文脉络（按融合层级分类）

RTK/GNSS 与 SLAM 融合的核心价值在于互补：**SLAM（LiDAR/视觉+IMU）**提供高频、局部平滑的 6-DoF 位姿估计但存在累积漂移；**RTK-GNSS** 提供厘米级无漂移全局绝对位置（Fix 状态下 1~2 cm），但在遮挡、树荫、城市峡谷、下穿通道和室内易退化为 Float/Single 甚至失锁，且易受多径与 NLOS 粗差污染。

### 1.1 解算级融合（松耦合 / 因子图位姿锚定）

将 RTK 接收机输出的绝对坐标（LLA → ECEF/UTM/局部 ENU）连同解状态（Fix/Float/Single）与协方差作为先验因子或观测更新融入 SLAM 后端。

| 代表工作 | 发表/出处 | 传感器模态 | 优化后端 | 核心特点 |
| :--- | :--- | :--- | :--- | :--- |
| **LIO-SAM** | IROS 2020 | 3D LiDAR、IMU、可选 GPS | GTSAM | 位姿图 GPS 位置因子和回环。[作者实现](https://github.com/TixiaoShan/LIO-SAM) |
| **FAST-LIO-SAM（数据集论文实现）** | ISPRS 2026 | 3D LiDAR、IMU、RTK 定位解 | FAST-LIO2 前端与位姿图 | 作者报告在线和离线两种轨迹。名称相近的 FAST_LIO_SLAM 使用 Scan Context 做回环。[数据集论文和方法表](https://rtk-slam-dataset.github.io/) / [FAST_LIO_SLAM](https://github.com/gisbi-kim/FAST_LIO_SLAM) |
| **VINS-Fusion** | HKUST | Camera、IMU、GPS | Ceres 与全局位姿图 | 作者提供独立 GPS 全局融合示例。[作者实现](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) |
| **IC-GVINS** | IEEE RA-L 2022 | Camera、IMU、GNSS 定位解 | Ceres 因子图 | INS 辅助特征跟踪和初始化。此处的“解算级”指 GNSS 输入，图中视觉与惯导仍紧密耦合。[作者实现与配置](https://github.com/i2Nav-WHU/IC-GVINS) |

FAST-LIO2 的原始方法使用 LiDAR 与 IMU。FAST-LIVO2 增加相机，LVI-SAM 联合视觉惯性与激光惯性子系统。这些前端用于本项目时，需要另行接入 RTK 接口。[FAST-LIO2 论文](https://arxiv.org/abs/2107.06829) / [FAST-LIVO2 作者实现](https://github.com/hku-mars/FAST-LIVO2) / [LVI-SAM 作者实现](https://github.com/TixiaoShan/LVI-SAM)

### 1.2 原始 GNSS 观测级融合

伪距、多普勒和载波相位约束取决于接收机输出和基站数据。

| 方法 | 原始 GNSS 输入与作用 | 一手来源 |
| :--- | :--- | :--- |
| GVINS | 伪距、多普勒与相机、IMU 联合优化 | [作者实现](https://github.com/HKUST-Aerial-Robotics/GVINS) |
| GraphGNSSLib | 独立 GNSS/RTK 解算。双差伪距与载波相位、多普勒生成浮点解，逐历元调用 LAMBDA 固定模糊度 | [作者实现与 ICRA 2021 论文](https://github.com/weisongwen/GraphGNSSLib) |
| GICI-LIB | 提供 GNSS/INS/相机组合的定位解级与原始观测级算法，包括 RTK 和 PPP | [作者实现及 RA-L 2023 论文](https://github.com/chichengcn/gici-open) |
| GLIO | GNSS 伪距、多普勒与 LiDAR、IMU 两阶段因子图优化，RTKLIB 负责读入 RINEX | [作者实现及论文](https://github.com/PolyU-TASLAB/GLIO_RT) |

### 1.3 RTK-SLAM 核心技术难点清单（设计阶段必须正面处理）

1. **局部系与全球系初始化（尤其单天线航向不可观）**：单天线 RTK 仅提供 3D 位置，静止时无法直接观测偏航角（Yaw），需依赖运动轨迹对齐（Umeyama / 滑动窗口初始化）、磁力计或双天线 RTK 定向。
2. **外参杆臂（Lever-arm）与时间同步**：天线相位中心与 IMU 中心存在偏移 $p_{\text{ant}}^{\text{imu}}$，旋转时会产生额外线位移；高频 IMU（200Hz）与 RTK（1–10Hz）需处理时间戳偏移或插值对齐。
3. **RTK 退化与粗差抑制**：必须根据 Fix/Float/Single 标志位、卫星数/HDOP、以及残差卡方检验（Chi-square test）或鲁棒核函数（Huber / Cauchy / Switchable Constraints）动态调整协方差或剔除多径跳变，避免一颗坏点把整个地图“拉扯变形”。
4. **失锁重捕获与高程（Z 轴）漂移**：长时间穿隧道/进室内后重获 Fix 解，因子图批量校正可能导致局部轨迹跳变（需区分在线控制位姿与全局建图位姿）；同时需抑制室外开阔场景下 LiDAR 常见的垂直方向漂移。

---

## 2. 成熟工程开源方案对比

| 方案 | 典型生态 | 融合方式 | 优势 | 局限 | 工程成熟度 |
| :--- | :--- | :--- | :--- | :--- | :---: |
| **LIO-SAM** | ROS1 / ROS2 + GTSAM | 松耦合 GPS 因子 | 代码结构清晰、文档与社区案例极多、易魔改 RTK 鲁棒核 | 原版针对机械旋转雷达（需适配固态雷达点云格式） | ★★★★★ |
| **FAST-LIO2 + GTSAM 后端**（本项目自研 RTK 后端） | ROS1 / ROS2 + GTSAM | 松耦合 RTK 因子 + 回环 | 前端对 Livox MID-360 等固态雷达极友好、算力消耗低、抗退化强 | 官方主仓无后端，需选定稳定的社区后端或自研精简 GTSAM 后端 | ★★★★★ |
| **GLIM + glim_ext** | ROS2 + CUDA/CPU | 因子图 + GNSS/RTK 扩展 | 现代化模块化设计，支持地理配准与 GPU 加速 | 依赖较重，GPU 加速需 NVIDIA 显卡（CPU 模式可用但慢） | ★★★★☆ |
| **hdl_graph_slam** | ROS1 / ROS2 + g2o | 图优化 + GPS/地面约束 | 开箱即支持 GPS 因子与平面约束 | 前端配准精度与实时性不如 FAST-LIO2 | ★★★★☆ |
| **VINS-Fusion** | ROS1 / ROS2 + Ceres | 视觉惯性 + 全局 GPS 图优化 | 无需 LiDAR、成本低、经典成熟 | 弱纹理/光照剧变易退化，绝对精度通常弱于 LiDAR-RTK | ★★★★☆ |
| **robot_localization (`navsat_transform` + EKF) + 任意 SLAM** | ROS2 原生 | 级联松耦合 EKF | 极易快速集成到 Nav2 导航栈 | 无法反向优化历史建图轨迹（只滤当前位姿，不修历史地图） | ★★★★★ |
| **GICI-LIB** | Linux / ROS | 紧耦合/松耦合全覆盖 | 学术+工程级 RTK 紧耦合标杆，覆盖双差载波相位 | 依赖原始 GNSS 观测流（RTCM/RINEX），配置与调试门槛高 | ★★★★☆ |
| **Autoware.Universe** | ROS2 | NDT + GNSS/RTK + EKF | 自动驾驶全栈标准 | 体系过于庞大，偏先验高精地图定位而非从零建图验证 | ★★★★☆ |

---

## 3. 开源数据集调研

### 3.1 重点关注：RTK-SLAM Dataset（斯图加特大学）

- **主页**：`https://rtk-slam-dataset.github.io/`
- **论文**：Wei Zhang, Vincent Ress, David Skuddis, Uwe Soergel, Norbert Haala, *"An RTK-SLAM Dataset for Absolute Accuracy Evaluation in GNSS-Degraded Environments"*
- **数据下载**：`https://huggingface.co/datasets/Willyzw/rtk-slam-dataset`（同时提供 ROS1 `.bag`、ROS2 `.db3` 与 EuRoC 格式）
- **官方评测套件**：`https://github.com/Willyzw/rtk-slam-eval`（TUM 轨迹格式、`calib.yaml`、全站仪真值与全局绝对误差计算脚本）
- **传感器套件（手持平台）与 ROS 2 `.db3` 核实话题**：
  - LiDAR：Livox MID-360（10 Hz）— `/livox/points`（`sensor_msgs/PointCloud2`）与 `/livox/lidar`（`livox_ros_driver/CustomMsg`）
  - IMU：Livox 内置 IMU（200 Hz）— `/livox/imu`（`sensor_msgs/Imu`）
  - 相机：2 MP 全局快门相机（20 Hz）— `/camera/image_raw/compressed`（`sensor_msgs/CompressedImage`）
  - RTK 接收机：和芯星通 Unicore UM980（10 Hz，SAPOS 差分）— `/gnss/fix`（`sensor_msgs/NavSatFix`）及 `rtk.txt`
- **核心特色与场景**：
  - **独立真值**：RTK 严格作为算法输入；真值由**全站仪测量**的 UTM Zone 32N (ETRS89) 检查点提供。论文证明传统 SE(3) 对齐 ATE 可低估绝对误差高达 **76%**。
  - **数据序列**：
    - `stadtgarten_seq1/2`：公园场景，含开阔天空、树冠遮挡及约 30m 完全无 GNSS 的下穿通道；
    - `construction_seq1/2`：大型施工大厅，包含室外进入室内深处的完整 GNSS 退化/失锁过程。
- **适配判断**：数据中 RTK 以定位解（`NavSatFix`/`rtk.txt`）形式提供，**非常契合 LiDAR-Inertial-RTK（如 FAST-LIO2+GTSAM / LIO-SAM 适配版）或 LVI/VI-RTK 松耦合/状态感知融合方案验证**。

### 3.2 备选补充数据集（若涉及紧耦合原始卫星观测）

- **UrbanNav Dataset**（PolyU，`IPNL-POLYU/UrbanNavDataset`）：香港/东京深城市峡谷，含多频原始 GNSS RINEX、3D LiDAR、相机、IMU 与 NovAtel SPAN-CPT 真值，适合测试原始观测级紧耦合与强多径抑制。
- [GICI Open Dataset](https://github.com/chichengcn/gici-open-dataset)：配套 GICI-LIB 的原始 RTK/GNSS + IMU + Camera 数据集。

---

## 4. 仿真环境方案对比（结合本机硬件评估）

> 本机实测为 **Windows + AMD Ryzen 7 5700U + 16GB RAM + AMD 核显（无 NVIDIA 独显）**，当前已安装 WSL2 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 11。

| 仿真方案 | 核心能力 | RTK 退化建模方式 | 本机可行性评估 | 适用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **Gazebo (Harmonic/Classic) + ROS2** | 完整机器人物理引擎 + 3D LiDAR/IMU/相机传感器插件 + 标准 ROS2 话题 | 基于 3D 建筑区域/射线遮挡触发 Fix→Float→Single→失锁、注入多径偏置与杆臂变换 | **本机可行**（已安装 WSL2 和 ROS 2，纯 CPU 跑中等规模场景够用，避免超高密网格） | 最贴近真实机器人工程链路（ROS2 节点、tf2、NavSatFix、bag 回放可与真实数据集共用同一套算法节点） |
| **轻量级自建合成仿真器（Python/C++）** | 精确生成 6-DoF 连续真值轨迹、IMU 噪声/偏置、3D 路标/点云或里程计观测 + 全参数可控 RTK 退化模型 | 可精确编排 Fix/Float/Single/失锁区间、NLOS 跳变、杆臂、时延，毫秒级批量跑蒙特卡洛与消融实验 | **本机原生直接可跑**（零重型环境依赖，当前 Python 3.12 环境立即可开发） | 适合深入掌握并验证自研因子图/ESKF 融合核心算法、快速做严谨数学消融 |
| **CARLA / NVIDIA Isaac Sim** | 大规模逼真城市场景、物理光线追踪 LiDAR/视觉与卫星遮挡多径 | 高精度 3D 城市场景射线追踪模拟卫星可视性与反射多径 | **本机不适用**（强依赖独立 NVIDIA RTX GPU）；**仅在有远程 GPU 服务器时选用** | 自动驾驶高保真感知与深城市峡谷端到端仿真 |

---

## 5. 选型记录

- **已采用路线 A（ROS 2 工程闭环）**：WSL2 (Ubuntu 22.04) + ROS2 Humble + Gazebo 仿真（可控 RTK 退化插件） + `FAST-LIO2`（或 `LIO-SAM`）前端 + 带质量门控/鲁棒核的 GTSAM RTK 因子图后端；同一套算法节点同时验证于 `rtk-slam-dataset` 开源数据集与 Gazebo 仿真环境。
- **路线 B（轻量算法验证优先，适合先打透融合核心或无 Linux/重仿真需求）**：在 Windows 本机原生用 Python/C++ 构建受控 RTK-SLAM 仿真测试台 + 自研因子图/ESKF RTK 融合后端，并在 `rtk-slam-dataset`（先提取里程计/点云与 `rtk.txt` / 全站仪真值）上做严格绝对精度评测；后续如需再无缝迁移至 ROS2/Gazebo。
- *(若用户有远程 Linux + NVIDIA GPU 服务器，或明确目标为原始观测级紧耦合，则方案按实际资源定制。)*
