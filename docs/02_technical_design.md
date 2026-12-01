# Phase 1 技术实施方案：面向四足机器人的鲁棒 RTK-SLAM 系统

> 文档版本：v1.1（**已批准冻结** — 2026-11-30）  
> 创建/修订日期：2026-11-30  
> 已冻结拍板项：WSL2 置于 `E:` 盘 + 数据集瘦身删原包；Phase 1–3 先以 ≥10 Hz `odom -> base_link` 与通用单天线模式跑通，高频前向预测与双天线航向留待 Phase 4 真机按需扩展。  
> 目标环境：WSL2 Ubuntu 22.04 + ROS 2 Humble（后续无缝迁移至四足真机 Linux/ARM/x86 工控机）  
> 目标载体：多机型四足/轮足机器人（如云深处绝影 M20、宇树 Go2 等）  
> 传感器规格：40 线机械或等效固态 3D LiDAR（≥ 10 Hz，ROS 2 驱动）+ IMU（≥ 100–200 Hz）+ 高精度 RTK（水平 0.8 cm + 1 ppm）

---

## 1. 目标、非目标与设计约束

### 1.1 核心目标（Goals）
1. **统一全链路架构**：构建一套完全与载体解耦的 ROS 2 Humble C++ RTK-SLAM 系统，仅通过切换 YAML 配置文件即可无缝运行于以下 4 个阶段，不改核心源码：
   - **Stage 1（Phase 2）**：开源基准数据集 `rtk-slam-dataset`（`.db3`）定量验证；
   - **Stage 2（Phase 3）**：Gazebo 四足机器人仿真环境跑通与 RTK 退化工况压力测试；
   - **Stage 3（Phase 4A）**：自录真机（M20 / Go2 等）rosbag 离线回放与标定验证；
   - **Stage 4（Phase 4B）**：真机在线实时部署。
2. **高精度与高鲁棒性**：
   - 开阔天空 RTK Fix 环境下，全局绝对定位精度稳定在厘米级（≤ 5 cm）；
   - 在树荫遮挡、城市多径跳变（含持续 2–8 m 欺骗性假固定解）、30–60 s 隧道/室内完全失锁及重捕获场景下，不发散、不死锁、不拉坏地图、不产生导致四足运控失稳的局部跳变。
3. **严谨评估体系**：严格遵循 `rtk-slam-dataset` 标准，以**无 SE(3) 对齐的全局绝对误差**为核心评测指标，同步导出实时因果轨迹（`traj_online.txt`）、离线全局精化轨迹（`traj_offline.txt`）与 `enu_origin.json`。

### 1.2 非目标（Non-Goals）
- **不做原始卫星观测级紧耦合**（不引入伪距/多普勒/双差载波相位与基站 RTCM/RINEX 进因子图，原因见 [01_literature_and_engineering_survey.md](./01_literature_and_engineering_survey.md)）。
- **不做端到端腿部运动学紧耦合（Leg-LIO）**：保持 SLAM 与不同四足狗底盘（M20 / Go2 / 其他）解耦，不强依赖各厂商封闭关节编码器/足端接触力接口（后续如有需要，可作为独立可选里程计因子扩展）。
- **不做重型视觉渲染仿真（CARLA / Isaac Sim）**：受限于宿主机无 NVIDIA 独显，仿真聚焦于 CPU 可稳定运行的 Gazebo Classic 11 + ROS 2 Humble。

### 1.3 硬约束与资源规划（Constraints）
- **宿主机算力**：Windows + AMD Ryzen 7 5700U（16 线程）+ 16 GB 内存（可用 13.9 GB）+ AMD 核显（无 CUDA）。
  - WSL2 通过 `%USERPROFILE%\.wslconfig` 限制内存上限（`memory=10GB`, `processors=12`, `swap=4GB`），避免拖死宿主机；
  - Gazebo 采用低面数结构化几何网格、关闭高耗能渲染阴影，允许按需调节 LiDAR 水平采样点数维持可用仿真速率。
- **磁盘空间分配**（2026-11-30 实测：`C: 66.9 GB`、`D: 57.7 GB`、`E: 81.1 GB` 空闲）：
  - 注意 `rtk-slam-dataset` 原始 `.db3` 含 20 Hz 相机图像（`stadtgarten_seq1.db3` 约 30.3 GB、`construction_seq1.db3` 约 11 GB），而 WSL2 + ROS 2 + Gazebo + 源码编译需约 20–25 GB。
  - **资源策略**（待用户确认落盘盘符）：① WSL2 虚拟磁盘建议置于空闲最大的盘（如 `E:` 或 `C:`）；② 下载数据集后，用 `ros2 bag` 脚本立即滤除不用的 `/camera/...` 图像话题生成约 1–3 GB 的纯 LiDAR+IMU+RTK 精简包，并删除 30 GB 原始包，彻底消除磁盘爆满风险。

---

## 2. 系统总体架构

采用 **「重力对齐紧耦合 LIO 前端（FAST-LIO2） + 状态感知鲁棒 RTK 因子图后端（GTSAM iSAM2） + 双坐标系输出」** 架构。

```text
                        ┌───────────────────────────────────────────────────┐
  /lidar (≥10Hz) ──────▶│  Frontend: FAST-LIO2 (ROS 2 Humble, C++ 定制分支) │
  /imu   (100-200Hz) ──▶│  1. 静态重力对齐初始化 (强制 odom Z 严格竖直向上) │
                        │  2. 点面 ESIKF + ikd-Tree + 可开关去畸变(deskew)  │
                        │  3. 应用 T_base_imu 输出合法 TF: odom -> base_link│
                        └───────────────┬───────────────────┬───────────────┘
                                        │                   │
                         高频平滑里程计  │                   │ 去畸变关键帧点云
                         /lio/odom      │                   │ /lio/cloud_body
                         TF: odom->base │                   │
                                        ▼                   ▼
                        ┌───────────────────────────────────────────────────┐
                        │  Backend: rtk_slam_backend (自研 C++, GTSAM 4.2)  │
  /gnss/fix (1-10Hz) ──▶│  1. LLA -> Local ENU (GeographicLib) + 存原点JSON │
                        │  2. 4-DoF 重力约束初始化 (2D Umeyama + 中值高程)  │
                        │  3. LIO-to-RTK 任意频率(1-10Hz)插值 + 时间偏置    │
                        │  4. 3D 杆臂 SE(3) RTK 因子 + 重力姿态因子         │
                        │  5. 四层防御 (状态门控/相对一致性/距离界重捕获/   │
                        │     Huber 凸鲁棒核) + GICP 点云回环(Cauchy 核)    │
                        │  6. iSAM2 在线优化 + 停机全图 LM 批精化导出       │
                        └───────────────┬───────────────────┬───────────────┘
                                        │                   │
                           TF: map->odom│                   │ /rtk_slam/odom_global
                           (全局无漂移) │                   │ /rtk_slam/map_cloud
                                        │                   │ enu_origin.json
                                        │                   │ traj_online/offline.txt
                                        ▼                   ▼
                              四足全局导航 / 建图       rtk-slam-eval / 仿真评测
```

### 2.1 双坐标系输出与 TF2 单父节点合规设计
- **严格遵守 ROS 2 TF2 单父节点树**：
  ```text
  map ──(rtk_slam_backend)──▶ odom ──(FAST-LIO2)──▶ base_link ──(robot_state_publisher)──▶ imu_link
                                                                                      ├──▶ lidar_link
                                                                                      └──▶ gnss_ant_link
  ```
  - **关键修正**：原版 `FAST_LIO_ROS2` 直接发 `camera_init -> body`（即 `odom -> imu_link`），会与 URDF 发布的 `base_link -> imu_link` 产生 TF2 双父节点冲突！因此我们在配置中显式定义静态外参 $T_{\text{base}}^{\text{imu}}$，前端将输出统一变换为合法的 **`odom -> base_link`**。
  - **`odom -> base_link`（默认与 LiDAR 同频 ≥ 10 Hz）**：局部连续、绝对无跳变。*(注：若真机运控栈不依赖自带腿部里程计而硬性要求 SLAM 提供 100–200 Hz 位姿，可按用户需求额外增加轻量 IMU 前向预测模块，待确认。)*
  - **`map -> odom`（由 `rtk_slam_backend` 维护）**：
    $$T_{\text{map}}^{\text{odom}} = T_{\text{map}}^{\text{base}}(t_k) \cdot \left(T_{\text{odom}}^{\text{base}}(t_k)\right)^{-1}$$
    支持配置可选平滑过渡速率（slewing），消除长隧道重捕获瞬间对全局规划的突跳冲击。

---

## 3. 坐标体系与传感器外参规范

所有模块严格统一使用右手系与 REP-105 / ENU 约定，所有外参及时间偏置收口于单点 YAML 配置文件。

### 3.1 坐标系与配置外参清单
| 符号 / 坐标系 | 定义 | 说明 |
| :--- | :--- | :--- |
| `WGS84 (LLA)` | $(\phi, \lambda, h)$ | `sensor_msgs/NavSatFix` 输入 |
| `map` (Local ENU) | $X$: 东, $Y$: 北, $Z$: 天 | 以首组有效 Fix 锚点 $(\phi_0, \lambda_0, h_0)$ 通过 `GeographicLib::LocalCartesian` 建立，并在启动时持久化写入 `enu_origin.json` |
| `odom` | 严格重力对齐的局部连续里程计系 | $Z$ 轴经前端初始化严格对齐竖直向上，初始航向任意 |
| `base_link` | 载体参考中心（前 $X$、左 $Y$、上 $Z$） | 所有机器人统一输出参考系 |
| $T_{\text{base}}^{\text{imu}}$ | `base_link` 到 `imu_link` 刚体变换 | 用于发布合法 `odom -> base_link` 与统一评测坐标系 |
| $T_{\text{imu}}^{\text{lidar}}$ | `imu_link` 到 `lidar_link` 刚体变换 | FAST-LIO2 前端外参 |
| $\mathbf{l} = \mathbf{p}_{\text{ant}}^{\text{imu}}$ | RTK 天线相位中心在 `imu_link` 下的 3D 杆臂 | 进入自定义 SE(3) RTK 因子 |
| $T_{\text{imu}}^{\text{eval\_base}}$ | 评测基准中心外参（默认等于 $(T_{\text{base}}^{\text{imu}})^{-1}$） | 评测 `rtk-slam-dataset` 时填入 `calib.yaml` 的 IMU-to-RigBase 变换，直接对齐全站仪杆底检查点，杜绝常数级分米偏差 |
| $\Delta t_{\text{imu-lidar}},\, \Delta t_{\text{gnss}}$ | 显式传感器时间偏移参数（秒） | 应对无硬件 PPS 时常见的 50–150 ms RTK NMEA 链路延迟 |

### 3.2 统一传感器接口契约（跨数据集 / 仿真 / M20 / Go2）
| 信号 | 标准 ROS 2 话题（可重映射） | 消息类型 | 最低频率 | 关键字段与适配说明 |
| :--- | :--- | :--- | :---: | :--- |
| 激光点云 | `/lidar/points` | `sensor_msgs/msg/PointCloud2`（可选 `livox_ros_driver2/msg/CustomMsg`） | ≥ 10 Hz | 含 `x,y,z,intensity`；真实 40 线/固态雷达含逐点时间戳与 `ring`；**`rtk-slam-dataset` 统一订阅 `/livox/points` (`PointCloud2`)**（避开其 `.db3` 中 ROS 1 格式的 `livox_ros_driver/CustomMsg`） |
| IMU | `/imu/data` | `sensor_msgs/msg/Imu` | ≥ 100 Hz（推荐 200 Hz） | 线加速度、角速度；YAML 显式配置 `imu_acc_scale`（兼容 Livox 以 $g$ 为单位 vs 标准驱动以 $\text{m/s}^2$ 为单位） |
| RTK 定位 | `/gnss/fix` | `sensor_msgs/msg/NavSatFix` | 1–10 Hz | 经纬度、高程、`status.status`、`position_covariance`；YAML 配置各驱动状态码映射与协方差阈值联合判定 |

> **双天线航向接口决策（暂缓至 Phase 4）**：因标准 `QuaternionStamped` 不含状态位与协方差，且不同双天线板卡（如 UM982）的 ROS 2 驱动消息与航向定义（真北顺时针 vs ENU 东向逆时针）各不相同，本方案在 **Phase 1–3 聚焦通用单天线版**（不预设未确认消息格式）；待 Phase 4 确认真机驱动格式后再按需扩展带状态与方差校验的航向因子（遵循 `PROJECT_RULES.md` §1.2）。

---

## 4. 核心算法数学模型

### 4.1 前端：FAST-LIO2 的 3 项必要工程定制
基于 ROS 2 Humble C++ 稳定版 `FAST_LIO_ROS2` 做最小必要定制（清晰可控、不破坏核心 ESIKF）：
1. **强制重力对齐初始化（关键修正）**：原版 FAST-LIO2 启动时置 `init_state.rot = I` 并把重力矢量存为倾斜的 `init_state.grav`，若在斜坡或手持微倾状态启动会导致 `odom` Z 轴倾斜（$3^\circ$ 倾角在 100 m 行程上即引入 5.2 m 高程误差）。定制版本在静止初始化结束时计算旋转 $R_{\text{align}}$（仅修正 Roll/Pitch、保持 Yaw=0）将实测重力对齐至 $(0, 0, -g)^T$，确保 `odom` Z 轴严格竖直。
2. **显式去畸变开关 `deskew_enable`（关键修正）**：
   - 真机 40 线机械/固态雷达及 `rtk-slam-dataset`：`deskew_enable: true`，使用逐点时间戳做完整 IMU 反向传播运动去畸变；
   - Gazebo Classic 11 仿真：`deskew_enable: false`（因为 `libgazebo_ros_velodyne_laser.so` 仅输出 `[x,y,z,intensity,ring]` 无 `time` 字段，且 Gazebo Classic 射线扫描在单个物理步瞬时完成、物理上无卷帘畸变；强行编造方位角时间戳反而在四足俯仰/横滚时**人为注入虚假畸变**）。
3. **四足振动适配与合规 TF**：针对四足狗步态冲击放宽加速度计噪声与零偏游走参数；应用 $T_{\text{base}}^{\text{imu}}$ 直接发布合法 `odom -> base_link`；锁死已标定外参（`extrinsic_est_en: false`）。

### 4.2 后端状态估计与全局初始化（`rtk_slam_backend`）

#### (1) 重力约束 4-DoF 全局对齐初始化 + 清晰图生命周期
1. **初始化前阶段（纯缓冲，不建半成品图）**：系统启动后仅缓存 LIO 关键帧序列与高质量 `RTK_FIX` 观测，**暂不构建 iSAM2 因子图**（消除图初始化前后约束矛盾）。
2. **触发条件**：累计水平行程 $\ge D_{\text{init}}$（暂定 `3.0 m`，确保航向角可观）且有效 `RTK_FIX` 样本数 $\ge N_{\text{init}}$（暂定 `10`）。
3. **4-DoF 求解与杆臂精化**：因前端 `odom` 已严格重力对齐，仅求解 4 自由度变换 $(t_x, t_y, t_z, \psi)$：先用 2D SVD (Umeyama) 求水平 $(R_z(\psi), t_x, t_y)$ 与中值高程 $t_z$，再用含 3D 杆臂 $\mathbf{l}$ 的 2–3 次 Gauss-Newton 精化；仅当对齐后水平 $\text{RMSE}_{xy} < \tau_{\text{init}}$（暂定 `0.15 m`）时通过，否则滑窗丢弃旧点重试。
4. **建图与回填**：初始化通过后，将缓冲期内全部关键帧映射至 `map` 系并一次性构建 `ISAM2` 初始图；对首帧 $X_0$ 添加弱先验 `PriorFactor<Pose3>` 防止瞬间欠约束，并记录其 `FactorIndex`——一旦图内累计接入 $\ge 5$ 个有效 RTK 因子，即通过 `ISAM2::update(..., removeFactorIndices)` 正式移除该先验，避免锁死全局位姿。

#### (2) 兼容 1–10 Hz 的 LIO-to-RTK 异步关联与 3D 杆臂因子
抛弃脆弱的“相邻 RTK 插值”，改用 **在高频平滑 LIO 轨迹上插值到 RTK 精确时刻**，天然兼容 1 Hz、5 Hz、10 Hz 任意频率 RTK 并精确补偿时间延迟：
1. 对每条有效 RTK 观测（原始戳 $t_{\text{rtk}}$），补偿配置时间偏置得 $t' = t_{\text{rtk}} + \Delta t_{\text{gnss}}$；
2. 在高频 LIO 位姿缓冲中对 $t'$ 两侧位姿做 $SE(3)$ 线性/SLERP 插值，得到 $T_{\text{odom}}^{\text{imu}}(t')$，并计算其相对最近关键帧 $X_k$（时刻 $t_k$，$|t' - t_k| \le 0.5\text{ s}$）的精确局部相对变换：
   $$\Delta T_{k, t'} = (\Delta R_{k, t'},\, \Delta \mathbf{p}_{k, t'}) = \left(T_{\text{odom}}^{\text{imu}}(t_k)\right)^{-1} T_{\text{odom}}^{\text{imu}}(t')$$
3. 得到该次观测归算到关键帧 $X_k$ 的**等效 3D 杆臂**：
   $$\mathbf{l}_{\text{eff}} = \Delta \mathbf{p}_{k, t'} + \Delta R_{k, t'}\,\mathbf{l}$$
4. 构造自定义 `gtsam::NoiseModelFactor1<gtsam::Pose3>`（`RtkLeverArmFactor`），残差与解析雅可比（GTSAM 右扰动约定）为：
   $$\mathbf{r}_{\text{rtk}}(X_k) = \left(\mathbf{p}_k + R_k \mathbf{l}_{\text{eff}}\right) - \tilde{\mathbf{z}}^{\text{enu}} \in \mathbb{R}^3, \qquad J_{\text{rtk}} = \begin{bmatrix} -R_k [\mathbf{l}_{\text{eff}}]_\times & R_k \end{bmatrix} \in \mathbb{R}^{3 \times 6}$$

#### (3) 四层 RTK 质量门控与抗持续多径欺骗机制
| 防线 | 机制 | 具体规则（暂定默认值，YAML 可调） | 解决的核心隐患 |
| :---: | :--- | :--- | :--- |
| **第 1 层** | **状态分级与安全协方差下限** | 针对 0.8 cm + 1 ppm 规格设置合理下限，防止接收机过自信撕裂局部地图：<br>• `RTK_FIX`：$\sigma_{xy} = \max(\sqrt{C_{xx}}, 0.02\text{ m})$，$\sigma_z = \max(\sqrt{C_{zz}}, 0.04\text{ m})$<br>• `RTK_FLOAT`：$\sigma_{xy} = \max(2\sqrt{C_{xx}}, 0.5\text{ m})$，$\sigma_z = \max(2\sqrt{C_{zz}}, 1.0\text{ m})$（暴露 `use_float` 开关做消融）<br>• `SINGLE / NO_FIX / NaN`：直接拒收 | 协方差过自信、低精度单点解污染全局图 |
| **第 2 层** | **含杆臂旋转的相对运动一致性检验** | 将 LIO 在两次有效 RTK 间的天线预测增量显式旋转至 `map` 系：$\Delta \hat{\mathbf{z}}^{\text{map}} = R_{\text{map}}^{\text{odom}}\big((\mathbf{p}_2^{\text{lio}} + R_2^{\text{lio}}\mathbf{l}) - (\mathbf{p}_1^{\text{lio}} + R_1^{\text{lio}}\mathbf{l})\big)$；若 $\|\Delta \mathbf{z}^{\text{enu}} - \Delta \hat{\mathbf{z}}^{\text{map}}\| > \tau_{\text{jump}}$（暂定 `0.30 m + 0.05 * dt`），立即拒收 | 树荫/楼宇边缘突发的 2–10 m 多径/NLOS 跳变 |
| **第 3 层** | **马氏距离 $\chi^2$ 门控 + 距离界重捕获状态机** | 正常状态下检查 $d_M^2 = \mathbf{e}^T (J \Sigma_{X_k} J^T + \Sigma_{\text{rtk}})^{-1} \mathbf{e} \le \chi^2_{3,0.99} = 11.34$。<br>**防“出隧道死锁”且防“持续 NLOS 绕过”的双重重捕获门禁**：当连续无采纳 RTK 超过 $T_{\text{outage}}$（暂定 `5.0 s`）后进入重捕获检测，新到 Fix 必须**同时满足**两条才允许放行：<br>① 连续 $N_{\text{confirm}} = 5$ 帧 `RTK_FIX` **两两之间**满足第 2 层 LIO 相对一致性；<br>② 相对当前 LIO 推算位置的绝对偏差 $e_{\text{recap}}$ 落在失锁期间累计 LIO 行程 $d_{\text{outage}}$ 的合理漂移包络内：$e_{\text{recap}} \le \alpha_{\text{drift}} \cdot d_{\text{outage}} + e_{\text{margin}}$（暂定 $\alpha_{\text{drift}}=0.05,\, e_{\text{margin}}=0.5\text{ m}$）。<br>*(例：城市峡谷走 5 m 遭遇持续 4 m 假固定解，允许漂移仅 0.75 m $\ll$ 4 m → 拦截；穿 50 m 隧道漂移 1.5 m，允许漂移 3.0 m $\ge$ 1.5 m → 放行拉回！)* | 同时杜绝“出隧道后永久拒收 Fix”与“持续 5 秒以上的欺骗性 NLOS 突破重捕获”两大经典陷阱 |
| **第 4 层** | **凸鲁棒核 `Huber` + 强制重线性化（关键修正）** | 所有 RTK 因子包裹**非退化凸核** `Huber::Create(k)`（$k = 2.8 \approx \sqrt{\chi^2_{3,0.95}}$），而**不用** `Cauchy(1.0)`（后者在白化残差 $r=75$ 时梯度趋近于 0，会导致 iSAM2 出隧道后拉不回来、永久卡死！）。重捕获放行时同时通过 `ISAM2UpdateParams` 强制触发相关变量重线性化 | 既限制轻度偏置影响，又保证长隧道大漂移后 iSAM2 稳定平滑拉回 |

#### (4) 完整因子图结构与双轨迹导出
- **后端 4 类因子（`gtsam::ISAM2`）**：
  1. `BetweenFactor<Pose3>`：LIO 帧间相对里程计因子（关键帧触发：位移 ≥ 0.5 m 或转角 ≥ 10°）；
  2. **`Pose3AttitudeFactor`（重力/Roll-Pitch 约束，关键新增）**：在关键帧上施加来自重力对齐 LIO 的竖直参考约束（Roll/Pitch $\sigma \approx 0.5^\circ\text{--}1.0^\circ$，Yaw 自由），彻底锁死 6-DoF 图在长直线行驶时绕前进轴侧倾或被垂向 RTK 噪声拉歪的风险；
  3. `RtkLeverArmFactor` + `Huber(2.8)`：带等效 3D 杆臂的鲁棒 RTK 因子；
  4. `BetweenFactor<Pose3>` + `Cauchy(2.8)`：半径搜索 + 体素 GICP 点云回环因子（仅回环使用可退化 `Cauchy` 核以彻底拒绝误回环，专门保护长室内/隧道无 RTK 段落）。
- **双轨迹严谨导出（直接无缝对接 `rtk-slam-eval`）**：
  - 后端维护轻量 10 Hz 稠密 LIO 位姿历史缓存 `(t, T_odom_imu, parent_kf_id)`；
  - `enu_origin.json`：写入初始化锚点 `[lat0, lon0, alt0]`；
  - `traj_online.txt`：初始化完成后实时以 10 Hz 因果记录 `T_map_odom(t) * T_odom_imu(t) * T_imu_eval_base`（代表真机实时看到的定位）；
  - `traj_offline.txt`：bag 结束/节点退出时，在全图（含初始化前回填的关键帧）上执行一次 `gtsam::LevenbergMarquardtOptimizer` 全量批优化，重建 $t_0 \to t_{\text{end}}$ 完整 10 Hz 稠密全局轨迹并输出至 `map` ENU 系。

---

## 5. 四阶段验证与仿真实施方案

### 5.1 Phase 1 后续：WSL2 Ubuntu 22.04 + ROS 2 Humble 环境搭建
1. 安装 WSL2 Ubuntu 22.04（按确认的盘符放置 `.vhdx`），配置 `%USERPROFILE%\.wslconfig`（`memory=10GB`, `processors=12`, `swap=4GB`）。
2. 安装 **ROS 2 Humble Desktop**、`ros-humble-rmw-cyclonedds-cpp`（设默认 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`）、`ros-humble-gtsam`、`libgeographic-dev`、PCL/Eigen3、Gazebo Classic 11 + `ros-humble-gazebo-ros-pkgs` + `ros-humble-velodyne-gazebo-plugins`。
3. 验收：`ros2 doctor` 无报错、`gazebo --version` 正常、最小 `GTSAM + GeographicLib` C++ 单元测试编译运行通过。

### 5.2 Phase 2：开源数据集验证（`rtk-slam-dataset`）
- **数据准备**：拉取 `Willyzw/rtk-slam-eval`（含 `calib.yaml`、全站仪真值与 `eval/coords.py`）；从 Hugging Face `Willyzw/rtk-slam-dataset` 下载 `stadtgarten_seq1.db3` 与 `construction_seq1.db3`（下载后立即用脚本剔除 `/camera/...` 瘦身并删原包以节省 30+ GB 磁盘）。
- **跑前探查**：编写一次性探查脚本核验 `/livox/points` 字段结构与时间单位、`/livox/imu` 加速度单位（$g$ vs $\text{m/s}^2$）、`/gnss/fix` 状态码与协方差分布、以及 `eval/coords.py` 的高程基准（椭球高 vs 正高，斯图加特大地水准面差距约 48 m，**必须与官方脚本完全对齐**）。
- **四组必做定量对照（直接跑官方 `eval/eval.py`，无 SE(3) 对齐全局检查点 RMSE）**：
  1. `Standalone RTK`
  2. `FAST-LIO2（RTK 起步定向）`（用初始 Fix 和至少 3 m 运动求 ENU 变换，之后关闭 RTK 因子与回环）
  3. `Naive RTK-SLAM`（关闭 3D 杆臂 + 关闭第 2/3 层门控）
  4. `Proposed RTK-SLAM (Online & Offline)`（完整四层防御 + 杆臂 + 重力姿态因子 + 回环）
- **Phase 2 验收门禁**：完整方案在两条序列上的**无 SE(3) 对齐全局 RMSE** 均显著优于纯 RTK 与纯 FAST-LIO2（目标达分米级以内），`traj_online.txt` 无发散跳变。

### 5.3 Phase 3：四足机器人 Gazebo 仿真与退化压力测试

历史四区消融使用四轮代理。可选 `model:=champ_go2` 使用 12 个腿关节、CHAMP 与 Gazebo 足端碰撞，两个载体共用同一传感器安装。各项实测范围见[仿真结果](../results/phase3_sim_benchmark.md)。

#### (1) 四足仿真环境配置
- **四足模型与控制**：从源码编译 ROS 2 Humble 适配版 **CHAMP + Unitree Go2 URDF/Xacro**（明确关闭 `champ_base` / `state_estimation_node` 的 `odom -> base_link` TF 广播，避免与 FAST-LIO2 抢 TF），通过 `/cmd_vel` 稳定控制四足行走、转向与上下缓坡。
- **40 线 3D LiDAR + IMU + 非零杆臂**：
  - 背部挂载 40 线 10 Hz `libgazebo_ros_velodyne_laser.so`（`FAST-LIO2` 设 `deskew_enable: false` 精确适配瞬时射线扫描；水平点数可在 360–512 调节以争取 WSL2 CPU 实时因子 $\ge 0.5$）；
  - 躯干安装 200 Hz `libgazebo_ros_imu_sensor.so`（目前注入高斯白噪声）；
  - URDF 显式设置非零 3D 天线杆臂（如 `[0.15, 0.0, 0.35]` m）与 $T_{\text{base}}^{\text{imu}}$，全局统一 `use_sim_time:=true`。

#### (2) 可控 RTK 退化仿真器（`rtk_sim_degrader`）
订阅 Gazebo 精确真值位姿，经真实 3D 杆臂与 WGS84 ENU/ECEF/LLA 转换，按空间边界和随机种子注入退化。停留时间由运动轨迹决定：

| 测试区 | 模拟场景 | 注入 RTK 特性 | 验证目标 |
| :--- | :--- | :--- | :--- |
| **Zone A：开阔场地** | 无遮挡广场 | `RTK_FIX`（0.8 cm + 1 ppm H / 1.5 cm + 1 ppm V） | 厘米级绝对精度与 4-DoF 自动初始化 |
| **Zone B：建筑峡谷** | 两侧楼宇走廊 | 东向 5 m 假固定解与虚假小协方差。可选 `quality_transitions` 在入峡谷前增加 Float 和 Single 路段 | 压测第 2/3/4 层及距离界重捕获门禁，验证假固定解不被放行 |
| **Zone C：长隧道/室内** | 30–50 m 屋顶遮挡 | `NO_FIX` 完全断连 30–60 s 后驶出重获 `RTK_FIX` | 压测 LIO 保持、回环、**`Huber`+强制重线性化无死锁拉回**、以及局部 `odom` 无跳变 |
| **Zone D：坡道/颠簸** | 连续起伏坡道 | 四足大俯仰/横滚步态 + `RTK_FIX` | 定量消融 **3D 杆臂补偿 ON vs OFF** |

#### (3) Phase 3 验收门禁
- Zone A 开阔区绝对位置 RMSE **≤ 0.05 m**；
- 全程闭环（含多径、持续假固定解、长失锁）全局绝对 RMSE **≤ 0.20 m**；
- Zone B 欺骗性 5 m 跳变（含持续 6 s 假固定解）剔除率 **≥ 95%**，最大偏差较关闭门控下降 **≥ 80%**；
- 局部 `odom -> base_link` 相邻帧间无超过 **5 cm** 的非物理跳变；
- Zone D 消融数据定量证明开启 3D 杆臂补偿显著优于关闭。

### 5.4 Phase 4：自录真机数据验证（M20 / Go2）与部署衔接
- 输出标准《实机 rosbag 录制与标定检查表》（话题、频率、时间同步/PPS 与 $\Delta t_{\text{gnss}}$ 标定、静止初始化、卷尺/CAD 测量 $T_{\text{base}}^{\text{imu}}$ / $T_{\text{imu}}^{\text{lidar}}$ / 3D 杆臂、NMEA/RTCM 状态码映射核验）。
- 新增 `configs/deeprobotics_m20.yaml`、`configs/unitree_go2.yaml`（按需在此阶段补齐双天线航向因子），完成离线回放评测、真机 CPU/内存占用核查与仓库清理收口。

---

## 6. 规划目录结构（按阶段按需创建，不提前建空目录）

```text
RTK_SLAM/
├── PROJECT_RULES.md
├── PROGRESS.md
├── docs/
│   ├── 01_literature_and_engineering_survey.md
│   └── 02_technical_design.md               # 本文档 (v1.1)
├── configs/                                 # [Phase 2 创建] 按平台解耦的单点 YAML
│   ├── rtk_slam_dataset.yaml
│   ├── sim_quadruped.yaml
│   └── real_robot_template.yaml
├── ros2_ws/src/                             # [Phase 2 创建] ROS 2 Humble 工作空间
│   ├── FAST_LIO_ROS2/                       # 定制前端（重力对齐 + deskew 开关 + 合规 TF）
│   ├── rtk_slam_backend/                    # 自研核心：GTSAM 4.2 鲁棒 RTK 因子图后端
│   ├── rtk_sim_degrader/                    # [Phase 3 创建] 可控 RTK 退化/欺骗注入节点
│   └── quadruped_sim_bringup/               # [Phase 3 创建] CHAMP+Go2 四足仿真与世界配置
├── scripts/                                 # [Phase 2 创建] rosbag 瘦身、探查、评测、绘图
└── results/                                 # [Phase 2 创建] 基准指标报表与对比图
```

---

## 7. 我做的工程修正与需要你最终确认的 3 个问题

### 已自动纳入 v1.1 的 6 项工程自查修正（供审阅）
1. **将 RTK 因子鲁棒核由 `Cauchy(1.0)` 改为凸核 `Huber(2.8)` + 重捕获强制重线性化**（防止出隧道大漂移后 iSAM2 梯度消失卡死）。
2. **明确修补 `FAST_LIO_ROS2` 强制重力对齐初始化，并在后端新增 `Pose3AttitudeFactor` 重力约束**（防止斜坡启动倾斜或垂向 RTK 噪声把地图拉歪）。
3. **新增 `deskew_enable` 开关**（Gazebo 瞬时扫描关闭去畸变，避免人为注入步态畸变；真机与数据集保持开启）。
4. **将 RTK 同步统一为 LIO-to-RTK 任意频率插值 + `time_offset_gnss` + 距离界重捕获状态机**（兼容 1–10 Hz，且彻底拦截持续 ≥ 5 s 的欺骗性多径绕过）。
5. **严格对齐 `rtk-slam-eval` 契约**：导出 `enu_origin.json`、支持 `T_imu_eval_base`、订阅 `/livox/points`、并支持停机 LM 全量批优化导出完整稠密 `traj_offline.txt`。
6. **修正 TF2 双父节点冲突**（前端统一发 `odom -> base_link`，仿真关闭 CHAMP 自带 odom TF）。

### 需要你拍板的 3 个问题（决定后续动手方式）
1. **磁盘落盘方案**：本机实测 `E: 81.1 GB`、`C: 66.9 GB`、`D: 57.7 GB` 空闲，而 `rtk-slam-dataset` 原始单包就占 30.3 GB。你倾向把 **WSL2 虚拟磁盘放 `E:` 盘**，且下载 `.db3` 后自动剔除不用的相机话题瘦身（从 ~30 GB 缩到 ~2 GB）并删原包吗？
2. **真机对 `odom -> base_link` 的输出频率需求**：云深处 M20 / 宇树 Go2 底层运控一般自带高频腿部+IMU 里程计。你部署时 SLAM 输出 **≥ 10 Hz（与 40 线雷达同频）的 `odom -> base_link`** 是否足够，还是你的真机控制/规划栈硬性要求 SLAM 额外做 **100–200 Hz IMU 前向预测输出**？
3. **双天线定向功能排期**：你们 M20 / Go2 的 RTK 现阶段是否确定是双天线且已有固定 ROS 2 航向驱动？如果不确定，是否同意 **Phase 1–3 先做扎实通用单天线版**，把双天线航向因子留到 Phase 4 拿到真机驱动消息定义后再无缝接入？
