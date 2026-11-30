# Phase 3 四足 Gazebo 仿真与 4 区可控 RTK 退化验证报告

- **评测日期**：2026-11-30
- **评测准则**：**无 SE(3) 轨迹对齐（No-SE(3)-Alignment）**，直接将输出 ENU 轨迹叠加 `enu_origin.json` 世界原点偏移后，与 Gazebo `libgazebo_ros_p3d` 精确真值 `base_link` 位姿逐帧比对（时间关联容差 `0.12 s`）。
- **测试载体与传感器**：Go2/M20 尺度四足仿真模型（`quadruped_sim_bringup/urdf/go2_rtk_lidar.xacro`），挂载 40 线 10 Hz `libgazebo_ros_velodyne_laser`（水平 360 采样，瞬时扫描 `deskew_enable: false`）、200 Hz `libgazebo_ros_imu_sensor`、非零 3D 杆臂 `gnss_ant_link`，在低面数 4 区场景 `rtk_4zone_campus.world` 中自动闭环巡航 9 个路点（总时长 `172.8 s`，1726 帧点云、28,798 帧 IMU、864 帧 5 Hz RTK、8,878 帧真值位姿；WSL2 CPU 实时因子 `RTF ≈ 0.46`）。
- **确定性基准包**：全量 4 组消融对照在同一录制包 `sim_4zone_bag`（`307.9 MiB`）上以 `--clock --rate 2.0` 确定性回放，彻底消除仿真物理随机差异。

---

## 1. 外参与 4 区退化剧本（严格一致）

| 链节 / 参数 | 精确值 | 说明 |
| :--- | :--- | :--- |
| `base_link -> imu_link` | `[0.05, 0.0, 0.05]` m, $R = I$ | 写入 URDF 与 `configs/sim_quadruped.yaml` |
| `imu_link -> lidar_link` | `[0.05, 0.0, 0.14]` m, $R = I$ | FAST-LIO2 `extrinsic_T` |
| `imu_link -> gnss_ant_link` | `[0.10, 0.0, 0.30]` m, $R = I$ | 后端 `lever_arm_imu`（`base -> ant = [0.15, 0.0, 0.35]` m） |
| `T_imu_eval_base` | `[-0.05, 0.0, -0.05]` m, $R = I$ | 轨迹统一换算至 `base_link` 与 P3D 真值同原点比对 |
| **Zone A（开阔广场）** | 488 帧 `STATUS_GBAS_FIX` (2) | 水平 $\sigma = 0.008$ m + 1 ppm，高程 $\sigma = 0.015$ m |
| **Zone B（城峡持续假固定解）** | **79 帧** `STATUS_GBAS_FIX` (2)（连续 `15.8 s`） | 注入 **`[+3.5, +3.6, +0.4]` m（合位移 `5.04 m`）** 持续 NLOS 偏置，同时**伪造** `STATUS_GBAS_FIX` 与 `0.02²` 偏小协方差 |
| **Zone C（35 m 封闭下穿隧道）** | **159 帧** `STATUS_NO_FIX` (-1)（连续 `31.8 s`） | 完全 GNSS 失锁，驶出后进入开放区触发距离界重捕获 |
| **Zone D（连续 8° 起伏坡道）** | 138 帧 `STATUS_GBAS_FIX` (2) | 上下 0.70 m 高台（俯仰角 $\pm 8^\circ$），检验 3D 杆臂建模与重力对齐 |

---

## 2. 定量对比与消融实验结果（无 SE(3) 对齐全局 3D RMSE [m]）

> 原始机器可读指标见 [`results/phase3_sim_metrics.json`](./phase3_sim_metrics.json)。

### 2.1 离线全图 LM 批精化轨迹（`traj_offline.txt`, $n=1723$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | Zone A 开阔 [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 接入 / 剔除 RTK / 重捕获 / 回环 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Full Proposed RTK-SLAM** | **0.0188** | **0.0531** | **0.0109** | **0.0148** (0.0216) | **0.0362** (0.0531) | **0.0117** (0.0242) | `525 / 246 / 2 / 4` |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3165 | 0.3298 | 0.3167 | 0.3198 (0.3265) | 0.3167 (0.3246) | 0.3135 (0.3298) | `525 / 246 / 2 / 4` |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.4442 | 5.0500 | 0.2660 | 4.7083 (5.0500) | 0.0413 (0.0587) | 0.0118 (0.0245) | `604 / 159 / 0 / 4` |
| 消融 C：纯 FAST-LIO2 (`pure_lio`) | 0.1780 | 0.3064 | 0.2109 | 0.0994 (0.1309) | 0.1705 (0.2469) | 0.0473 (0.0685) | `0 / 159 / 0 / 0` |

### 2.2 在线因果实时轨迹（`traj_online.txt`, $n=1692$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | Zone A 开阔 [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 相邻帧超速跳变 Max [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Full Proposed RTK-SLAM** | **0.0761** | **0.2862** | **0.0321** | **0.0324** (0.0522) | **0.1645** (0.2772) | **0.0142** (0.0302) | **0.0224** |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3756 | 0.8507 | 0.3277 | 0.3414 (0.3645) | 0.5392 (0.8245) | 0.3118 (0.3362) | 0.5211 |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.4807 | 5.0695 | 0.6998 | 4.5147 (5.0695) | 0.1645 (0.2772) | 0.0142 (0.0305) | 0.4414 |
| 消融 C：纯 FAST-LIO2 (`pure_lio`, 等价 `odom->base_link`) | 0.1796 | 0.3064 | 0.2143 | 0.0994 (0.1309) | 0.1705 (0.2469) | 0.0473 (0.0685) | **0.0000** |

---

## 3. Phase 3 验收门禁逐项核查（对应 `docs/02_technical_design.md` §5.3）

| 验收项 | 目标门禁 | 实测结果 | 结论 |
| :--- | :---: | :--- | :---: |
| Zone A 开阔区全局绝对 RMSE | ≤ 0.05 m | 在线 **0.0321 m** / 离线 **0.0109 m** | **PASS** |
| 全程闭环（含多径、15.8 s 假固定解、35 m 隧道、8° 坡道）全局 RMSE | ≤ 0.20 m | 在线 **0.0761 m** / 离线 **0.0188 m**（较纯 LIO 离线降低 **89.5%**） | **PASS** |
| Zone B 5 m 持续欺骗性 NLOS 剔除率 | ≥ 95% | **100.0%（79 / 79 帧全部被第 2/3 层与距离界包络拦截）** | **PASS** |
| Zone B 最大瞬时偏差较消融 B 下降幅度 | ≥ 80% | 在线 `5.0695 -> 0.0522 m`（**降幅 98.97%**）；离线 `5.0500 -> 0.0216 m`（**降幅 99.57%**） | **PASS** |
| 局部 `odom -> base_link` 相邻帧非物理跳变 | ≤ 0.05 m | 局部 `odom -> base_link`（`pure_lio` 恒定 `T_map_odom`）**0.0000 m**；即便是全局 `map -> base_link` 在线最大超步仅 **0.0224 m** | **PASS** |
| Zone D 坡道 3D 杆臂补偿有效性 | 显著优于关闭 | 离线 `0.0117 m` vs `0.3135 m`（**26.8× 精度提升**）；在线 `0.0142 m` vs `0.3118 m`（**22.0× 精度提升**） | **PASS** |
| REP-105 TF 树单父节点合规性（`tf2_tools view_frames` 实测） | 无双父冲突 | 实测唯一链 `map -> odom` (10.1 Hz, `rtk_slam_backend`) `-> base_link` (10.1 Hz, `fast_lio`) `-> imu_link -> {lidar_link, gnss_ant_link}` | **PASS** |

---

## 4. 关键工程发现

1. **为什么单靠 `Huber(2.8)` 无法防御持续性假固定解**：消融 B 中 `Huber(2.8)` 仍处于开启状态，但面对连续 `15.8 s`（79 帧）伪造 `STATUS_GBAS_FIX` + `0.02²` 协方差的 5 m NLOS 偏置，凸核的线性拉力仍将轨迹直接拉偏 `5.05 m`；开启第 2/3 层增量门控与距离界重捕获状态机后，79 帧假固定解 100% 剔除，且驶出干扰区与 35 m 隧道后两次均以 5 帧连续一致 Fix 完成平滑重捕获，无 Cauchy 卡死。
2. **3D 杆臂补偿决定全局绝对基准与在线平滑度**：消融 A 不仅在全段引入约 `0.316 m`（恰等于 $\|[0.10, 0, 0.30]\| = 0.3162\text{ m}$）的刚性偏移，在 Zone C 隧道重捕获与 Zone D 坡道耦合段还将在线最大误差推高至 `0.851 m`、相邻帧跳变 `0.521 m`；完整模型通过解析雅可比 $J = [-R[\mathbf{l}_{\text{eff}}]_\times, R]$ 与 4-DoF 含杆臂初始化将坡道误差压至 `1.17 cm`。

---

## 5. 一键复现命令（WSL2 Ubuntu 22.04）

```bash
source /opt/ros/humble/setup.bash
source ~/rtk_slam_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 1. 启动 4 区四足 Gazebo 仿真与自动闭环巡航（加 gui:=true 可可视化）
ros2 launch quadruped_sim_bringup sim_quadruped.launch.py gui:=false run_patrol:=true \
  gt_log_path:=/mnt/d/RTK_SLAM/data/sim_4zone_gt.txt

# 2. 启动统一 RTK-SLAM 算法栈（与真机完全同构）
ros2 launch rtk_slam_backend rtk_slam.launch.py \
  config_file:=/mnt/d/RTK_SLAM/configs/sim_quadruped.yaml \
  use_sim_time:=true output_dir:=/mnt/d/RTK_SLAM/data/sim_runs/full_rtk_slam
```
