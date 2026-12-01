# Phase 3 仿真与 4 区可控 RTK 退化验证报告

- **评测日期**：2026-11-30（修复 P0/P1 后端与前端缺陷后于共享单前端全量重跑）
- **评测准则**：**无 SE(3) 轨迹对齐（No-SE(3)-Alignment）**，直接将输出 ENU 轨迹叠加 `enu_origin.json` 世界原点偏移后，与 Gazebo `libgazebo_ros_p3d` 精确真值 `base_link` 位姿逐帧比对（时间关联容差 `0.12 s`），并同步核算 1 s 平移相对位姿误差（RPE）、独立 RTK 天线 RMSE 与逐条 `rtk_decisions.csv` 决策时间戳。
- **载体分工说明**：
  - **第 1–3 节（四区全闭环消融基准）**采用 `model:=wheeled_proxy`（四轮差速代理底盘，挂载与足式完全一致的 `rtk_rig.xacro` 传感器与外参，用于隔离并定量验证 3D 杆臂补偿、持续 5 m 假固定解剔除、35 m 隧道失锁重捕获与坡道俯仰补偿，参考包 `sim_4zone_bag` 总时长 `172.8 s`，1726 帧 40 线 10 Hz 点云、28,798 帧 200 Hz IMU、864 帧 5 Hz RTK、8,878 帧真值）。
  - **第 4 节（12-DOF 足式步态与质量切换实测）**采用 `model:=champ_go2 quality_transitions:=true`（固定版本 CHAMP + Unitree Go2 12 关节足端碰撞行走模型 + 新增 `approach_float` / `approach_single` 质量切换段），单独记账足端着地冲击与步态俯仰横滚影响。

---

## 1. 外参与 4 区退化剧本（与 `configs/sim_degrader_4zone.yaml` 及包实测严格一致）

| 链节 / 参数 | 精确值 | 说明 |
| :--- | :--- | :--- |
| `base_link -> imu_link` | `[0.05, 0.0, 0.05]` m, $R = I$ | 写入 `rtk_rig.xacro` 与 `configs/sim_quadruped.yaml` |
| `imu_link -> lidar_link` | `[0.05, 0.0, 0.14]` m, $R = I$ | FAST-LIO2 `extrinsic_T` |
| `imu_link -> gnss_ant_link` | `[0.10, 0.0, 0.30]` m, $R = I$ | 后端 `lever_arm_imu`（`base -> ant = [0.15, 0.0, 0.35]` m） |
| `T_imu_eval_base` | `[-0.05, 0.0, -0.05]` m, $R = I$ | 轨迹统一换算至 `base_link` 与 P3D 真值同原点比对 |
| **Zone A（开阔广场）** | 488 帧 `STATUS_GBAS_FIX` (2) | 实测天线 RMSE `0.0203 m`，均值 `[-0.0002, -0.0001, -0.0009]` m |
| **Zone B（城峡持续假固定解）** | **79 帧** `STATUS_GBAS_FIX` (2)（连续 `15.8 s`） | 配置东向 **`[+5.0, 0.0, 0.0]` m** 持续 NLOS 偏置，实测平均天线偏置 **`[+5.004, -0.004, +0.012]` m**，伪造 `STATUS_GBAS_FIX` 与 `0.02²` 偏小协方差 |
| **Zone C（35 m 封闭下穿隧道）** | **159 帧** `STATUS_NO_FIX` (-1)（连续 `31.8 s`） | 完全 GNSS 失锁，驶出后进入开放区触发距离界重捕获 |
| **Zone D（连续 8° 起伏坡道）** | 138 帧 `STATUS_GBAS_FIX` (2) | 上下 0.70 m 高台（俯仰角 $\pm 8^\circ$），实测天线 RMSE `0.0216 m` |
| **Standalone RTK（全包 705 帧可用观测）** | — | 实测独立天线 3D RMSE **`1.6758 m`** |

> 注：参考包 `sim_4zone_bag` 仅含 `status=2`（705 帧）与 `status=-1`（159 帧），未开启 `quality_transitions`；Float (`status=1`) 与 Single (`status=0`) 切换在 `champ_go2` + `quality_transitions:=true` 实测中单独覆盖。

---

## 2. 定量对比与消融实验结果（`wheeled_proxy`，共享单前端 + 修复后二进制）

> 原始机器可读指标与逐区决策计数见 [`results/phase3_sim_metrics.json`](./phase3_sim_metrics.json)。

### 2.1 离线全图 LM 批精化轨迹（`traj_offline.txt`, $n=1723$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | Zone A [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 接入 / 拒绝 / 跳过 / 重捕获 / 回环 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Standalone RTK**（705 帧可用） | 1.6758 | — | — | 0.0203 | 5.0058 | NO_FIX | 0.0216 | — |
| **Full Proposed RTK-SLAM** | **0.0188** | **0.0522** | **0.0113** | **0.0109** | **0.0148** (0.0216) | **0.0365** (0.0522) | **0.0118** (0.0245) | `550 / 238 / 76 / 2 / 1` |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3169 | 0.3298 | — | 0.3165 | 0.3198 (0.3265) | 0.3195 (0.3282) | 0.3135 (0.3298) | `541 / 238 / 85 / 2 / 1` |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.4442 | 5.0500 | — | 0.2660 | 4.7083 (5.0500) | 0.0365 (0.0522) | 0.0118 (0.0245) | `629 / 159 / 76 / 0 / 1` |
| 消融 C：RTK 起步定向后纯 LIO (`pure_lio`) | 0.1780 | 0.3064 | — | 0.2109 | 0.0994 (0.1309) | 0.1705 (0.2469) | 0.0473 (0.0685) | `0 / 159 / 705 / 0 / 0` |

### 2.2 在线因果实时轨迹（`traj_online.txt`, $n=1693$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | Zone A [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 相邻帧超速跳变 Max [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Full Proposed RTK-SLAM** | **0.0684** | **0.2564** | **0.0247** | **0.0281** | **0.0324** (0.0522) | **0.1478** (0.2491) | **0.0139** (0.0258) | **0.0000** |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3784 | 0.8702 | 0.0654 | 0.3270 | 0.3414 (0.3645) | 0.5508 (0.8462) | 0.3119 (0.3362) | 0.5428 |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.4795 | 5.0695 | — | 0.6860 | 4.5254 (5.0695) | 0.1478 (0.2491) | 0.0139 (0.0258) | 0.3610 |
| 消融 C：RTK 起步定向后纯 LIO (`pure_lio`) | 0.1796 | 0.3064 | — | 0.2142 | 0.0994 (0.1309) | 0.1705 (0.2469) | 0.0473 (0.0685) | **0.0000** |

---

## 3. 四区退化基准逐项门禁核查（`wheeled_proxy`）

| 验收项 | 目标门禁 | 实测结果（逐条决策审计核验） | 结论 |
| :--- | :---: | :--- | :---: |
| Zone A 开阔区全局绝对 RMSE | ≤ 0.05 m | 在线 **0.0281 m** / 离线 **0.0109 m**（`429 accepted / 59 skipped`） | **PASS** |
| 全程闭环（含 15.8 s 假固定解、35 m 隧道、8° 坡道）全局 RMSE | ≤ 0.20 m | 在线 **0.0684 m** / 离线 **0.0188 m**（较纯 RTK 降低 **98.9%**，较纯 LIO 降低 **89.4%**） | **PASS** |
| Zone B 东向 5 m 持续假固定解剔除率 | ≥ 95% | **`rtk_decisions.csv` 逐条时间戳实证：79 / 79（100.0%）全部 `rejected`** | **PASS** |
| Zone B 最大瞬时偏差较消融 B 下降幅度 | ≥ 80% | 在线 `5.0695 -> 0.0522 m`（**降幅 98.97%**）；离线 `5.0500 -> 0.0216 m`（**降幅 99.57%**） | **PASS** |
| 局部 `odom -> base_link` 与在线轨迹跳变 | ≤ 0.05 m | 局部 `odom -> base_link` 与完整在线轨迹 `max_excess_step` 均为 **0.0000 m** | **PASS** |
| Zone D 坡道 3D 杆臂补偿有效性 | 显著优于关闭 | 离线 `0.0118 m` vs `0.3135 m`（**26.6×**）；在线 `0.0139 m` vs `0.3119 m`（**22.4×**） | **PASS** |
| REP-105 TF 树单父节点合规性 | 无双父冲突 | `tf2_tools view_frames` 实测 `map -> odom (10.1 Hz) -> base_link (10.1 Hz) -> imu_link -> {lidar_link, gnss_ant_link}` | **PASS** |

---

## 4. 12-DOF 足式模型实测（`model:=champ_go2 quality_transitions:=true`）

> 原始指标与 12 关节行程见 [`results/phase3_champ_go2_metrics.json`](./phase3_champ_go2_metrics.json)。该包（`1,216.1 s`，12,159 帧 40 线点云、194,403 帧 IMU、303,861 帧 `/joint_states`、6,081 帧 RTK）采用固定版本 CHAMP + Unitree Go2 12 关节足端碰撞行走模型，在约 `120 m` 行程内依次走过 Zone A 开阔起步、`approach_float`（`status=1`，91 帧）、`approach_single`（`status=0`，91 帧）、Zone B 连续 `161.8 s` 东向 5 m 假固定解（809 帧）、Zone C 连续 `313.2 s` 35 m 隧道全失锁（1,566 帧）与驶出重捕获，并在 Zone D 8° 坡口处俯仰至约 `10°` 时因 CHAMP 开环步态打滑停止（全程全闭环上下坡与闭合回环由第 2 节 `wheeled_proxy` 补充覆盖）。

### 4.1 12 关节真实足式运动核验（`joint_excursion_rad`）

- 4 组大腿关节（`*_upper_leg_joint`）实测摆幅：**`0.507 – 0.588 rad`（`29° – 34°`）**；
- 4 组小腿关节（`*_lower_leg_joint`）实测摆幅：**`0.271 – 0.326 rad`（`16° – 19°`）**；
- 4 组髋关节（`*_hip_joint`）实测摆幅：**`0.224 – 0.284 rad`（`13° – 16°`）**。

### 4.2 12-DOF 足式全局绝对精度对比（无 SE(3) 对齐，共享单前端 + 修复后二进制）

| 实验组 | 模式 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | Zone A [m] | Float / Single [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 313s 隧道 [m] (Max) | Zone D 坡口 [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Standalone RTK**（4,515 帧） | — | 2.2417 | — | — | 0.0207 | `0.7960 / 5.1110` | 5.0034 | NO_FIX | 0.0201 |
| **Full Proposed RTK-SLAM** | Online | **0.1355** | **0.4325** | **0.0159** | **0.0216** | —（初始化期） | **0.1349** (0.2430) | **0.2369** (0.4325) | **0.0080** |
| **Full Proposed RTK-SLAM** | Offline | **0.0160** | **0.0503** | **0.0056** | **0.0088** | **`0.0069 / 0.0084`** | **0.0113** (0.0244) | **0.0275** (0.0503) | **0.0074** |
| 消融：关闭门控 (`no_outlier_gate`) | Online / Offline | `1.8577 / 1.8018` | `5.0342 / 5.0211` | `0.0813 / —` | `0.4180 / 0.1941` | `— / 0.0069,0.0084` | `4.8445 / 4.9255` (`5.0342 / 5.0211`) | `0.2369 / 0.0274` | `0.0080 / 0.0074` |
| 消融：RTK 起步后纯 LIO (`pure_lio`) | Online / Offline | `0.5000 / 0.4824` | `0.7628 / 0.7628` | — | `0.5541 / 0.5297` | `— / 0.0247,0.0433` | `0.2392 / 0.2392` | `0.5706 / 0.5706` | `0.3217 / 0.3217` |

- **逐条 GNSS 决策审计（6,081 / 6,081 帧时间戳精确匹配）**：
  - `approach_single`（`status=0`）：**91 / 91（100%）拒绝**；`approach_float`（`status=1`，位于初始化完成前）：**91 / 91 跳过**（未污染 4-DoF 初始化）；
  - `zone_b_urban_spoofed_nlos`（`status=2`，东向实测均值 `[+5.002, +0.001, -0.002] m`）：**809 / 809（100.0%）全部拒绝**，Zone B 最大误差较无门控消融降低 **95.17%（在线）/ 99.51%（离线）**；
  - `zone_c_tunnel_denial`（`status=-1`，313 s 全断连）：**1,566 / 1,566（100%）拒绝**，驶出后 5 帧确认完成平滑重捕获；
  - 真实足式步态下局部 `odom -> base_link`（`pure_lio`）`max_excess_step = 0.0000 m`，无非物理跳变；在线 `full_rtk_slam` 在 313 s 隧道出洞重捕获拉回瞬间全局 `map` 最大单步修正 `0.1679 m`（`tf_slew_alpha: 1.0` 无缓动，真机可通过降低 `tf_slew_alpha` 平滑过渡）。

---

## 5. 一键复现命令（WSL2 Ubuntu 22.04）

```bash
source /opt/ros/humble/setup.bash
source ~/rtk_slam_ws/install/local_setup.bash
# 如需 12-DOF 足式模型，另行 source ~/rtk_champ_ws/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 1. 启动仿真（默认 wheeled_proxy；足式加 model:=champ_go2 quality_transitions:=true）
ros2 launch quadruped_sim_bringup sim_quadruped.launch.py gui:=false run_patrol:=true \
  gt_log_path:=/mnt/d/RTK_SLAM/data/sim_4zone_gt.txt

# 2. 启动统一 RTK-SLAM 算法栈
ros2 launch rtk_slam_backend rtk_slam.launch.py \
  config_file:=/mnt/d/RTK_SLAM/configs/sim_quadruped.yaml \
  use_sim_time:=true output_dir:=/mnt/d/RTK_SLAM/data/sim_runs_fixed/full_rtk_slam
```
