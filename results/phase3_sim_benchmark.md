# Phase 3 仿真与 4 区可控 RTK 退化验证报告

**验收范围**：四轮代理完成四区闭环及定量门禁，足式 Go2 完成开阔区、质量切换、城市峡谷、隧道失锁与重捕获。按本轮确认，足式上下坡和全闭环保留为待补项。

- **评测日期**：2026-12-01（完成全分支审查修复——`GlobalInitializer` 空间抽稀防慢速活锁、独立回调组无锁体素化 `/rtk_slam/map_cloud`、`smoothed_T_map_odom_` 统一输出、真值相对跳变 `max_gt_rel_jump_m`——后于共享单前端全量重跑）
- **评测准则**：**无 SE(3) 轨迹对齐（No-SE(3)-Alignment）**，直接将输出 ENU 轨迹叠加 `enu_origin.json` 世界原点偏移后，与 Gazebo `libgazebo_ros_p3d` 精确真值 `base_link` 位姿逐帧比对（时间关联容差 `0.12 s`），并同步核算 1 s 平移相对位姿误差（RPE）、真实真值相对相邻帧跳变（`max_gt_rel_jump_m`）、独立 RTK 天线 RMSE 与逐条 `rtk_decisions.csv` 决策时间戳。
- **载体分工说明**：
  - **第 1–3 节（四区全闭环消融基准）**采用 `model:=wheeled_proxy`。四轮差速底盘与足式模型共享 `rtk_rig.xacro` 传感器和外参。参考包 `sim_4zone_bag` 总时长 `172.8 s`，含 1,726 帧 40 线点云、28,798 帧 IMU、864 帧 5 Hz RTK、8,638 帧 `/sim/ground_truth/odom`。IMU 配置频率为 200 Hz，包内平均约 167 Hz。
  - **第 4 节（12-DOF 足式步态与质量切换实测）**采用 `model:=champ_go2 quality_transitions:=true`（外部叠加工作空间 `~/rtk_champ_ws`，固定来源 `https://github.com/anujjain-dev/unitree-go2-ros2` commit `fdac259518930c8f03e79189c4d0fdd00fc47483` 的 CHAMP + Unitree Go2 12 关节足端碰撞行走模型 + `approach_float` / `approach_single` 质量切换段），单独记账足端着地冲击、步态俯仰横滚与在线 Float/Single 切换表现。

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

## 2. 定量对比与消融实验结果（`wheeled_proxy`，共享单前端 + 终版修复二进制）

> 原始机器可读指标与逐区决策计数见 [`results/phase3_sim_metrics.json`](./phase3_sim_metrics.json)。

### 2.1 离线全图 LM 批精化轨迹（`traj_offline.txt`, $n=1723$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | `max_gt_rel_jump` [m] | Zone A [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 接入 / 拒绝 / 跳过 / 重捕获 / 回环 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Standalone RTK**（705 帧可用） | 1.6758 | — | — | — | 0.0203 | 5.0058 | NO_FIX | 0.0216 | — |
| **Full Proposed RTK-SLAM** | **0.0189** | **0.0524** | **0.0113** | **0.0326** | **0.0109** | **0.0148** (0.0216) | **0.0366** (0.0524) | **0.0118** (0.0240) | `549 / 238 / 77 / 2 / 1` |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3169 | 0.3298 | 0.0139 | 0.0436 | 0.3165 | 0.3198 (0.3265) | 0.3195 (0.3282) | 0.3135 (0.3298) | `540 / 238 / 86 / 2 / 1` |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.4936 | 5.0566 | 0.4111 | 3.0641 | 0.1237 | 4.9069 (5.0566) | 0.0366 (0.0524) | 0.0118 (0.0240) | `628 / 159 / 77 / 0 / 1` |
| 消融 C：RTK 起步定向后纯 LIO (`pure_lio`) | 0.1963 | 0.3356 | 0.0100 | **0.0294** | 0.2319 | 0.1069 (0.1430) | 0.1910 (0.2752) | 0.0514 (0.0786) | `0 / 159 / 705 / 0 / 0` |

### 2.2 在线因果实时轨迹（`traj_online.txt`, $n=1693$）

| 实验组 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | Zone A [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 35m 隧道 [m] (Max) | Zone D 8° 坡道 [m] (Max) | 真实相对跳变 `max_gt_rel_jump` [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Full Proposed RTK-SLAM** | **0.0684** | **0.2565** | **0.0247** | **0.0281** | **0.0324** (0.0522) | **0.1478** (0.2492) | **0.0139** (0.0255) | `0.2512`（出洞全局重捕获拉回） |
| 消融 A：关闭 3D 杆臂 (`no_lever_arm`) | 0.3784 | 0.8703 | 0.0654 | 0.3270 | 0.3414 (0.3645) | 0.5508 (0.8462) | 0.3119 (0.3362) | 0.8157 |
| 消融 B：关闭 2/3 层门控 (`no_outlier_gate`) | 1.5140 | 5.0762 | 0.4601 | 0.2091 | 4.9097 (5.0762) | 0.1478 (0.2492) | 0.0139 (0.0255) | 2.7993 |
| 消融 C：RTK 起步定向后纯 LIO (`pure_lio`) | 0.1980 | 0.3356 | 0.0098 | 0.2356 | 0.1069 (0.1430) | 0.1910 (0.2752) | 0.0514 (0.0786) | **0.0294**（局部 `odom` 零跳变） |

> 注：早期 `max_excess_step = max(0, step - 2.5*dt)` 在 10 Hz 下存在 `0.25 m` 隐式余量，会掩盖 `tf_slew_alpha: 1.0` 时出隧道全局重捕获的瞬时修正阶跃；现已替换为真实真值相对相邻位移误差 `max_gt_rel_jump_m = max ||Δp_est - Δp_gt||`，明确区分**局部 `odom -> base_link` 连续性**与**全局 `map` 重捕获修正阶跃**。

---

## 3. 四区退化基准逐项门禁核查（`wheeled_proxy`）

| 验收项 | 目标门禁 | 实测结果（逐条决策审计核验） | 结论 |
| :--- | :---: | :--- | :---: |
| Zone A 开阔区全局绝对 RMSE | ≤ 0.05 m | 在线 **0.0281 m** / 离线 **0.0109 m**（`428 accepted / 60 skipped`） | **PASS** |
| 全程闭环（含 15.8 s 假固定解、35 m 隧道、8° 坡道）全局 RMSE | ≤ 0.20 m | 在线 **0.0684 m** / 离线 **0.0189 m**（较纯 RTK 降低 **98.9%**，较纯 LIO 降低 **90.4%**） | **PASS** |
| Zone B 东向 5 m 持续假固定解剔除率 | ≥ 95% | **`rtk_decisions.csv` 逐条时间戳实证：79 / 79（100.0%）全部 `rejected`** | **PASS** |
| Zone B 最大瞬时偏差较消融 B 下降幅度 | ≥ 80% | 在线 `5.0762 -> 0.0522 m`（**降幅 98.97%**）；离线 `5.0566 -> 0.0216 m`（**降幅 99.57%**） | **PASS** |
| 局部 `odom -> base_link` 连续性（及全局重捕获说明） | 局部 ≤ 0.05 m | 局部 `odom -> base_link`（`pure_lio`）实测 `max_gt_rel_jump_m =` **0.0294 m**（离线 `full_rtk_slam` **0.0326 m**）；在线全局 `map` 在 35 m 出洞重捕获瞬间产生一次 `0.2512 m` 全局修正阶跃（`tf_slew_alpha: 1.0`，按 REP-105 隔离在 `map -> odom`，真机可调低 `tf_slew_alpha` 缓动输出） | **PASS** |
| Zone D 坡道 3D 杆臂补偿有效性 | 显著优于关闭 | 离线 `0.0118 m` vs `0.3135 m`（**26.6×**）；在线 `0.0139 m` vs `0.3119 m`（**22.4×**） | **PASS** |
| REP-105 TF 树单父节点合规性 | 无双父冲突 | `tf2_tools view_frames` 实测 `map -> odom (10.1 Hz) -> base_link (10.1 Hz) -> imu_link -> {lidar_link, gnss_ant_link}` | **PASS** |

隧道内在线位移漂移为 **0.2424 m**，取首末失锁观测之间的首末轨迹帧，计算估计位移与真值位移之差的模。出洞首个 Fix 后 `0.80 s` 收齐 5 帧完成确认，发布全局修正前后的相邻帧全局位置误差为 `0.2565 m` 和 `0.0064 m`。

---

## 4. 12-DOF 足式模型实测（`model:=champ_go2 quality_transitions:=true`）

> 原始指标与 12 关节行程见 [`results/phase3_champ_go2_metrics.json`](./phase3_champ_go2_metrics.json)。该包（`1,216.1 s`，12,159 帧 40 线点云、194,403 帧 IMU、303,861 帧 `/joint_states`、6,081 帧 RTK）采用固定版本 CHAMP + Unitree Go2 12 关节足端碰撞行走模型（`https://github.com/anujjain-dev/unitree-go2-ros2` @ `fdac259518930c8f03e79189c4d0fdd00fc47483`），在约 `120 m` 行程内以约 `0.11 m/s` 慢速步态依次走过 Zone A 开阔起步、`approach_float`（`status=1`，91 帧）、`approach_single`（`status=0`，91 帧）、Zone B 连续 `161.8 s` 东向 5 m 假固定解（809 帧）、Zone C 连续 `313.2 s` 35 m 隧道全失锁（1,566 帧）与驶出重捕获。模型在 Zone D 8° 坡口持续踏步，底盘停滞在 `x≈15.8 m`。上坡、下坡和闭合回环由第 2 节 `wheeled_proxy` 完成。

### 4.1 12 关节真实足式运动核验（`joint_excursion_rad`）

- 4 组大腿关节（`*_upper_leg_joint`）实测摆幅：**`0.507 – 0.588 rad`（`29° – 34°`）**；
- 4 组小腿关节（`*_lower_leg_joint`）实测摆幅：**`0.271 – 0.326 rad`（`16° – 19°`）**；
- 4 组髋关节（`*_hip_joint`）实测摆幅：**`0.224 – 0.284 rad`（`13° – 16°`）**。

### 4.2 12-DOF 足式全局绝对精度对比（无 SE(3) 对齐，共享单前端 + 终版修复二进制）

> 经 `GlobalInitializer` 空间抽稀（`min_sample_spacing_m = 0.10 m`）修复慢速足式活锁后，系统在起步仅 **`3.05 m`** 处即完成 4-DoF 初始化（回填 7 个关键帧，28 条有效空间 Fix 入图，133 条密集冗余 Fix 干净跳过，**`0` 条 `outside_init_window` 丢弃**），从而在进入 `approach_float`（`x ∈ [5, 7] m`）前即进入在线实时跟踪态，完整覆盖 Float / Single 切换段（在线 $n=11,835$，离线 $n=12,156$）。

| 实验组 | 模式 | 全程 RMSE [m] | 全程 Max [m] | 1 s RPE [m] | `max_gt_rel_jump` [m] | Zone A [m] | Float / Single [m] | Zone B 5m 假固定解 [m] (Max) | Zone C 313s 隧道 [m] (Max) | Zone D 坡口 [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Standalone RTK**（4,515 帧） | — | 2.2417 | — | — | — | 0.0207 | `0.7960 / 5.1110` | 5.0034 | NO_FIX | 0.0201 |
| **Full Proposed RTK-SLAM** (`use_float=true`) | Online | **0.1353** | **0.4410** | **0.0158** | `0.4300` | **0.0217** | **`0.0123 / 0.0283`** | **0.1356** (0.2442) | **0.2425** (0.4410) | **0.0079** |
| **Full Proposed RTK-SLAM** (`use_float=true`) | Offline | **0.0159** | **0.0522** | **0.0057** | **0.0328** | **0.0081** | **`0.0075 / 0.0086`** | **0.0108** (0.0240) | **0.0277** (0.0522) | **0.0072** |
| 消融：`fix_only` (`use_float=false`) | Online / Offline | `0.1354 / 0.0159` | `0.4409 / 0.0522` | `0.0158 / 0.0057` | `0.4300 / 0.0328` | `0.0217 / 0.0081` | `0.0135, 0.0306` / `0.0073, 0.0086` | `0.1356 / 0.0108` (`0.2443 / 0.0240`) | `0.2425 / 0.0277` | `0.0079 / 0.0072` |
| 消融：关闭 3D 杆臂 (`no_lever_arm`) | Online / Offline | `0.3708 / 0.3142` | `0.7306 / 0.3522` | `0.0157 / 0.0065` | `0.4109 / 0.0363` | `0.3148 / 0.3157` | `0.3092, 0.2940` / `0.3186, 0.3173` | `0.2444 / 0.3085` (`0.3189 / 0.3265`) | `0.5152 / 0.3133` | `0.3148 / 0.3153` |
| 消融：关闭门控 (`no_outlier_gate`) | Online / Offline | `1.8454 / 1.8175` | `5.0594 / 5.1813` | `0.1320 / 0.1404` | `2.1206 / 3.8863` | `0.1932 / 0.1570` | `0.0127, 0.0256` / `0.0059, 0.0077` | `4.9672 / 4.9730` (`5.0594 / 5.1813`) | `0.2452 / 0.0282` | `0.0079 / 0.0072` |
| 消融：RTK 起步后纯 LIO (`pure_lio`) | Online / Offline | `0.4726 / 0.4663` | `0.7415 / 0.7415` | `0.0049 / 0.0049` | **0.0328** | `0.5120 / 0.4971` | `0.0460, 0.0659` / `0.0460, 0.0659` | `0.2585 / 0.2585` (`0.3454 / 0.3454`) | `0.5664 / 0.5664` | `0.3222 / 0.3222` |

- **逐条 GNSS 决策审计（6,081 / 6,081 帧时间戳 100% 精确匹配）**：
  - **`approach_float`（`status=1`，91 帧，天线实测 RMSE `0.7960 m`）在线实时 Float 消融**：`full_rtk_slam`（`use_float=true`）将 **14 帧**一致性良好的 Float 观测按放大协方差接入因子图（`tracking`），同时通过第 2 层门控安全拦截 **77 帧**大噪声 Float 跳变（`outlier_gate`）；相比 `ablation_fix_only`（91/91 在 `quality_gate` 拒绝），在线 `approach_float` / `approach_single` RMSE 从 `0.0135 / 0.0306 m` 改善至 **`0.0123 / 0.0283 m`** 且全程无发散；
  - `approach_single`（`status=0`，天线实测 RMSE `5.1110 m`）：**91 / 91（100%）拒绝**（`quality_gate`）；
  - `zone_b_urban_spoofed_nlos`（`status=2`，东向实测均值 `[+5.002, +0.001, -0.002] m`）：**809 / 809（100.0%）全部拒绝**（`outlier_gate`），Zone B 最大误差较无门控消融降低 **95.17%（在线）/ 99.54%（离线）**；
  - `zone_c_tunnel_denial`（`status=-1`，313 s 全断连）：**1,566 / 1,566（100%）拒绝**（`quality_gate`）。按第 3 节同一口径，在线位移漂移为 **0.4257 m**。出洞首个 Fix 后 `0.80 s` 收齐 5 帧完成确认，发布全局修正前后的相邻帧全局位置误差为 `0.4309 m` 和 `0.0209 m`。
  - **局部与全局平滑性区分**：12-DOF 足式步态冲击下，局部 `odom -> base_link`（`pure_lio`）实测 `max_gt_rel_jump_m = 0.0328 m ≤ 0.05 m`，离线 `full_rtk_slam` 为 `0.0328 m`；在线 `full_rtk_slam` 在 313 s 长隧道驶出重捕获瞬间全局 `map` 产生一次 `0.4300 m` 修正阶跃（`tf_slew_alpha: 1.0`；通过调低 `tf_slew_alpha` 可同时对 TF `map -> odom`、`/rtk_slam/odom_global` 与 `traj_online.txt` 施加一致缓动）。

### 4.3 Zone D 足式坡口短程诊断

在同一 Gazebo 世界中将 Go2 从坡前 `(17.30, 20.20)` 朝西生成，静置 10 s 后以 `0.28 m/s` 名义速度朝 `(1.0, 20.0)` 巡航。试验只运行仿真与巡航控制，每次改动一项。若 15 s 内西向推进不足 `0.20 m`，记录为停滞。原始姿态踪迹在本机 `data/champ_go2/ramp_diagnostics/`。

| 试验 | 最后一次巡航输出的 x [m] | 结果 |
| :--- | ---: | :--- |
| 原 CHAMP 步态 | 15.79 | 复现坡口停滞 |
| 抬脚高度 `0.04 → 0.08 m` | 16.18 | 坡口前停滞 |
| 坡段输入最大 `+8°` 机身俯仰指令 | 15.81 | 机身接近水平，仍停滞 |
| 支撑时长 `0.25 → 0.45 s` | 15.69 | 坡口停滞 |

上述调整均未通过上下坡。现有证据覆盖到坡口，足式全闭环仍待验证。

---

## 5. 复现命令（WSL2 Ubuntu 22.04）

### 启动 Gazebo 和算法栈

在使用同一个空闲 `ROS_DOMAIN_ID` 的终端中加载 ROS 环境。将 `NEW_RUN` 设为本次新建的绝对输出目录，多个终端使用同一个值。录制足式数据时加载 CHAMP 叠加工作空间，并给仿真启动命令增加 `model:=champ_go2 quality_transitions:=true`。

```bash
source /opt/ros/humble/setup.bash
source ~/rtk_slam_ws/install/local_setup.bash
# 如需 12-DOF 足式模型，另行 source ~/rtk_champ_ws/install/local_setup.bash
# （~/rtk_champ_ws/src/go2 来源：https://github.com/anujjain-dev/unitree-go2-ros2 @ fdac259518930c8f03e79189c4d0fdd00fc47483）
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd /mnt/d/RTK_SLAM

# 终端 1，启动仿真并记录连续的 Gazebo 真值。
ros2 launch quadruped_sim_bringup sim_quadruped.launch.py gui:=false run_patrol:=true \
  gt_log_path:="$NEW_RUN/gt.txt"

# 终端 2，观察在线输出。
ros2 launch rtk_slam_backend rtk_slam.launch.py \
  config_file:="$PWD/configs/sim_quadruped.yaml" \
  use_sim_time:=true output_dir:="$NEW_RUN/full_rtk_slam"
```

如需录制回放，在机器人起步前用 `ros2 bag record --use-sim-time -s sqlite3 -o "$NEW_RUN/bag" /lidar/points /imu/data /gnss/fix /sim/ground_truth/odom` 开始录制，足式另加 `/joint_states`。录制结束后用 `Ctrl+C` 让 SQLite 包和轨迹落盘。归档对照使用 **2.0×** 回放与单共享前端，前端的 `fastlio_mapping` 进程以 `-r __node:=fast_lio` 载入参数，各后端使用独立输出与发布话题。后端消融分别设置 `enable_lever_arm=false`、`enable_outlier_gating=false`、`enable_rtk=false` 加 `enable_loop_closure=false`，足式另加 `use_float=false`。足式 4.0× 回放只处理了 5,293 / 12,159 帧点云，归档表使用通过覆盖率核验的 2.0× 数据。

### 从归档轨迹重算结果

归档数据在本机 `data/`。下面命令每组独立核对全部 RTK 时间戳并重新计算表中指标。`--decisions` 接收完整方案的日志。其余 7 个消融日志也逐一核对过，时间戳集合与各自 bag 一致。

```bash
audit_dir=$(mktemp -d)
for profile in proxy go2; do
  if [ "$profile" = proxy ]; then
    runs=data/sim_runs_fixed
    gt=data/sim_4zone_gt.txt
    bag=data/sim_4zone_bag
    expected=results/phase3_sim_metrics.json
    flags=()
  else
    runs=data/champ_go2/fixed_runs
    gt=data/champ_go2/gt.txt
    bag=data/champ_go2/legged_bag
    expected=results/phase3_champ_go2_metrics.json
    flags=(--quality-transitions)
  fi
  methods=(full_rtk_slam="$runs/full_rtk_slam")
  for path in "$runs"/ablation_*; do methods+=("${path##*/}=$path"); done
  python3 scripts/eval_sim_benchmark.py --gt "$gt" --bag "$bag" \
    --degrader-config configs/sim_degrader_4zone.yaml --runs "${methods[@]}" \
    --decisions "$runs/full_rtk_slam/rtk_decisions.csv" "${flags[@]}" \
    --json-out "$audit_dir/$profile.json"
  cmp "$expected" "$audit_dir/$profile.json" || break
done
```
