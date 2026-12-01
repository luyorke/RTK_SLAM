# Phase 2 公开数据集验证报告（`rtk-slam-dataset`）

评测对象为斯图加特大学手持 Livox MID-360、内置 200 Hz IMU 与 SAPOS RTK 数据集（[数据与测量说明](https://rtk-slam-dataset.github.io/) · [官方评测程序 `Willyzw/rtk-slam-eval`](https://github.com/Willyzw/rtk-slam-eval)，commit `f2921a5`）。地面真值来自独立全站仪/控制网测量的控制点，主指标为**无 SE(3) 对齐全局 3D RMSE（单位：米）**；SE(3) 对齐 RMSE 仅用于分析局部轨迹形状与全局偏差占比（Gap）。

- **开发/验收划分**：`construction_seq1`（含室外 + 建筑过渡 + 约 9 分钟完全无 RTK 室内施工现场）用于开发与参数确定；**`stadtgarten_seq1`（全长 `1,602.9 s` 公园树冠与城市遮挡环路）在完全冻结 [configs/rtk_slam_dataset.yaml](../configs/rtk_slam_dataset.yaml)（`SHA-256: aabe1edb…6bceea`）且未作任何调参的条件下独立验证**。
- **输入完整性与瘦身探查**：两条序列均通过 `scripts/slim_and_inspect_bag.py` 剔除未使用的相机图像话题并核验三话题消息数与传感器字段：
  - `construction_seq1`：瘦身后 `3.9 GiB`（`741.3 s`，7,286 帧点云、148,203 帧 IMU、7,413 帧 GNSS，`SHA-256: bba28c63…cbc145b3`）；
  - `stadtgarten_seq1`：原始 `30,263,574,528 B` 经官方 Hugging Face SHA-256 严格校验通过（`6f674fff7182e54d2aa12cac36b0be36d022f67e8624b3df4d1acf8018fa6e5b`）后瘦身至 `8.5 GiB`（`1,602.9 s`，15,795 帧点云、320,460 帧 IMU、16,028 帧 GNSS，`SHA-256: 30b7d0d7…741a7246a4`）；
  - 两条序列点云均为 `offset_time`（`uint32`，`0..100.2 ms`）+ `tag/line`（`uint32`），IMU 均值 `|acc| = 9.79–9.81 m/s²`（`imu_acc_scale: 1.0`），`/gnss/fix` 状态码仅包含 `status=0`（RTK Fix）与 `status=-1`（未固定/Float/DGPS/SPP 合并，其中 `stadtgarten_seq1` 最大 `std_x = 2407 m`）。

---

## 1. 复现命令与溯源校验

在 Ubuntu 22.04、ROS 2 Humble 的项目根目录运行，每条序列使用独立空输出目录：

```bash
source /opt/ros/humble/setup.bash
source ~/rtk_slam_ws/install/setup.bash
export ROS_DOMAIN_ID=83 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
python3 scripts/replay_public_dataset.py --seq construction_seq1 \
  --bag "$CONSTRUCTION_BAG" --out "$RUN_DIR/construction_seq1" --rate 2
python3 scripts/replay_public_dataset.py --seq stadtgarten_seq1 \
  --bag "$STADTGARTEN_BAG" --out "$RUN_DIR/stadtgarten_seq1" --rate 2
```

- 每条序列仅运行**一个共享 `FAST-LIO2` 前端**，四个修复后后端同时接收同一路 `/lio/odom`、`/lio/cloud_body` 与 `/gnss/fix`，消除多次重放间的随机差异；
- 两次运行共享完全一致的冻结配置与编译二进制（原始 JSON 指标见 [`results/phase2_dataset_metrics.json`](./phase2_dataset_metrics.json)）：
  - `config_sha256`：`aabe1edb12c8b958075156f16fde692fa0688c9368bb631ca92c0cb9fd6bceea`
  - `fastlio_mapping`：`b42acd3067b3e9ba1f8a938db0757516489716be3974b6650bfc6ffa2b32f75b`
  - `rtk_slam_backend_node`：`aeb5ffd0772c08f2dfda8c4c4f28b97480098a64cec40b10137ab96bcdf97443`
- 每次运行自动核验：全部输出轨迹时间戳严格递增、末帧距 bag 末端 `≤ 1 s`、离线输出帧率 `≥ 99%`、逐条 `rtk_decisions.csv` 时间戳与 bag 中全部 `/gnss/fix` **100% 一一对应**。

---

## 2. 定量评测汇总（官方 `eval/eval.py` 无 SE(3) 对齐全局 3D RMSE [m]）

### 2.1 `construction_seq1`（开发序列：室外 + 过渡 + 9 分钟无 RTK 室内，16/16 控制点，7,272/7,286 帧 = 99.8%）

| 方法 | Online RMSE [m] | Offline RMSE [m] | SE(3) RMSE [m] | Gap [%] | 匹配点 | 逐条 GNSS 决策与回环统计（总 7,413 条） |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Standalone RTK**（官方） | — | 12.005 | — | — | 16/16 | — |
| `lio_rtk_initialized`（RTK 起步定向后纯 LIO） | 0.609 | 0.609 | 0.215 | 65% | 16/16 | `rtk_disabled=1831 / quality_gate=5528 / loops=0` |
| `naive_rtk`（无杆臂/无门控/无回环） | 0.339 | 0.364 | 0.231 | 37% | 16/16 | `init=37 / track=1188 / quality_gate=5528 / loops=0` |
| *FAST-LIO-SAM（论文官方基线）* | *0.256* | *0.248* | *0.220* | *11%* | *16/16* | 论文发布结果 |
| **`proposed`（完整方案）** | **0.259** | **0.249** | **0.217** | **13%** | **16/16** | `init=37 / track=1142 / recap=5 / outlier_gate=42 / quality_gate=5528 / stationary=605 / loops=3` |
| `fix_only`（`use_float: false`） | **0.259** | **0.249** | **0.217** | **13%** | **16/16** | 与 `proposed` 逐条决策完全一致，离线轨迹 SHA-256 逐字节相同 |

- **分环境离线 RMSE（`proposed`）**：室外 `outdoor` **`0.033 m`**（$n=3$，在线 `0.025 m`）、过渡 `transition` **`0.164 m`**（$n=2$）、室内无 RTK `indoor` **`0.291 m`**（$n=11$，最大单点 `0.510 m @ MS0004`）。

### 2.2 `stadtgarten_seq1`（独立冻结参数验收序列：26.7 分钟公园树冠/城峡环路，36/36 控制点，15,786/15,795 帧 = 99.94%）

| 方法 | Online RMSE [m] | Offline RMSE [m] | SE(3) RMSE [m] | Gap [%] | 匹配点 | 逐条 GNSS 决策与回环统计（总 16,028 条） |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Standalone RTK**（官方） | — | 13.975 | — | — | 36/36 | — |
| `naive_rtk`（无杆臂/无门控/无回环） | 0.901 | **2.747** | 2.663 | 3% | 36/36 | `init=58 / track=6115 / quality_gate=7308 / loops=0`（受真实多径污染发散） |
| `lio_rtk_initialized`（RTK 起步定向后纯 LIO） | 1.267 | 1.267 | 0.510 | 60% | 36/36 | `rtk_disabled=8662 / quality_gate=7308 / loops=0` |
| *FAST-LIO-SAM（论文官方基线）* | *0.162* | *0.068* | *0.065* | *4%* | *35/36* | 论文发布结果（离线漏评控制点 `4300`） |
| **`proposed`（完整方案，冻结配置）** | **0.346** | **0.106** | **0.101** | **4%** | **36/36** | `init=57 / track=5675 / recap=57(17次) / outlier_gate=744 / quality_gate=7308 / stationary=2129 / loops=6` |
| `fix_only`（`use_float: false`） | **0.346** | **0.106** | **0.101** | **4%** | **36/36** | `quality_gate=7400 (+92)` / `outlier_gate=653 (-91)` / `track=5674 (-1)` |

- 在 `FAST-LIO-SAM` 匹配的同一 35 个控制点子集上，`proposed` 离线 RMSE 为 **`0.107 m`**、在线 **`0.351 m`**（最大单点离线 `0.356 m @ TS001`）。

---

## 3. 验收门禁与关键工程结论

1. **Phase 2 验收门禁全部达标**：两条公开序列（含 26.7 分钟零调参独立验收序列 `stadtgarten_seq1`）的无 SE(3) 对齐离线全局 RMSE 分别为 **`0.249 m`** 与 **`0.106 m`**（均稳定在分米级），相比 Standalone RTK（`12.01 m / 13.98 m`）提升 **48×–132×**，相比 RTK 起步定向纯 LIO（`0.609 m / 1.267 m`）降低 **59%–92%**，在线轨迹无发散且覆盖 **100% 控制点（16/16 与 36/36）**。
2. **多径粗差与重捕获门禁在真实城峡中作用决定性**：在 `stadtgarten_seq1` 中，朴素融合 `naive_rtk` 因接入真实树冠/立面多径跳变，离线 RMSE 反劣化至 **`2.747 m`**（甚至差于不接 RTK 的纯 LIO `1.267 m`）；完整方案的 2/3 层增量门控与距离界重捕获拦截了 **`744` 条真实粗差** 并完成 **17 次失锁后平滑重捕获**，将离线全局 RMSE 压至 **`0.106 m`**（全局 Gap 仅 **4%**，距 SE(3) 下界仅 `4.4 mm`）。
3. **关于 `use_float` 消融的诚实说明**：`rtk-slam-dataset` 发布的 ROS 2 `/gnss/fix` 话题已将 NMEA Float (`quality=5`) 与 DGPS/SPP 统一映射为 `status=-1`，因此 `construction_seq1` 中 Float 计数为 `0`（`proposed` 与 `fix_only` 逐字节一致）；`stadtgarten_seq1` 中仅有 92 帧 `status=0` 观测的 `std_xy` 落在 `(0.15, 2.50]` m 区间进入 Float 分支，其中 91 帧仍被 `outlier_gate` 拦截、仅 1 帧入图（RMSE 差异 `0.07 mm`）。故**本公开数据集的 ROS 2 话题不能充分检验真机显式 Float 状态码的价值**，该能力已在 Phase 3 `champ_go2`（`quality_transitions:=true`）及 Phase 4 真机阶段针对具体接收机驱动另行验证。
4. **与 `FAST-LIO-SAM` 差距客观评估**：`construction_seq1` 上双方基本持平（`0.249 m` vs `0.248 m`）；`stadtgarten_seq1` 独立验证上本方案离线（`0.106 m`）与在线（`0.346 m`）仍略逊于 `FAST-LIO-SAM`（`0.068 m` / `0.162 m`），主要空间在于在线重捕获窗口（`confirm_count=5`）与 `FAST-LIO2` 360° 公园长回环下的关键帧步长与子图 GICP 尺度，可在后续针对真机场景做增量迭代而不破坏当前冻结基线。
