# Phase 2 公开数据集验证报告（`rtk-slam-dataset`）

评测对象为斯图加特大学手持 Livox MID-360、内置 200 Hz IMU 与 SAPOS RTK 数据集（[数据与测量说明](https://rtk-slam-dataset.github.io/) · [官方评测程序 `Willyzw/rtk-slam-eval`](https://github.com/Willyzw/rtk-slam-eval)，commit `f2921a5`）。地面真值来自独立全站仪/控制网测量的控制点，主指标为**无 SE(3) 对齐全局 3D RMSE（单位：米）**；SE(3) 对齐 RMSE 仅用于分析局部轨迹形状与全局偏差占比（Gap）。

- **开发/验收划分**：`construction_seq1`（含室外 + 建筑过渡 + 约 9 分钟完全无 RTK 室内施工现场）用于开发与参数确定；**`stadtgarten_seq1`（全长 `1,602.9 s` 公园树冠与城市遮挡环路）在完全冻结 [configs/rtk_slam_dataset.yaml](../configs/rtk_slam_dataset.yaml)（`SHA-256: aabe1edb…6bceea`）且未作任何调参的条件下独立验证**。
- **输入完整性与瘦身探查**：两条序列均通过 `scripts/slim_and_inspect_bag.py` 剔除未使用的相机图像话题并核验三话题消息数与传感器字段：
  - `construction_seq1`：瘦身后 `3.9 GiB`（`741.3 s`，7,286 帧点云、148,203 帧 IMU、7,413 帧 GNSS，`SHA-256: bba28c63…cbc145b3`）；
  - `stadtgarten_seq1`：原始 `30,263,574,528 B` 经官方 Hugging Face SHA-256 严格校验通过（`6f674fff7182e54d2aa12cac36b0be36d022f67e8624b3df4d1acf8018fa6e5b`）后瘦身至 `8.5 GiB`（`1,602.9 s`，15,795 帧点云、320,460 帧 IMU、16,028 帧 GNSS，`SHA-256: 30b7d0d7…741a7246a4`）；
  - 两条序列点云均为 `offset_time`（`uint32`，`0..100.2 ms`）+ `tag/line`（`uint32`），IMU 均值 `|acc| = 9.79–9.81 m/s²`（`imu_acc_scale: 1.0`），`/gnss/fix` 状态码仅包含 `status=0`（RTK Fix）与 `status=-1`（未固定/Float/DGPS/SPP 合并，其中 `stadtgarten_seq1` 最大 `std_x = 2407 m`）。

---

## 1. 历史复现命令与溯源校验

本页保留早期结果。运行记录的 Git 基点为 `9c6b02f`，具体构建以[指标文件](phase2_dataset_metrics.json)的差分和二进制摘要为准。[回放脚本](https://github.com/luyorke/RTK_SLAM/blob/9c6b02f1864db0f99da02825bfd4b72924aa99da/scripts/replay_public_dataset.py)位于历史版本，当前精简仓库未包含该脚本。以下命令需在对应的历史工程中运行。后续 `ee43794` 的冻结配置复跑见[审查记录](../docs/04_critical_audit_and_optimization_roadmap.md)。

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
- 2026-12-01 终审修复后二次回放使用同一份冻结配置、瘦身包与官方评测版本，两条序列使用同一个后端二进制。回放命令、源码差分、二进制、输入包及轨迹的 SHA-256 均见 [机器可读指标](./phase2_dataset_metrics.json)。
  - `config_sha256`：`aabe1edb12c8b958075156f16fde692fa0688c9368bb631ca92c0cb9fd6bceea`
  - `fastlio_mapping`：`b42acd3067b3e9ba1f8a938db0757516489716be3974b6650bfc6ffa2b32f75b`
  - `rtk_slam_backend_node`：`b3c605f5c1f5ddf1dce1b57c9989507bba951f6fa664451514ba648c946c47a2`
- 每次运行自动核验：全部输出轨迹时间戳严格递增、末帧距 bag 末端 `≤ 1 s`、离线输出帧率 `≥ 99%`、逐条 `rtk_decisions.csv` 时间戳与 bag 中全部 `/gnss/fix` **100% 一一对应**。

---

## 2. 定量评测汇总（官方 `eval/eval.py` 无 SE(3) 对齐全局 3D RMSE [m]）

### 2.1 `construction_seq1`（开发序列：室外、过渡、约 9 分钟无 RTK 室内，16/16 控制点，7,271/7,286 帧 = 99.8%）

| 方法 | Online RMSE [m] | Offline RMSE [m] | SE(3) RMSE [m] | Gap [%] | 匹配点 | 逐条 GNSS 决策与回环统计（总 7,413 条） |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Standalone RTK**（官方） | — | 12.005 | — | — | 16/16 | — |
| `lio_rtk_initialized`（RTK 起步定向后纯 LIO） | 0.374 | 0.374 | 0.212 | 43% | 16/16 | `rtk_disabled=1776 / quality_gate=5528 / loops=0` |
| `naive_rtk`（无杆臂、无 2/3 层门控、无回环） | 0.340 | 0.378 | 0.226 | 40% | 16/16 | `init=25 / track=1195 / quality_gate=5528 / loops=0` |
| *FAST-LIO-SAM（论文官方基线）* | *0.256* | *0.248* | *0.220* | *11%* | *16/16* | 论文发布结果 |
| **`proposed`（完整方案）** | **0.215** | **0.225** | **0.214** | **5%** | **16/16** | `init=25 / track=1143 / recap=5 / outlier_gate=43 / quality_gate=5528 / stationary=560 / loops=3` |
| `fix_only`（`use_float: false`） | 0.215 | 0.225 | 0.214 | 5% | 16/16 | 与 `proposed` 的决策计数一致，RMSE 四舍五入到毫米后相同 |

- **分环境离线 RMSE（`proposed`）**为室外 `0.035 m`（3 点）、过渡 `0.119 m`（2 点）、室内 `0.266 m`（11 点）。最大单点误差发生在室内 `MS0004`，在线 `0.692 m`，离线 `0.707 m`。

### 2.2 `stadtgarten_seq1`（冻结参数独立验收序列，26.7 分钟公园树冠与城峡环路，36/36 控制点，15,784/15,795 帧 = 99.93%）

| 方法 | Online RMSE [m] | Offline RMSE [m] | SE(3) RMSE [m] | Gap [%] | 匹配点 | 逐条 GNSS 决策与回环统计（总 16,028 条） |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Standalone RTK**（官方） | — | 13.975 | — | — | 36/36 | — |
| `naive_rtk`（无杆臂、无 2/3 层门控、无回环） | 0.896 | 2.744 | 2.660 | 3% | 36/36 | `init=27 / track=6118 / quality_gate=7308 / loops=0` |
| `lio_rtk_initialized`（RTK 起步定向后纯 LIO） | 0.788 | 0.788 | 0.457 | 42% | 36/36 | `rtk_disabled=8608 / quality_gate=7308 / loops=0` |
| *FAST-LIO-SAM（论文官方基线）* | *0.162* | *0.068* | *0.065* | *4%* | *在线 36/36，离线 35/36* | 论文发布轨迹（离线少控制点 `4300`） |
| **`proposed`（完整方案，冻结配置）** | **0.249** | **0.082** | **0.078** | **5%** | **36/36** | `init=27 / track=5676 / recap=54(17次) / outlier_gate=751 / quality_gate=7308 / stationary=2100 / loops=6` |
| `fix_only`（`use_float: false`） | 0.249 | 0.082 | 0.078 | 5% | 36/36 | `quality_gate=7400 (+92)` / `outlier_gate=660 (-91)` / `track=5675 (-1)` |

- 在 `FAST-LIO-SAM` 离线匹配的同一 35 点上，`proposed` 离线 RMSE 为 **`0.083 m`**。全 36 点中，最大单点误差为在线 `0.690 m @ TS016` 和离线 `0.281 m @ TS001`。

---

## 3. 验收门禁与关键工程结论

1. 两条公开序列的无 SE(3) 对齐离线全局 RMSE 为 **`0.225 m`** 和 **`0.082 m`**，较各自 RTK 起步纯 LIO 降低约 **40%** 和 **90%**，较 Standalone RTK 低约 **53 倍**和 **171 倍**。在线、离线均覆盖 **16/16 与 36/36** 个独立控制点。
2. `stadtgarten_seq1` 中，`naive_rtk` 的离线 RMSE 为 `2.744 m`，RTK 起步纯 LIO 为 `0.788 m`。完整方案记录 **751 条 `outlier_gate` 拒绝**和 **17 次重捕获**，离线 RMSE 为 `0.082 m`。逐条拒绝来自系统判决，公开包提供的是离散控制点，局部逐帧跳变和失锁位移漂移在 [Phase 3](https://github.com/luyorke/RTK_SLAM/blob/3a962ea0e6cc2504945db900694e77c916c2858a/results/phase3_sim_benchmark.md) 以连续真值核验。
3. 两条 bag 的 `/gnss/fix` 只有 `status=0` 和 `status=-1`。`construction_seq1` 的 `proposed` 与 `fix_only` 具有相同决策计数。`stadtgarten_seq1` 有 92 条 `status=0` 观测通过协方差分级进入 Float 分支，其中 91 条被门控拒绝、1 条入图。两种模式在线与离线 RMSE 差均小于 `0.2 mm`。显式 Float/Single 的对照见 [Phase 3 足式结果](https://github.com/luyorke/RTK_SLAM/blob/3a962ea0e6cc2504945db900694e77c916c2858a/results/phase3_sim_benchmark.md)。
4. `construction_seq1` 上两种方案同评 16 点，本方案离线 `0.225 m`，FAST-LIO-SAM 为 `0.248 m`。`stadtgarten_seq1` 上同评 36 点的在线结果为 `0.249 m` 和 `0.162 m`，同评 35 点的离线结果为 `0.083 m` 和 `0.068 m`。
