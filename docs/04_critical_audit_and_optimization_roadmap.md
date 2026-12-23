# RTK-SLAM 项目深度批判性审查与优化演进路线图

> 本页记录 `ee43794` 的算法复跑和此前的仿真工作。已从主分支移除的仿真代码与配置链接到当时的版本。`data/` 为本地实验目录，未随仓库发布。

## 本轮执行记录

按项目负责人的要求优先修复实证缺陷和打通仿真。下文保留 `3a962ea` 基线的审查建议。以下记录对应本轮实际实现与证据。

| 工作包 | 本轮交付与边界 |
| :--- | :--- |
| WP-1 | 回环候选增加关键帧间隔和行程筛选。GICP 与点云变换在图互斥锁外运行，图更新串行。点云按关键帧匹配后再解码。修复 FAST-LIO 日志数组越界和 `/path` 无限增长。集成测试复现了 NaN 里程计污染导出，现已过滤。仍缺有完整输入可复现的 iSAM2 数值崩溃样本及长时驻留数据。 |
| WP-2 | 新增可选 `preprocess.imu_init_static_duration_s`，按 IMU 时间戳及加速度方差、陀螺 RMS 判断静止。四轮闭环实测使用 `1.0 s`。保留其他场景的原启动策略；几何退化及冲击模型待有判别实验再引入。 |
| WP-3 | 通过相邻优化关键帧融合导出的稠密位姿。启动全样本拟合失败时，尝试两点空间共识，按内点精化并剔除启动离群观测。25% 离群单测通过，ROS 节点首个 Fix 偏置 2 m 的验证共核对 17 条决策，首条记为 `init_outlier`，末点换回地理坐标后与预期一致。现有 LIO 发布的是绝对位姿边缘协方差，构造相邻因子还需要两帧互协方差或独立的相对不确定度估计。 |
| WP-4 | 用真实 `RecaptureManager` 分别复现了两条边界。40 m 失锁后连续 `1.5 m` 偏置的第五条 Fix 触发接受，随后的 20 条真实 Fix 均拒绝；300 m 失锁叠加 18 m 漂移时 15 条真实 Fix 均拒绝。固定偏置会在差分中消失，局部几何一致只支持轨迹形状，无法单独证明哪一条是全局真值。无额外信息时保留既有绝对门槛，记录残留风险。 |
| WP-5 | 已增加 [隧道出口剧本](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/configs/sim_degrader_recapture.yaml)。用真值与固定随机种子替换四轮归档包副本的 864 条 GNSS 内容，保留原时间戳、点云和 IMU。42 条出口假 Fix 有 36 条接受、6 条跳过。偏置结束后 120 条真 Fix 被粗差门控，重新接受的首条真 Fix 时间戳比末条假 Fix 晚 `24.6 s`。在线与离线全局 RMSE 为 `0.669 m` 和 `0.651 m`，压力用例明确未达标。其他退化模型保留作后续独立实验。 |
| WP-6 | 新增 `pose_source:=slam_tf`，直接使用 REP-105 TF，`odom` 起步至最多 3.5 m 后等待 `map`。首趟 Gazebo 四轮巡航完成 9/9，巡航节点只订阅 `/clock`、`/tf` 和 `/tf_static`。各航点在控制器记录的到达时刻前后 2 s 内进入 `0.60 m` 真值半径，最大最近距离 `0.413 m`，切换时最大距离 `0.716 m`。在线与离线全局 RMSE 为 `0.0545 m` 和 `0.0124 m`。终版复跑到 8/9，在西北角长时间转向未切入最后一段，随后转入人工诊断。两次实跑支持 SLAM 驱动可行性，完整巡航的重复性仍待验证。 |

四轮实跑的 `config.yaml`、真值、轨迹及节点接口记录保留在 `data/validation_audit/wheeled_proxy_live/` 和 `data/validation_audit/wheeled_proxy_live_final/`。终版转向期间 TF 持续更新，`/cmd_vel` 给出 `0.7 rad/s`，车体在一段时间内几乎不转。停巡航后同一底盘以该角速度单独指令在 3 s 内转了 `0.445 rad`，叠加 `0.15 m/s` 时转了 `0.570 rad`。两次短测的起始位姿不同，数据用于定位现象。复现时按 [Phase 3 启动命令](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/results/phase3_sim_benchmark.md) 启动两个 ROS 2 launch，给 Gazebo 命令加入 `pose_source:=slam_tf`，仿真配置加入 `preprocess.imu_init_static_duration_s: 1.0`。专项剧本用 `degrader_config:=` 指定。真机、先验地图定位和足式坡控仍按已确认范围暂缓。

Go2 旧包以 2.0× 复跑，回环数从 28 降至 0，两次均匹配 6,081/6,081 条 RTK 时间戳且离线点云覆盖 12,155/12,159。阶段跑在线 RMSE `0.1352 m`、离线 `0.0168 m`，终版在 `data/validation_audit/champ_go2_final/` 分别为 `0.1380 m`、`0.0173 m`。旧基线分别为 `0.1353 m`、`0.0159 m`。这是同一路线的回放对照，范围止于坡口。终版数值未达到原文零回退条件。

冻结配置终版复跑使用 `ee43794` 的算法源码。施工序列在线 `0.2163 m`、离线 `0.2227 m`，覆盖 16/16 个控制点。Stadtgarten 在线 `0.2638 m`、离线 `0.1018 m`，覆盖 36/36 个控制点，离线较 `3a962ea` 的 `0.0820 m` 上升约 `0.020 m`。阶段跑使用同一图解重算，新插值和旧单侧导出在 Stadtgarten 分别为 `0.1040 m` 与 `0.1035 m`。这个对照支持将回归重点放在前端输入与求解链路，现有证据无法单独归因到某一项改动。冻结基准保留原归档，终版事实见 `data/validation_audit/final_public/` 的 manifest。

`ee43794` 构建通过四个 ROS 2 包。34 项独立测试均通过，含 6 个前端 GTest、15 个后端 GTest、1 个 ROS 2 集成测试、5 个退化器测试和 7 个数据工具测试。首个偏置 Fix 的 ROS 节点验证、巡航节点 SIGINT 退出和纯 TF 订阅也单独验证。

---

- **审查基线**：`main @ 3a962ea`（2026-12-01，30/30 独立测试通过；`construction_seq1` 离线 `0.225 m` / `stadtgarten_seq1` 离线 `0.082 m`；`wheeled_proxy` 离线 `0.0189 m` / `champ_go2` 离线 `0.0159 m`）
- **文档目的**：
  1. 诚实回答“当前平地仿真是否已无隐患”；
  2. 对标 2023–2026 年顶会/顶刊论文与工业级四足/自动驾驶定位落地方案，大胆质疑当前架构、算法、仿真与工程基础中的隐含假设；
  3. 输出一份**结构化、带精确代码锚点、可直接交由 Codex 分阶段执行**的优化与验证规格书（Work Packages `WP-1` ~ `WP-10`）。

> **给 Codex 的执行守则（强制约束）**：
> 1. **基线零回退**：每个工作包完成后，必须保持原有 30 项 + 新增 TDD 测试 100% 通过，且在冻结配置 [`configs/rtk_slam_dataset.yaml`](../configs/rtk_slam_dataset.yaml) 下不得劣化已归档的 Phase 2（`construction_seq1` 离线 `≤ 0.225 m`、`stadtgarten_seq1` 离线 `≤ 0.082 m`）与 Phase 3 指标（若某 WP 预期显著改善在线/离线指标，须保留复现 manifest 与对照表）。
> 2. **执行边界划分（遵循 [`PROJECT_RULES.md`](../PROJECT_RULES.md) §1.1）**：
>    - **`[Codex-Direct]`（`WP-1` ~ `WP-6`）**：属于既有架构内的缺陷修复、算法加固、观测增强与仿真保真度提升，不改变已批准的对外接口与核心定案，可直接按序号逐包 TDD 执行并逐包提交。
>    - **`[Need-Decision]`（`WP-7` ~ `WP-10`）**：涉及仿真引擎升级、先验地图定位模式、四足本体运动学融合、双天线/原始观测接入等高层架构扩展，**执行前须先与项目负责人确认第 5 节的对应选项**，再同步更新 [`PROGRESS.md`](../PROGRESS.md) 决策账本。
> 3. **工程纪律**：先写失败的复现/回归测试（RED），再做最小充分实现（GREEN），最后运行全量回归与性能/内存核验，并同步更新 `PROGRESS.md` 文件清单与变更日志。

---

## 1. 先给直接结论：当前仿真在平地上真的没问题了吗？

**结论：否。“平地离线回放能跑出 1.6 cm RMSE” ≠ “平地仿真已经没问题” ≠ “这套基础可以直接上真机”。**

在 `3a962ea` 的平地仿真与公开数据运行日志及源码中，我们已经挖出 **6 项即使在完全平坦的地面上也已经触发或随时引爆的真实缺陷**：

| 现象 / 隐患 | 在平地实测中的直接证据 | 为什么之前“没看出来” |
| :--- | :--- | :--- |
| **1. 无环开路疯狂触发 28 次“伪回环”，同步 GICP 锁死回调** | `data/champ_go2/fixed_runs/full_rtk_slam/backend.log`（本地实验日志，未入库） 在一条从未闭合的平地路径上添加了 **28 条伪回环**（`kf 6 <-> kf 13`、…、`kf 288 <-> kf 290`，相距仅 2 个关键帧 / 1 m），且每次都在持有 `mtx_` 的 `odomCallback` 中同步跑 30 次 GICP。 | `tryDetectLoopClosureLocked`（[`rtk_slam_backend_node.cpp:627-646`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp)）**只卡时间差（30 s），不卡路径里程差或拓扑索引差**。慢速行走或平地停车 30 s 必触发；只是因为平地静态盒子环境 GICP 恰好没配歪，才掩盖了协方差过度坍缩与实时卡顿。 |
| **2. GTSAM 奇异异常直接 `SIGABRT` 杀进程，无任何容错恢复** | 4.0× 负载下已实锤触发 `gtsam::IndeterminantLinearSystemException (Symbol x1017)`，节点以 `-6` 直接崩死，TF 断流且离线轨迹丢失。 | [`pose_graph_manager.cpp:110,140,183,227,263`](../ros2_ws/src/rtk_slam_backend/src/pose_graph_manager.cpp) 对 `isam_->update()` **零 `try/catch`**；2.0× 回放负载宽松时未触发。 |
| **3. 仿真巡航控制器靠“作弊真值”驱动，从未真正在平地闭环控狗** | [`patrol_waypoints.py:50`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/scripts/patrol_waypoints.py) 直接订阅 `/sim/ground_truth/odom` 计算 `/cmd_vel`，完全没有消费本系统输出的 `/rtk_slam/odom_global` 或 TF `map -> odom -> base_link`。 | 离线指标把开环感知当成了闭环可用；实际上起步前 3 m 无全球位姿、隧道出洞 `0.25–0.43 m` 瞬时阶跃（`max_gt_rel_jump_m`）、`/rtk_slam/odom_global` 全零协方差与全零速度，一旦接进真机 Nav2/巡航控制都会立刻暴露问题。 |
| **4. `FAST-LIO2` 标称“静置 2–3 s 重力对齐”，实测仅 0.05 s 就草率结束** | [`IMU_Processing.hpp:27,179-195,373-379`](../ros2_ws/src/FAST_LIO_ROS2/src/IMU_Processing.hpp) 中 `MAX_INI_COUNT = 10` 按**单条 IMU 消息**递增，200 Hz 下 **0.05 s（第 1 帧激光）**就结束初始化，且算出来的静止方差 `cov_acc/cov_gyr` 在第 378 行被直接丢弃覆盖，**零静止判据**。 | 仿真里机器人开局强制静止 3–10 s 且 IMU 只有极小理想白噪声；真机开机站立瞬间只要舵机微颤或人在搬动，重力向量与陀螺零偏当场算歪。 |
| **5. 在线与离线精度存在 3×–8.5× 鸿沟，且离线轨迹关键帧边界呈锯齿跳变** | `stadtgarten_seq1` 在线 `0.249 m` vs 离线 `0.082 m`（**3.0×**）；`champ_go2` 在线 `0.1353 m` vs 离线 `0.0159 m`（**8.5×**）；[`trajectory_exporter.cpp:110-118`](../ros2_ws/src/rtk_slam_backend/src/trajectory_exporter.cpp) 仅将稠密帧刚性挂在单个前序关键帧上，未跨 `[kf_i, kf_{i+1}]` 插值。 | 验收口径主要盯着离线 RMSE；实机运行吃的是**在线因果位姿**，而后端甚至把前端辛苦修好的 6×6 `pose.covariance` 完全扔掉不用，一律写死常数 `odom_sigma`。 |
| **6. 内存与数组无界增长，长时间平地巡检必然 OOM 或越界** | `isam_`、`full_graph_`、`kf_clouds_`、`dense_history_` 永不边缘化/淘汰；[`laserMapping.cpp:75,314,684`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp) 的 `s_plot11[scan_count]` 无越界检查且无条件写入，`/path` 无限增长。 | 仿真仅跑 3–20 分钟；真机 1–8 小时工业巡检必然撞上内存、iSAM2 耗时与缓冲区溢出墙。 |

---

## 2. 大胆质疑当前项目基础：五大底层范式挑战

如果目标不只是“跑通两段开源 bag 和一个校园 Gazebo 世界”，而是真正部署到 **云深处 M20（轮足混合）** 与 **宇树 Go2（12-DOF 足式）** 上在复杂园区/厂站长期稳定运行，必须直面并质疑当前方案（`docs/02_technical_design.md v1.1`）背后的五个根基假设。

### 质疑一：松耦合 PVT `NavSatFix` + 贪心二值门控，能否扛住真实城峡的“中等偏置假固定解”与“长失锁锁死”？

**当前基础假设**：RTK 接收机输出 `NavSatFix`（状态码 + 对角协方差），前端三层门控按“增量跳变 + 马氏距离 + 距离界重捕获（`drift_ratio * d_outage + drift_margin_m`）”做**一次性二值放行或拒绝**，放行后以凸 Huber 核写入 iSAM2。

**反例与数学漏洞（直接击穿当前防御）**：
1. **漏洞 A（子阈值整数模糊度错固定——“温水煮青蛙反杀真解”）**：
   - 在真实城市峡谷、树冠边缘、金属棚架下，u-blox F9P / Unicore UM982 / Bynav 等接收机最致命的不是 5 m 以上的离谱跳变，而是**整数模糊度错固定（False Integer Fix）**：锁定在错误整周数上，产生 **0.8–2.5 m 的稳定常偏置**，持续 10–60 s，且内部协方差仍报 `1–2 cm`（`STATUS_FIX`）。
   - 查看 [`recapture_manager.cpp:117-122`](../ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp)：假设机器人穿过 40 m 遮挡区（`d_outage = 40 m`），`max_plausible_drift = 0.06 * 40 + 0.50 = 2.90 m`。此时一个 **1.8 m 偏置的连续 5 帧假固定解**完全满足 `residual < 2.90 m` 且帧间与 LIO 一致！
   - 后果是灾难性的：5 帧假固定解以 `sigma = 0.02 m` 批量入图，**瞬间把全局地图拉歪 1.8 m**；更致命的是 [`recapture_manager.cpp:151`](../ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp) 调用 `seedAccepted()` 把基准锁定在了假固定解上——30 秒后**真正的厘米级固定解恢复时，因相对假固定解跳变 1.8 m > `jump_base_m (0.35 m)`，会被 Layer 2 当成粗差拒之门外！**
2. **漏洞 B（长室内/退化区漂移超界——“永久锁死拒收真解”）**：
   - 反向看，若机器人在大型室内厂房/地下车库巡检 15 分钟走了 `300 m`，一旦局部 LIO 出现 2° 航向漂移（约 `10–20 m` 位置偏移）或发生走廊打滑，出洞后真实 LIO 漂移量超过 `drift_ratio * d_outage + drift_margin_m`，系统将**永远拒绝此后所有真实 RTK 固定解**，彻底丧失全球重捕获能力。
3. **漏洞 C（`relativeIncrementError` 依赖陈旧航向 + 首帧污染原点）**：
   - [`recapture_manager.cpp:25`](../ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp) 用失锁前已漂移的 `T_map_odom.rotation()` 旋转 LIO 增量去对比 RTK 增量；长隧道航向漂移 5–10° 后，正常重捕获增量会被误判为跳变。
   - [`rtk_slam_backend_node.cpp:376`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) 收到**第一条** `kFix` 就永久锁定 `geo_.setOrigin()`，若开机首帧恰好是多径错固定，整场任务的 `enu_origin.json` 永久偏移。
   - [`global_initializer.cpp:63-99`](../ros2_ws/src/rtk_slam_backend/src/global_initializer.cpp) 使用非鲁棒 L2 Procrustes，起步窗口混入 1 帧多径即可让初始化一直失败，直到 8 m 后该帧滑出窗口。
4. **漏洞 D（丢弃了 GNSS 最抗跳变的观测量）**：
   - 标准 `NavSatFix` 丢弃了**卫星数、PDOP、差分龄期（`diff_age`）、AR Ratio、多普勒 3D 速度（精度 1–3 cm/s，完全不受整周模糊度跳变影响！）**以及**原始伪距/载波相位**。

**文献与工程对标**：
- **GNC（Graduated Non-Convexity, Yang et al., IEEE RA-L 2020，GTSAM 原生支持 `GncOptimizer`）** 与 **Switchable Constraints / DCS（Sünderhauf & Protzel; Agarwal et al.）** / **两阶段与多假说 FGO（2024–2025）**：不再在图外做不可逆的贪心二值判决，而是允许对重捕获批次附带可切换/截断鲁棒权重，当后续更长开阔段观测或 LiDAR 回环与旧重捕获冲突时可**自动回滚修正假固定解**。
- **GICI-LIB（Chi et al., IEEE RA-L 2023）** 与 **GraphGNSSLib（Wen et al.）**：将 GNSS 多普勒速度、伪距、双差载波相位与 IMU/LiDAR 在因子图中紧耦合；即使城峡内只剩 2–3 颗可见星（PVT 完全无法出解），仍能提供有效的径向几何约束与速度约束。

---

### 质疑二：把 Go2 与轮足 M20 当成“会飘的刚体盒子”，忽略四足本体动力学与退化物理，能落地吗？

**当前基础假设**：`FAST-LIO2`（纯 LiDAR + IMU）作为唯一局部里程计，完全不使用关节编码器、足端接触、轮速里程计，不做 LiDAR 几何退化检测，不做 IMU 冲击/饱和防护，只输出 10 Hz `odom -> base_link`。

**为什么在真实四足上会出大事**：
1. **仿真世界“作弊”掩盖了 LiDAR 几何退化**：
   - 翻开 [`worlds/rtk_4zone_campus.world:90`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/worlds/rtk_4zone_campus.world)，白纸黑字写着 `<!-- Interior structural ribs every 6 m to prevent longitudinal LiDAR degeneracy -->`！现实中的地下管廊、长直平滑走廊、跨河大桥、开阔草坪/广场**不会每隔 6 米长出立柱帮 LiDAR 兜底**。
   - 查看 [`laserMapping.cpp:689-806`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp)：`h_share_model` 对雅可比 $H^T H$ **零特征值/局部可定位性分析**，一旦进入退化隧道，IEKF 会沿着无约束轴悄无声息滑移数米，同时对外汇报 `1 cm` 级别的虚假低协方差！
   - 对标 **X-ICP（Tuna et al., IEEE T-RO 2024, ETH RSL / ANYbotics）**：在点云配准内部做 6-DoF 分方向局部可定位性（localizability）分类，仅允许在几何可观方向施加 LiDAR 约束，退化方向交由 IMU + 本体运动学或 RTK 兜底。
2. **四足高冲击振动与 IMU 饱和未被建模与防护**：
   - 真机 Go2 小跑/上下台阶、M20 过减速带时，高频足底撞击会直接让 Livox Mid-360 内置 MEMS IMU（量程常为 $\pm 8g/\pm 16g$）瞬间削顶饱和或引发高频谐振，破坏点云去畸变与 ESKF 预测（参见 **Point-LIO, He et al. 2023** 与 2025 **Adaptive-LIO** 文献结论）。
   - 当前 [`IMU_Processing.hpp`](../ros2_ws/src/FAST_LIO_ROS2/src/IMU_Processing.hpp) 无加速度/角速度饱和检测、无冲击自适应噪声放大、无静止 ZUPT 零速约束，甚至 `MAX_INI_COUNT = 10` 让静止初始化退化成 0.05 s 盲取均值。
3. **完全浪费了四足/轮足最可靠的本体传感器（Proprioception）**：
   - Go2 自带 12 路高频关节编码器 + 足端力/接触状态，云深处 M20 更有 **轮足混合驱动的轮速编码器 + 关节运动学**！
   - 对标 **Leg-KILO（Ou et al., IEEE RA-L 2024）**、**Pronto（ETH RSL, ANYmal 标配）**、**CompSLAM（ETH CERBERUS, DARPA SubT 冠军）**：在 LiDAR 几何退化（长直管廊/浓烟/雨雾）且 RTK 失锁的“双重盲区”里，**腿部运动学/轮速里程计 + 足端接触约束 + ZUPT** 是防止发散的唯一救命稻草。连我们自己的 [`sim_quadruped.launch.py:33`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/launch/sim_quadruped.launch.py) 都把 `"publish_foot_contacts": False` 显式关掉了！
4. **低安装高度带来的自遮挡与动态物体污染**：
   - 四足雷达离地仅 `0.35–0.55 m`，腿部、背负电池/RTK 杆、行人与车辆近距穿行极易打入近场点云；目前仅有球形 `blind` 裁切（无机身 3D CropBox），且没有任何动态点云剔除机制（对标 **DUFOMap, IEEE RA-L 2024** / **BeautyMap, 2024**），动态行人会被永久烤进 `ikd-Tree` 与关键帧子图里破坏回环与地图。
5. **10 Hz 里程计满足不了实机高频控狗**：
   - 真机 MPC/WBC 与高速 Nav2 局部规划需要 100–200 Hz 连续无跳变 `odom -> base_link`（当前仅 10 Hz，存在 `50–100 ms` 阶梯滞后）。

---

### 质疑三：只有“从零建图模式（Mapping-Only）”，真机每天巡检都要重头建图并撑爆内存吗？

**当前基础假设**：每次启动从空白 `PoseGraphManager` 开始建图，走 3 m 才能初始化，所有关键帧点云与全图因子永久常驻内存，关机时批量 LM 导出 `traj_offline.txt`。

**工业落地的真实形态（对标 Autoware Universe / ANYmal / Unitree B2-Go2 行业版 / GLIM / FAST-LIO-Localization）**：
1. **95% 的真机运行时间是“先验地图定位模式（Localization Mode）”，而非“在线建图模式（Mapping Mode）”**：
   - 真实巡检流程是：**Session 1（建图 + 动态滤除 + 离线精化 + 持久化保存 geo-referenced PCD 地图、位姿图、固定 `enu_origin.json` 与 3D 地点描述子）** $\rightarrow$ **Session 2..N（加载固定先验地图与原点，上电秒级重定位，在地图内以恒定 $O(1)$ 内存运行定位 + 巡航）**。
   - 若真机停在室内充电桩/车库里开机，没有先验地图重定位（**STD, ICRA 2023 / BTC, IEEE T-RO 2024**），当前系统要求“先在开阔天空直行 3 m 拿 RTK 固定解”才能初始化——**机器人甚至出不了室内充电间！**
2. **长时运行必须采用定长滑窗边缘化（Fixed-Lag Smoother）而非无限膨胀全图**：
   - 当前 [`pose_graph_manager.cpp`](../ros2_ws/src/rtk_slam_backend/src/pose_graph_manager.cpp) 的 `isam_` 与 `kf_clouds_` 永不释放。参考 **GLIM（Koide et al., 2024）** 与 GTSAM 原生 **`IncrementalFixedLagSmoother`**，在线实时后端应只维护有界滑动窗口（或分层子图），内存与每帧更新延迟严格 $O(1)$ 上界；离线建图精化才读取落盘关键帧做全量 LM / HBA（Hierarchical Bundle Adjustment）。

---

### 质疑四：仿真保真度鸿沟——为什么“平地仿真 1.6 cm”正在制造危险的假信心？

把当前的 Gazebo 仿真逐层拆开，会发现它距离真实四足外场有 **七重失真**：

| 维度 | 当前仿真实现 | 真实 M20 / Go2 外场现实 | 导致的假信心风险 |
| :--- | :--- | :--- | :--- |
| **物理引擎与运动控制** | EOL 的 Gazebo Classic 11 + CHAMP 开环运动学小跑 | 强化学习（RL）或 MPC/WBC 闭环力控（Go2 爬 30° 台阶，M20 爬 45° 坡） | 连 8° 平缓坡道都上不去，无法验证真实大俯仰/横滚、打滑、冲击与上下台阶 |
| **LiDAR 扫描模型** | 瞬时快照（`deskew_enable: false`），固定高斯测距噪声 `1 cm`，无遮挡无动态 | 100 ms 连续扫描畸变、高动态晃动、玻璃/雨雾/草丛杂点、行人车辆、机身自遮挡 | 仿真完全没测过四足高动态步态下的点云去畸变与动态物体抗扰 |
| **IMU 噪声模型** | 纯白噪声（`0.01 m/s²`, `0.0005 rad/s`），零零偏、零随机游走、零冲击 | 温度零偏漂移、高频足底撞击尖峰、偶发饱和、时钟抖动 | 掩盖了 `IMU_init` 0.05 s 缺陷与 ESKF 冲击发散风险 |
| **隧道/走廊几何** | 人工每隔 6 m 摆放结构肋条防退化（`world:90`） | 真实隧道/长廊/桥面高度纵向对称退化 | 掩盖了前端完全缺乏退化检测（X-ICP）的致命短板 |
| **RTK 退化模型** | 静态 3D 矩形框 + 独立白噪声 + 恒定 `[5,0,0]` 大偏置 | 时间相关 AR(1) 慢漂、0.8–2.5 m 错固定、50–250 ms 延迟、起步阶段多径 | 没测过最难防的“子阈值假固定解”与“时间同步偏移” |
| **导航控制闭环** | `patrol_waypoints.py:50` 直接读 `/sim/ground_truth/odom` 开车 | 必须由 SLAM 的 TF + `/rtk_slam/odom_global` 实时驱动控制器 | 从未测过重捕获 `0.25–0.43 m` 跳变与起步未初始化对控制闭环的影响 |
| **运行负载测试** | 2.0× 离线 bag 回放（4.0× 即因算力争抢发散/崩溃） | 机载边缘计算平台（Orin NX / NUC）上与规划/感知/运控并发抢核 | 缺少实时延迟 P99、丢帧率、内存曲线与过载降级压测 |

**无 NVIDIA 独显主机（Ryzen 7 5700U）上真正可落地的四足仿真破局思路**：
- 不必强上吃重独显的 Isaac Sim！**MuJoCo（CPU 物理极快且接触稳定）+ 开源预训练 ONNX RL 策略**（如 `unitree_mujoco` / `unitree_rl_gym` 或 DeepRobotics 开源 M20 MJCF 模型）在纯 CPU 上可轻松超过 100 Hz 实时跑完 15°–30° 斜坡、台阶与乱石地形，并输出真实关节角、足端接触力、高冲击 IMU 与深度/射线点云到 ROS 2；
- 或者若希望完全留在 ROS 2 + Gazebo 生态内，也应将 `champ_base` 替换为轻量 **CPU ONNX RL 步态控制器节点**（输入 IMU + `/joint_states` + `/cmd_vel`，输出 12 路关节位置目标给 `ros2_control`），从根源彻底告别 CHAMP 坡口停滞。

---

### 质疑五：工程与部署体系缺口——从“科研脚本”到“7×24 工业级节点”

1. **零异常防护与健康状态机**：无 `/diagnostics`（`diagnostic_msgs/DiagnosticStatus`）和 `/rtk_slam/status` 状态输出（`UNINITIALIZED / TRACKING_RTK / LIO_ONLY / DEGRADED / RECAPTURING / FAULT`），下游无法触发安全停车或降速。
2. **全局里程计消息信息残缺**：[`rtk_slam_backend_node.cpp:747-760`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) 发布的 `/rtk_slam/odom_global` 协方差矩阵全零、速度 `twist` 全零；且 `tf_slew_alpha` 采用无时间步归一化的固定指数插值（频率变化时平滑时间常数跟着变，且无最大单步位移限幅）。
3. **无在线外参/时延标定与自检工具**：`lever_arm_imu` 与 `time_offset_gnss` 完全靠静态手填 YAML。云深处 M20 轮足跑 `3 m/s` 时，`30 ms` GNSS 未补偿延迟就是 `9 cm` 沿轨系统误差；缺乏基于回放自动估计 `time_offset_gnss` 与校验 `lever_arm_imu` 符号/幅值的离线标定脚本。
4. **前端与后端算力浪费**：[`rtk_slam_backend_node.cpp:249-263`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) 对**每一帧** 10 Hz 全量 `/lio/cloud_body` 都执行 `pcl::fromROSMsg` + `VoxelGrid`，即使 90% 的帧不是关键帧随后就被直接丢弃！

---

## 3. 代码级全量缺陷与隐患台账（基线 `3a962ea`）

| 编号 | 级别 | 位置（精确文件与行号） | 缺陷/隐患描述 | 实测/复现后果 | 归属 WP |
| :--- | :---: | :--- | :--- | :--- | :---: |
| **F-01** | **P0** | [`rtk_slam_backend_node.cpp:627-709`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) | 回环检测仅过滤 `dt >= loop_min_time_diff_`（无路径长度/拓扑间距门控），且在持锁 `mtx_` 的 `odomCallback`/`cloudCallback` 中同步执行 30 次 GICP | `champ_go2` 无环路径误加 **28 条伪回环**（最窄 `kf 288 <-> kf 290`），阻塞实时回调并导致协方差过自信坍缩 | `WP-1` |
| **F-02** | **P0** | [`pose_graph_manager.cpp:110,140,183,227,263,298`](../ros2_ws/src/rtk_slam_backend/src/pose_graph_manager.cpp) | 所有 `isam_->update()` 与 LM 求解均无异常捕获与回滚隔离；同时 `isam_` / `full_graph_` / `kf_clouds_` / `dense_history_` 永不释放 | 已实锤 `IndeterminantLinearSystemException` 直接 `SIGABRT` 崩死进程；长时巡检内存与更新延迟无界增长 | `WP-1` |
| **F-03** | **P0** | [`pose_graph_manager.cpp:23-28,103,136`](../ros2_ws/src/rtk_slam_backend/src/pose_graph_manager.cpp) & [`rtk_slam_backend_node.cpp:283-318`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) | 完全忽略 `FAST-LIO2` 已发布的 6×6 `odom.pose.covariance`，对所有关键帧边写死常数 `odom_sigma`；且未随步长/退化度缩放 | 在线 RMSE 显著逊于离线（`stadtgarten` `0.249` vs `0.082 m`；`champ_go2` `0.1353` vs `0.0159 m`），退化段仍给 LIO 边过高权重 | `WP-3`, `WP-2` |
| **F-04** | **P0** | [`rtk_slam_backend_node.cpp:371-385`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) & [`global_initializer.cpp:41-105`](../ros2_ws/src/rtk_slam_backend/src/global_initializer.cpp) | `geo_.setOrigin` 盲信首条 `kFix`；`GlobalInitializer` 采用非鲁棒 L2 Procrustes | 开机首帧多径永久污染 `enu_origin.json`；起步 3 m 窗口混入单条粗差即卡死初始化长达 8 m | `WP-3` |
| **F-05** | **P0** | [`IMU_Processing.hpp:27,179-195,373-379`](../ros2_ws/src/FAST_LIO_ROS2/src/IMU_Processing.hpp) & [`laserMapping.cpp:689-806`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp) | `MAX_INI_COUNT=10` 仅用 0.05 s 初始化且丢弃静止方差检查；前端零几何退化检测（$H^T H$ 特征值）、零 IMU 饱和/冲击检测、零机身 CropBox | 开机微颤导致重力/零偏永久歪斜；真平滑隧道/走廊/草坪必纵向滑移；足底高冲击易致前端发散 | `WP-2` |
| **F-06** | **P0** | [`recapture_manager.cpp:15-27,111-153`](../ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp) | 重捕获线性漂移界既会被 0.8–2.5 m **子阈值假固定解**击穿并反向封杀后续真解，又会在长室内大漂移后**永久锁死**；且 `relativeIncrementError` 依赖已漂移的 `T_map_odom.rotation()` | 真实城峡/树冠/长室内切换时出现不可逆全局拉歪或永久失锁 | `WP-4` |
| **F-07** | **P1** | [`trajectory_exporter.cpp:106-120`](../ros2_ws/src/rtk_slam_backend/src/trajectory_exporter.cpp) | 离线稠密轨迹仅绑定单侧 `parent_kf_id`，未在相邻优化关键帧间做误差连续插值 | 离线轨迹在回环/重捕获关键帧边界出现锯齿阶跃 | `WP-3` |
| **F-08** | **P1** | [`rtk_slam_backend_node.cpp:718-762`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) | `/rtk_slam/odom_global` 协方差与速度全零；`tf_slew_alpha` 未按 `dt` 归一化且无单步速率上限；缺少 `/diagnostics` 健康状态发布 | 下游 Nav2/安全监控无法感知定位精度与退化态；重捕获瞬间产生 `0.25–0.43 m` 位置跳变 | `WP-4` |
| **F-09** | **P1** | [`rtk_sim_degrader/degrader_core.py:118-173`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/rtk_sim_degrader/rtk_sim_degrader/degrader_core.py) & [`worlds/rtk_4zone_campus.world:90`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/worlds/rtk_4zone_campus.world) & [`urdf/rtk_rig.xacro:77-145`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/urdf/rtk_rig.xacro) | RTK 仿真缺时间相关慢漂/子阈值假固定/时延/起步多径；隧道加了防退化肋条；IMU 无零偏游走与冲击 | 仿真过于“温室化”，无法检验真机核心失效模式 | `WP-5` |
| **F-10** | **P1** | [`patrol_waypoints.py:50`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/scripts/patrol_waypoints.py) | 仿真巡航控制器订阅真值 `/sim/ground_truth/odom` 而非本系统 SLAM 输出 | 感知-控制闭环零验证 | `WP-6` |
| **F-11** | **P1** | 全系统（无对应模块） | 缺乏先验地图持久化与**定位模式（Localization Mode）**、动态物体剔除与无 GNSS 3D 地点识别重定位 | 无法支撑真机日常重复巡检与室内冷启动 | `WP-8` |
| **F-12** | **P1** | 全系统 + [`sim_quadruped.launch.py:33`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/ros2_ws/src/quadruped_sim_bringup/launch/sim_quadruped.launch.py) | 零四足本体运动学/接触/轮速融合；零 100–200 Hz IMU 前向预测里程计；CHAMP 无法爬 8° 坡 | 退化+失锁双重盲区无兜底；无法满足实机高速控狗与复杂地形仿真 | `WP-7`, `WP-9` |
| **F-13** | **P2** | [`laserMapping.cpp:75,314,356,684`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp) | `s_plot11[scan_count]` 无 `runtime_pos_log` 守卫与 `< MAXN` 边界检查；`/path` 无限 `push_back` | 长时间运行数组越界写坏内存、`/path` 带宽线性膨胀 | `WP-1` |
| **F-14** | **P2** | [`rtk_slam_backend_node.cpp:249-279`](../ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp) | `cloudCallback` 对非关键帧点云也无条件执行 `pcl::fromROSMsg` + `VoxelGrid`，随后丢弃 | 白费 80–90% 点云反序列化与体素化 CPU，机载平台易引发丢帧 | `WP-1` |

---

## 4. 面向 Codex 的可执行优化路线图（Work Packages）

> **执行建议顺序**：先顺序执行第一批（`WP-1` $\rightarrow$ `WP-2` $\rightarrow$ `WP-3` $\rightarrow$ `WP-4`）和第二批（`WP-5` $\rightarrow$ `WP-6`），每完成一个 WP 运行全量测试与回归核验并独立 commit；`WP-7` ~ `WP-10` 需项目负责人拍板第 5 节决策后再启动。

---

### WP-1 `[Codex-Direct]`：后端防崩、回环拓扑门控与异步化、有界内存与缓冲区安全（修 F-01, F-02, F-13, F-14）

- **核心目标**：根除 `champ_go2` 28 次伪回环、杜绝 GTSAM 异常杀进程、消除 `odomCallback` 内同步 GICP 阻塞、消除长时运行内存/数组越界隐患。
- **涉及文件**：
  - `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/pose_graph_manager.hpp` & `src/pose_graph_manager.cpp`
  - `ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp`
  - `ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp`
  - `configs/sim_quadruped.yaml`（注意：**严禁修改**冻结的 `configs/rtk_slam_dataset.yaml`，新参数通过代码默认值生效）
  - 新增/扩充测试：`test_pose_graph_and_export.cpp`、`test_backend_node.py`
- **具体改造规格**：
  1. **回环拓扑与里程双门控**：
     - 在 `KeyframeRecord` 中记录 `cumulative_dist_m`；新增参数 `loop.min_travel_dist_m`（默认 `20.0 m`）与 `loop.min_kf_gap`（默认 `25`）。
     - 候选帧 `i` 必须**同时**满足 `cur_stamp - kf[i].stamp >= loop_min_time_diff_`、`cur_kf - i >= loop_min_kf_gap_`、`kf[cur_kf].cumulative_dist_m - kf[i].cumulative_dist_m >= loop_min_travel_dist_m_`，彻底消灭慢速/停车伪回环。
  2. **异步非阻塞回环线程 + 几何退化校验**：
     - 将 GICP 配准从 `odomCallback`/`cloudCallback` 中剥离至独立的 `loop_cb_group_`（或单 worker 线程队列，仅保留最新待检请求防止积压）；加锁仅用于快照 `cur_cloud` + 候选子图，锁外执行 GICP 与对应点法向主方向特征值检查（退化走廊禁止加回环），再重新加锁写入 `addLoopFactor`。
  3. **GTSAM 异常隔离与状态回滚**：
     - 在 `PoseGraphManager` 所有 `isam_->update()` / `optimizeOfflineBatch()` 调用处包 `try/catch (const gtsam::IndeterminantLinearSystemException&)` 与 `std::exception`；捕获异常时拒绝本次非法因子（或回退到仅保留最近正常 `isam_` 快照/重建滑窗），打印错误日志并递增 `stat_graph_faults_`，**绝不允许节点崩溃**。
  4. **按需点云反序列化与有界滑窗选项**：
     - `cloudCallback` 先存轻量 `PointCloud2::ConstSharedPtr` 原始指针至 `pending_raw_clouds_`（上限 30 帧），**仅当该时间戳匹配到关键帧**（`odomCallback` 命中或 `waiting_kf_clouds_` 命中）时才在锁外执行 `pcl::fromROSMsg` + `VoxelGrid`，减少 ~85% 无用 CPU。
     - 增加参数 `backend.online_window_keyframes`（默认 `0` 保持全图兼容既有回放；真机/长时巡检设如 `400` 时启用 `gtsam::IncrementalFixedLagSmoother` 或淘汰最老 `kf_clouds_` 内存，限制驻留 RAM 上界）。
  5. **`FAST_LIO_ROS2` 缓冲区安全**：
     - [`laserMapping.cpp:314,356,1130`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp) 将所有 `s_plot*` / `T1` 写入严格置于 `if (runtime_pos_log && time_log_counter < MAXN && scan_count < MAXN)` 内；为 `path.poses` 增加上限（如 2000 点环形裁剪）。
- **验收标准（Codex 必跑）**：
  - 新增单测：`PseudoLoopBlockedOnSlowOpenPath`（模拟 `0.1 m/s` 行走 120 s，确认触发回环数为 `0`）、`IndeterminantSystemDoesNotCrashNode`（注入退化/病态因子，确认不抛未捕获异常且后续里程计继续发布）。
  - 复跑 `champ_go2`（2.0×）：确认无环路径 `loops == 0`（从 28 降至 0），RMSE 不劣化，且离线/在线指标与决策守恒全通过；复跑 `construction_seq1`（仍能检出真实回环）与 `stadtgarten_seq1` 确认回环数与 RMSE 不劣化。

---

### WP-2 `[Codex-Direct]`：前端 `FAST-LIO2` 四足化加固——真静止初始化、几何退化感知与机身/冲击防护（修 F-05）

- **核心目标**：修复 0.05 s 伪静止初始化，为 `FAST-LIO2` 引入轻量 **X-ICP 启发式退化检测**、IMU 饱和/冲击自适应保护与机身 3D CropBox 裁切。
- **涉及文件**：
  - `ros2_ws/src/FAST_LIO_ROS2/src/IMU_Processing.hpp`
  - `ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp`
  - `ros2_ws/src/FAST_LIO_ROS2/src/preprocess.cpp` & `src/preprocess.h`
  - `ros2_ws/src/FAST_LIO_ROS2/include/fast_lio_utils.hpp`
  - `ros2_ws/src/FAST_LIO_ROS2/test/test_gravity_and_preprocess.cpp`
- **具体改造规格**：
  1. **基于时长与方差的真实静止重力对齐初始化**：
     - 将 `MAX_INI_COUNT = 10` 改为可配置参数 `preprocess.imu_init_duration_s`（默认 `1.5 s`；兼容短包可设下限 `min_samples = 50`）+ 静止方差门控（加速度模长标准差 `< 0.35 m/s²`、角速度模长标准差 `< 0.08 rad/s`）；若开机时机器人正在抖动/行走，滑窗重置直到真正平稳或超时降级告警，避免错误重力与零偏锁死整场任务。
  2. **IMU 冲击/饱和检测与自适应过程噪声**：
     - 在 `UndistortPcl` 积分循环中，检测 `|acc| > acc_shock_thresh`（默认 `35 m/s²`）或 `|gyro| > gyro_shock_thresh`（默认 `8 rad/s`）及相邻帧削顶平台；触发时对该步瞬时放大 `Q` 的 `cov_acc`/`cov_gyr`（例如 10×），防止四足着地硬冲击把 IEKF 预测拉飞。
  3. **X-ICP 启发式 6-DoF 几何退化检测与真实协方差导出**：
     - 在 `h_share_model`（[`laserMapping.cpp:772-805`](../ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp)）构造出 $H_{6} = [H_{\text{pos}}, H_{\text{rot}}]$ 后，计算平移 $3\times 3$ 信息阵 $H_p^T H_p$ 与旋转 $3\times 3$ 信息阵 $H_r^T H_r$ 的最小特征值 $\lambda_{\min,p}, \lambda_{\min,r}$ 及条件数。
     - 当 $\lambda_{\min,p} < \tau_{\text{deg}}$（如走廊纵向无特征）时：
       1. 在退化特征向量方向阻尼/投影 LiDAR 创新量（或自适应增大该方向观测噪声），避免走廊纵向飘移；
       2. 将退化方向方差如实放大并写入 `odomAftMapped.pose.covariance`（配合 WP-3 传给后端），同时发布 `/lio/degeneracy_metrics`（最小特征值、有效点数、是否退化）。
  4. **机身 3D Self-Filter CropBox**：
     - 在 `preprocess.cpp` 增加可选长方体裁剪参数 `preprocess.body_box_min / max`（默认禁用以兼容冻结配置），用于真机剔除四足腿部、机身尾翼与 RTK 天线杆自身回波点。
- **验收标准（Codex 必跑）**：
  - 新增 GTest：`ImuInitRejectsMotionJitterUntilStationary`、`ImuShockInflatesProcessNoise`、`DegeneracyEigenvalueDetectsFeaturelessCorridor`、`SelfFilterCropBoxRemovesRobotBodyPoints`。
  - 冻结配置复跑 `construction_seq1` 与 `stadtgarten_seq1`，确保无精度回退。

---

### WP-3 `[Codex-Direct]`：后端前端协方差传递、鲁棒 RANSAC 初始化与平滑离线插值（修 F-03, F-04, F-07）

- **核心目标**：让后端真正吃进 `FAST-LIO2` 的 6×6 协方差与步长缩放、消除首帧原点污染与起步多径卡死、消灭离线轨迹关键帧边界锯齿。
- **涉及文件**：
  - `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/global_initializer.hpp` & `src/global_initializer.cpp`
  - `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/pose_graph_manager.hpp` & `src/pose_graph_manager.cpp`
  - `ros2_ws/src/rtk_slam_backend/src/trajectory_exporter.cpp`
  - `ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp`
  - 新增单测：`test_init_and_recapture.cpp`、`test_pose_graph_and_export.cpp`
- **具体改造规格**：
  1. **鲁棒 RANSAC + IRLS 4-DoF 初始化 & 延迟共识锁定 ENU 原点**：
     - 不再在收到第 1 条 `kFix` 时调用 `geo_.setOrigin()`；改为先用临时局部参考系（或第一条候选 LLA 暂存），在 `GlobalInitializer::tryInitialize()` 中通过 **2-point 最小子集 RANSAC（保留 `yaw + t_xy` 4-DoF 约束）+ 内点集合精化**剔除起步阶段高达 30% 的多径离群点。
     - 仅当 RANSAC 内点集满足 `inliers >= min_samples`、`inlier_span >= min_travel_m`、`inlier_rmse_xy <= max_rmse_xy` 时，以**首个通过验证的内点 Fix** 正式锁定 `geo_.setOrigin()` 并写出 `enu_origin.json`，被 RANSAC 判为离群点的预初始化 Fix 记录为 `rejected/init_outlier`（不入图！）。
  2. **协方差驱动 + 步长缩放的自适应 `BetweenFactor` 噪声**：
     - 取消全局写死的常数 `makeOdomNoise`；综合关键帧间位移 $\Delta d$、转角 $\Delta \theta$ 与前端发布的相对位姿不确定度（含 WP-2 退化放大项），构造每个关键帧边的各向异性 6-DoF 协方差（设合理上下界防过信或奇异）。
  3. **跨关键帧平滑插值导出 `traj_offline.txt`**：
     - 在 [`trajectory_exporter.cpp:106-120`](../ros2_ws/src/rtk_slam_backend/src/trajectory_exporter.cpp) 中，对落于 `[kf[k].stamp, kf[k+1].stamp]` 之间的每个稠密帧，分别由左锚点 `kf[k]` 前推得到 $T_L$、由右锚点 `kf[k+1]` 后推得到 $T_R$，按时间比例 $\alpha = \frac{t - t_k}{t_{k+1} - t_k}$ 做 `T_L.interpolateRt(T_R, alpha)` 融合，彻底消除离线轨迹在关键帧处的锯齿跳变。
- **验收标准（Codex 必跑）**：
  - 新增单测：`InitSucceedsWithFirstFrameAnd25PctStartupMultipath`、`OfflineTrajectoryContinuousAcrossRecaptureKeyframeBoundary`、`DegenerateLioEdgeDownweightedByCovariance`。
  - 验证 `wheeled_proxy`、`champ_go2` 及 `rtk-slam-dataset` 双序列离线 `max_gt_rel_jump_m` 与全局 RMSE 持平或进一步改善。

---

### WP-4 `[Codex-Direct]`：抗“子阈值假固定解”与“长失锁不锁死”的新一代重捕获 + 在线精度跃升与生产状态输出（修 F-03, F-06, F-08）

- **核心目标**：彻底修补 `RecaptureManager` 的两个理论盲区（Blind Spot A & B），显著缩小在线 vs 离线 RMSE 差距（`stadtgarten_seq1` 在线 `0.249 m` $\rightarrow$ 目标 `≤ 0.16 m` 逼近 `FAST-LIO-SAM`），并补齐面向 Nav2 的生产级话题输出。
- **涉及文件**：
  - `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/recapture_manager.hpp` & `src/recapture_manager.cpp`
  - `ros2_ws/src/rtk_slam_backend/src/pose_graph_manager.cpp`
  - `ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp`
  - `ros2_ws/src/rtk_slam_backend/package.xml`（如需增加 `diagnostic_msgs` 依赖）
  - 新增单测：`test_init_and_recapture.cpp`、`test_pose_graph_and_export.cpp`、`test_backend_node.py`
- **具体改造规格**：
  1. **航向漂移无关的重捕获一致性检查 + 空间基线确认**：
     - 在 `RecaptureManager` 候选窗口内，不再仅靠陈旧的 `T_map_odom.rotation()` 校验逐帧增量，而是对候选窗口做 **SE(2)/4-DoF 窗口内部形状自洽性检验**（要求候选窗口既满足时间连续 `confirm_count`，又在可能的情况下满足最小空间基线或与近期 LIO 位移模长/曲率一致），避免长隧道航向漂移 5–10° 误杀真解。
  2. **解决 Blind Spot A（防 0.8–2.5 m 子阈值假固定解篡改真解）与 Blind Spot B（防长室内永久锁死）**：
     - **双轨缓冲 + 延迟假说修订（借鉴 Switchable Constraints / GNC 思想）**：
       - **短/中失锁区**：采用当前距离界门控，但将重捕获批次标记为 **可切换/试探因子组（provisional recapture batch）** 并使用可重加权鲁棒核（或在批精化/窗口重算中对冲突旧重捕获执行 GNC / Welsch 截断重估）；若在随后 `10–30 s` 内出现更长、更稳定的新连续一致 Fix 轨迹段（例如 10 帧且空间跨度 > 2 m），经内部几何自洽与前后一致性检验后，允许**撤销/降权被证伪的旧假固定解批次**并切换至真解，绝不再出现“接受假解后反杀真解”的死局！
       - **超长失锁逃生舱（解决 Blind Spot B）**：当连续拒绝真解超过 `long_outage_reset_confirm_n`（如 15 帧）且这些连续 Fix 自身经过**独立 4-DoF Procrustes 与 LIO 轨迹段高精对齐（跨度 `≥ 3 m` 且 `rmse_xy < 0.08 m`，航向偏差合理）**时，判定此前为真实超长失锁漂移（而非随机多径），触发受控重锚定（Re-anchor）并上报诊断告警，彻底消除“出地下室永久拒收 RTK”的锁死风险！
  3. **缩小在线 vs 离线差距的后端求解优化**：
     - 检查 `stadtgarten_seq1` 在线 `0.249 m` vs 离线 `0.082 m` 的逐控制点误差来源（优先打印 `TS016` 等大误差点的时间段与重捕获/回环事件）：
       - 常规 `tracking` 接受 RTK 或完成重捕获后，检查 iSAM2 `relinearizeThreshold` 与关键帧最近窗口局部重线性化深度，在保持 `< 15 ms` 单步延迟的前提下提升在线收敛速度（如将 `recapture_extra_updates` 与局部窗口 `extraReelimKeys` 覆盖至最近一次显著漂移段）。
  4. **生产级 `/rtk_slam/odom_global` 与 `/diagnostics` 输出 + 物理速率限幅平滑**：
     - 在 `/rtk_slam/odom_global` 中填充真实的 6×6 边缘协方差（来自 `pose_graph_->marginalCovariance` 传播）与机体速度 `twist`；
     - 将 `tf_slew_alpha` 升级为 **与采样周期无关的物理时间常数 + 最大单步平移/旋转限幅**（`tf_slew_tau_s`、`tf_max_step_trans_m`、`tf_max_step_rot_deg`），默认值保持与原 `tf_slew_alpha: 1.0` 行为完全一致以保证回归兼容，开启时可把 `0.25–0.43 m` 重捕获阶跃平滑分摊至 `1–2 s` 内无感消化；
     - 新增 `/diagnostics`（`diagnostic_msgs/DiagnosticArray`）与轻量状态日志，实时汇报定位状态机、RTK 档位/失锁时长、最近重捕获残差、前端退化指标与后端优化耗时。
- **验收标准（Codex 必跑）**：
  - 新增对抗单测：
    1. `SubThresholdFalseFixThenTrueFixRecovers`（失锁 40 m 后先注入 10 帧 1.8 m 偏置假固定解，再恢复真实 Fix 走 5 m -> 验证最终轨迹收敛回真值 `≤ 0.10 m`，不被假解永久反杀）；
    2. `VeryLongOutageExceedingLinearBoundStillRecaptures`（模拟 300 m 室内漂移 15 m 后走出室外走 4 m -> 验证通过独立 4-DoF 几何共识安全重锚定，不再永久锁死）；
    3. `OdomGlobalPublishesNonZeroCovarianceAndDiagnostics`。
  - 复跑 `rtk-slam-dataset` 双序列（冻结配置）：`stadtgarten_seq1` 在线 RMSE 目标明显优于 `0.249 m`（力争 `≤ 0.16 m`），离线维持 `≤ 0.082 m`；`construction_seq1` 离线 `≤ 0.225 m`。

---

### WP-5 `[Codex-Direct]`：对抗级传感器与 RTK 退化仿真升级（修 F-09）

- **核心目标**：打破“温室仿真”，把真机外场最阴险的退化模式写进可复现的确定性仿真套件中，用更严苛的测试反向打磨 `WP-1` ~ `WP-4`。
- **涉及文件**：
  - `ros2_ws/src/rtk_sim_degrader/rtk_sim_degrader/degrader_core.py` & `degrader_node.py` & `test/test_degrader_core.py`
  - 新增对抗剧本配置 `configs/sim_degrader_adversarial.yaml`（保留原有 `configs/sim_degrader_4zone.yaml` 不变）
  - `ros2_ws/src/quadruped_sim_bringup/worlds/` 新增无肋条退化走廊测试段或可选开关世界 `rtk_adversarial_campus.world`
  - `ros2_ws/src/quadruped_sim_bringup/urdf/rtk_rig.xacro` 增加可选参数（默认保持兼容）：IMU 零偏随机游走 / 冲击注入钩子
- **具体改造规格**：
  1. 在 `RtkDegraderCore` 新增 5 类可组合退化模型（均由确定性 `seed` 驱动）：
     - **AR(1) 时间相关慢漂多径**（如时间常数 `15 s`、幅值 `0.8–1.5 m` 缓慢游走）；
     - **子阈值假固定解**（隧道出口先给 6 s 恒定 `1.5 m` 偏置 + `status=2` + `0.02 m` 伪低协方差，再切换真固定解）；
     - **可控 GNSS 延迟与抖动**（`latency_ms = 80 ± 20 ms`）；
     - **起步窗口多径污染**（前 3 m 内随机污染 20% Fix）；
     - **动态行人/障碍物扰动**（可选 Gazebo 移动盒子穿行 LiDAR 视野）。
  2. 新增 `scripts/eval_stress_benchmark.py`（或扩展 `eval_sim_benchmark.py`），输出对抗场景专项通过率。
- **验收标准（Codex 必跑）**：
  - `rtk_sim_degrader` 单元测试覆盖全部 5 种新退化模式；
  - 在对抗剧本下，`WP-4` 升级后的后端仍能保持全闭环离线 RMSE `≤ 0.05 m`、出隧道假固定解可自动纠偏、无肋条退化隧道不发散。

---

### WP-6 `[Codex-Direct]`：真·感知-控制闭环仿真与实时算力/延迟压测（修 F-10）

- **核心目标**：终结“用真值开车测 SLAM”的开环盲区，真正把本系统接入巡航控制闭环，并建立机载边缘算力性能账本。
- **涉及文件**：
  - `ros2_ws/src/quadruped_sim_bringup/scripts/patrol_waypoints.py`
  - `ros2_ws/src/quadruped_sim_bringup/launch/sim_quadruped.launch.py`
  - 新增压测与闭环评估脚本 `scripts/benchmark_runtime_profile.py`
- **具体改造规格**：
  1. 为 `patrol_waypoints.py` 增加 `pose_source` 参数（`ground_truth` 兼容旧基准 | `slam_tf` / `slam_odom` 闭环模式）：
     - 闭环模式下：起步先用 `odom -> base_link` 缓慢直行 3.5 m 触发 4-DoF 全球初始化，监听 `/diagnostics` 确认进入 `TRACKING_RTK` 后切换至 `map -> base_link` 全球航点追踪；全程独立记录与真值航迹的横向跟踪偏差、出隧道重捕获瞬间的速度/转向冲击。
  2. 对比 `tf_slew` 关闭 vs 开启在闭环控制下的控制器角速度抖动与偏航超调，定量证明平滑滤波的实机价值。
  3. `benchmark_runtime_profile.py` 采集整个运行期间 `fastlio_mapping` 与 `rtk_slam_backend_node` 的 CPU 占用、RSS 内存斜率（确认长时无泄漏）、回调耗时 P50/P95/P99 与掉帧率。
- **验收标准（Codex 必跑）**：
  - `wheeled_proxy` 在纯 SLAM 闭环（零真值输入）下独立完成 4 区完整巡航闭环，抵达全部 9 个航点（误差 `< 0.6 m`）且无失控偏航；
  - 归档 CPU/内存/P99 延迟报告。

---

### WP-7 `[Need-Decision]`：四足复杂地形（爬坡/台阶）仿真破局（修 F-12 仿真侧）

- **背景**：[`results/phase3_sim_benchmark.md:105-116`](https://github.com/luyorke/RTK_SLAM/blob/ee43794e96db3f7b74d3f8eeb9beeaacdbe6ba3a/results/phase3_sim_benchmark.md) 已证实 Gazebo Classic 11 + CHAMP 开环控制器无法爬过 8° 坡口，继续调 CHAMP 步态参数收益极低。
- **两个可选技术路径（需用户拍板）**：
  - **路径 A（推荐，最贴近 Go2 & M20 真机，纯 CPU 极速）**：引入 **MuJoCo + 开源预训练 ONNX RL 策略**（Unitree Go2 / DeepRobotics M20 MJCF + `onnxruntime` CPU 推理，100+ Hz 稳定爬 15–30° 坡与台阶），通过轻量化 ROS 2 Humble 桥接节点发布 `/lidar/points`、`/imu/data`、`/joint_states`、`/foot_contacts`、`/sim/ground_truth/odom` 并对接现有 `rtk_sim_degrader` 与 `rtk_slam_backend`。
  - **路径 B（留在 Gazebo 生态）**：保留当前 Gazebo 4 区世界，将 `champ_base` 替换为轻量 **CPU ONNX RL 步态控制器节点**（继续通过 `joint_group_effort_controller` / 位置控制驱动现有 Go2 URDF），并修正坡口碰撞体锐角过渡。
- **验收标准**：12-DOF 足式 Go2（或轮足 M20）自主完成 Zone A $\rightarrow$ B $\rightarrow$ C $\rightarrow$ D（完整上坡 + 8° 高台 + 下坡）$\rightarrow$ 起点闭环，并跑通全套 5 组消融与 3D 杆臂坡道定量对照。

---

### WP-8 `[Need-Decision]`：工业级“建图 + 先验地图定位”双模架构、动态滤除与 3D 地点识别（修 F-11）

- **对标前沿**：`FAST-LIO-Localization` + `STD` (ICRA 2023) / `BTC` (IEEE T-RO 2024) + `DUFOMap` (IEEE RA-L 2024) / `BeautyMap` (2024) + `Autoware Universe`。
- **核心能力**：
  1. **地图包持久化格式**：导出/加载统一的地图包目录（`static_map.pcd` + `enu_origin.json` + `keyframe_poses.tum` + `place_descriptors.bin`）；
  2. **离线/在线动态物体滤除**：建图阶段基于自由空间射线穿透（DUFOMap 思想）剔除行人/车辆鬼影点，生成干净的静态先验地图；
  3. **多模态冷启动重定位**：室外由 RTK（+ 双天线航向或短距离行进）直接给定 `map -> odom` 初值并用 NDT/GICP 精配准；室内充电间无 RTK 时，用 **STD/BTC 3D 几何描述子**直接对先验地图做 6-DoF 地点识别，**实现零行进室内秒级冷启动**；
  4. **恒定 $O(1)$ 内存定位模式**：定位模式下关闭全图膨胀，仅维护定长滑窗因子图融合 `LIO + Prior-Map NDT/GICP + RTK`，支撑 7×24 小时巡检。

---

### WP-9 `[Need-Decision]`：四足/轮足本体运动学融合与 100–200 Hz 高频状态输出（修 F-12 算法侧）

- **对标前沿**：`Leg-KILO` (Ou et al., IEEE RA-L 2024)、`Pronto` / `CompSLAM` (ETH RSL)。
- **核心能力**：
  1. **可插拔本体里程计接口（YAML 解耦 M20 与 Go2）**：
     - Go2：订阅 `/joint_states` + 足端接触状态，计算腿部运动学速度与 **ZUPT（静止零速更新）**；
     - 云深处 M20：订阅轮足底盘编码器/本体里程计话题（`/chassis/odom` 或 `/wheel_odom`）做速度/位移约束因子；
  2. **退化互补耦合**：当 WP-2 前端报告 LiDAR 退化（长直管廊/浓烟）且 RTK 失锁时，自动将本体运动学速度因子引入前端 ESKF 或后端因子图，抑制滑移漂移；
  3. **100–200 Hz IMU 前向传播输出**：在 `FAST_LIO_ROS2` 或独立轻量预测器中，于每条 IMU 到达时从最近一次扫描更新状态前向积分并发布 `100–200 Hz` 平滑 `odom -> base_link` 与 `/lio/odom_high_rate`，直接服务实机控狗与 Nav2。

---

### WP-10 `[Need-Decision]`：多源 GNSS 增强（双天线航向 / Doppler / 紧耦合原始观测）与自动化标定工具链

- **对标前沿**：`GICI-LIB` (Chi et al., IEEE RA-L 2023)、`GraphGNSSLib`、`OKVIS2-X` (2025)。
- **核心能力**：
  1. **可选双天线定向航向因子（1-DoF Heading Factor）**：订阅标准双天线航向话题（如 `HEADINGA` / `RelPosNED` / `QuaternionStamped`），在满足基线长度与固定态门控时直接约束 `Yaw`，实现**室外原地零移动冷启动**并瞬间消除长隧道航向漂移；
  2. **可选 GNSS 多普勒速度与原始观测扩展接口**：在 `RtkQualityGate` 旁增加厂商增强消息适配层（`diff_age`、`num_sats`、`pdop`、`rtk_ratio`、`vel_enu`），为后续接入 `UBX/RTCM` 紧耦合伪距/载波相位（类似 `GICI-LIB`）保留干净因子接口；
  3. **离线一键外参/时延自检标定脚本**：输入一段含 8 字转弯与加减速的开阔区实机 bag，自动联合估计 `extrinsics.time_offset_gnss`（时间同步偏移，精确至 `1 ms`）并反向核验 `lever_arm_imu` 符号与三轴误差，大幅降低 Phase 4 真机外场踩坑成本。

---

## 5. 提交给 Codex 执行前，需与项目负责人确认的 4 个问题

为了不违背 [`PROJECT_RULES.md`](../PROJECT_RULES.md) §1.1“禁止隐式假设、先协商后拍板”的纪律，建议在让 Codex 启动修改前明确以下 4 项选择：

1. **第一阶段执行范围（强烈建议先做）**：是否批准 Codex **立即按顺序执行 `WP-1` $\rightarrow$ `WP-2` $\rightarrow$ `WP-3` $\rightarrow$ `WP-4` $\rightarrow$ `WP-5` $\rightarrow$ `WP-6`**？（全部不破坏既有架构与冻结配置，直接消除平地隐藏缺陷、修复子阈值假固定解/长失锁盲区、拉近在线与离线误差差距，并完成对抗仿真与 SLAM 闭环巡航验证。）
2. **四足爬坡与复杂地形仿真路线（`WP-7`）**：
   - **选项 A（推荐）**：引入纯 CPU 可高速运行的 **MuJoCo + 开源 ONNX RL 策略**（Go2 / M20）桥接 ROS 2，彻底摆脱 EOL 的 Gazebo Classic 11 + CHAMP 爬坡死结；
   - **选项 B**：暂留 Gazebo Classic 11，用轻量 CPU RL 控制器节点替换 `champ_base`；
   - **选项 C**：暂缓足式爬坡仿真，先做完 `WP-1 ~ WP-6` 后直接用真机自录 bag 验证爬坡。
3. **先验地图定位模式（`WP-8`）优先级**：真机最终形态是否需要“**一次建图 + 日常巡检加载先验地图定位（Localization Mode）**”？如果是，建议将其列为 `WP-6` 之后的最高优先级扩展，而非留到最后补丁。
4. **真机硬件先适配哪一款（影响 `WP-9` / `WP-10` 接口设计）**：
   - 首款实测真机优先 **宇树 Go2** 还是 **云深处 M20（轮足）**？
   - 选用的 RTK 模组型号是什么（如 u-blox F9P / 司南 / 和芯星通 UM982 / 北云），**是否配备双天线定向**以及**能否输出多普勒速度或原始观测（RTCM/UBX）**？

---

## 6. 参考文献与对标开源工程索引

1. **Zhang, W., et al.** *"An RTK-SLAM Dataset for Absolute Accuracy Evaluation in GNSS-Degraded Environments."* ISPRS / arXiv:2604.07151, 2026. ([rtk-slam-dataset.github.io](https://rtk-slam-dataset.github.io/) / `Willyzw/rtk-slam-eval`)
2. **Xu, W., Cai, Y., He, D., Lin, J., & Zhang, F.** *"FAST-LIO2: Fast Direct LiDAR-Inertial Odometry."* IEEE Transactions on Robotics (T-RO), 2022.
3. **He, D., Xu, W., Chen, N., Kong, F., Yuan, C., & Zhang, F.** *"Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry."* Advanced Intelligent Systems, 2023.（针对高动态与 IMU 饱和场景）
4. **Tuna, T., Nubert, J., Nava, Y., Khattak, S., & Hutter, M.** *"X-ICP: Localizability-Aware LiDAR Registration for Robust Localization in Extreme Environments."* IEEE Transactions on Robotics (T-RO), 2024.（ETH RSL / ANYmal 几何退化检测与约束配准）
5. **Ou, G., Li, D., & Li, H.** *"Leg-KILO: Robust Kinematic-Inertial-LiDAR Odometry for Dynamic Legged Robots."* IEEE Robotics and Automation Letters (RA-L), 2024.（四足腿部运动学 + 接触 + LIO 紧耦合）
6. **Khattak, S., Nguyen, H., Mascarich, F., Dang, T., & Alexis, K.** *"Complementary Multi-Modal Sensor Fusion for Resilient Robot Pose Estimation in Subterranean Environments (CompSLAM)."* ICUAS / DARPA SubT CERBERUS.（多模态层级互补退化切换）
7. **Chi, C., Zhang, X., Liu, J., Sun, Y., Zhang, Z., & Zhan, X.** *"GICI-LIB: A GNSS/INS/Camera Integrated Navigation Library."* IEEE Robotics and Automation Letters (RA-L), 2023.（开源 GNSS RTK/PPP/多普勒 + INS 因子图紧耦合库）
8. **Koide, K., Yokozuka, M., Oishi, S., & Banno, A.** *"GLIM: 3D Range-Inertial Localization and Mapping with GPU-Accelerated Scan Matching Factors."* Robotics and Autonomous Systems / arXiv, 2024.（定长滑窗因子图 + 子图全局优化框架）
9. **Yuan, C., Lin, J., Zou, Z., Hong, X., & Zhang, F.** *"STD: Stable Triangle Descriptor for 3D Place Recognition"* (ICRA 2023) & *"BTC: Binary and Triangle Combined Descriptor for 3D Place Recognition"* (IEEE T-RO, 2024).（无 GNSS 6-DoF 3D 地点识别与重定位）
10. **Yang, H., Antonante, P., Tzoumas, V., & Carlone, L.** *"Graduated Non-Convexity for Robust Spatial Perception: From Non-Minimal Solvers to Global Outlier Rejection (GNC)."* IEEE Robotics and Automation Letters (RA-L), 2020.（GTSAM 原生抗大比例粗差非凸优化）
11. **Duberg, D., Zhang, Q., Jia, M., & Jensfelt, P.** *"DUFOMap: Efficient Dynamic Awareness Mapping."* IEEE Robotics and Automation Letters (RA-L), 2024；及 **BeautyMap** (2024).（低算力动态物体点云滤除）
12. **Wen, W., & Hsu, L.-T.** *"GraphGNSSLib: An Open-Source Package for GNSS Positioning Based on Factor Graph Optimization."*（开源 GNSS FGO 库）
13. **Autoware Universe Localization & Diagnostics Architecture** & **Unitree / DeepRobotics ROS 2 / MuJoCo RL Locomotion Repositories**（工业级先验地图定位、`/diagnostics` 健康监控与纯 CPU 高速四足/轮足仿真参考）。
