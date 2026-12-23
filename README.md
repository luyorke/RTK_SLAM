# RTK-SLAM | 四足机器人室外定位与建图

在建筑遮挡、树荫和室内外过渡路段，RTK 可能失锁或出现位置突跳。系统以 **FAST-LIO2** 生成连续的激光惯性里程计，通过 **GTSAM** 融合单天线 RTK，在恢复定位时检查观测质量，再更新全局轨迹。

| [四足机器人外场行走 · 19 秒 MP4](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/field.mp4) | [导航平台航点跟踪 · 20 秒 MP4](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/navigation.mp4) |
| :---: | :---: |
| [![四足机器人沿园区道路行走](media/field.gif)](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/field.mp4) | [![12 月 22 日导航录屏，机器人沿虚线依次经过编号航点](media/navigation.gif)](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/navigation.mp4) |

左图是四足机器人在园区道路上的跟拍，点击可看原速视频。右图截自 **2026 年 12 月 22 日** 的导航平台录屏，虚线连接编号航点，箭头显示机器人位置和朝向。右侧 MP4 将 8 分钟的航点跟踪过程以 24 倍速展示，动图为 48 倍速预览。左下角的计时从所选片段起点开始，表示实际经过的时间。

两段录像独立拍摄和剪辑。定位精度由下方公开数据集的控制点评估，园区算法对比另用一组实录数据。

## 系统与部署

1. [激光惯性前端](ros2_ws/src/FAST_LIO_ROS2) 对点云去畸变，输出连续的 `odom → base_link`，供局部控制使用。
2. [因子图后端](ros2_ws/src/rtk_slam_backend/src) 用运动轨迹初始化全局位置和航向，补偿天线与 IMU 之间的杆臂。通过[质量门控](ros2_ws/src/rtk_slam_backend/src/rtk_quality_gate.cpp)和[失锁重捕获](ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp)处理异常，更新 `map → odom`。
3. 在 ARM64 四足机器人上完成 ROS 2 部署，核验 Mid-360 点云、约 10 Hz 的激光惯性里程计、室外 RTK 固定解和平台状态回传。本仓库提供定位建图算法、配置与评测资料，导航平台单独部署。

## 公开数据集验证

使用 `rtk-slam-dataset` 的两条序列，以控制点计算**未经 SE(3) 事后对齐的全局三维 RMSE**。在线结果只使用当时可获得的数据，离线结果来自全轨迹优化。

| 序列 | 主要场景 | 匹配控制点 | 在线 | 离线 |
| --- | --- | ---: | ---: | ---: |
| Construction Seq. 1 | 约 9 分钟室内无 RTK | 16 / 16 | **0.2163 m** | 0.2227 m |
| Stadtgarten Seq. 1 | 树冠与楼宇遮挡 | 36 / 36 | **0.2638 m** | 0.1018 m |

表中采用[冻结配置复跑记录](docs/04_critical_audit_and_optimization_roadmap.md)（`ee43794`）。[早期基准](results/phase2_dataset_metrics.json)（`9c6b02f`）的在线结果分别为 0.215 m 和 0.249 m，保留用于追踪版本差异。

## 676 m 园区环路对比

用同一份 Mid-360、IMU 和单天线 RTK 记录回放五种方案。约第 580 秒，RTK 高度出现一次 38.6 cm 的向下突跳。本方案拒绝了这次观测。下表同时列出往返路面高度差，便于观察各方法在局部一致性上的表现。

| 方法 | 该次突跳引起的净高度偏移 | 往返路面高度差中位数 |
| --- | ---: | ---: |
| RTK-SLAM | 0.0 cm | 7.20 cm |
| FAST-LIO-SAM | −26.1 cm | 6.12 cm |
| MOLA 3.6 | −34.8 cm | 1.72 cm |
| LIO-SAM | −34.9 cm | 1.64 cm |
| GLIM 1.2 CPU | −28.8 cm | 2.18 cm |

各方法的时间偏移和航向初始化配置见[横评数据](results/baseline_comparison_metrics.json)和[技术报告](results/)。该环路以输入 RTK 作一致性参照，绝对精度以公开集的独立控制点为准。

## 1. 仓库目录结构

```text
RTK_SLAM/
├── ros2_ws/src/
│   ├── FAST_LIO_ROS2/            # 定制紧耦合 LIO 前端（斜坡重力对齐、Mid-360 去畸变、REP-105 TF）
│   └── rtk_slam_backend/         # 自研 GTSAM 4.2 后端（4-DoF 初始化、3D 杆臂因子、三层门控、异步 GICP 回环）
├── configs/
│   ├── rtk_slam_dataset.yaml     # Livox Mid-360 实机参考配置（公开数据集冻结验证基线）
│   └── sim_quadruped.yaml        # Gazebo 40 线瞬时扫描仿真配置
├── scripts/
│   ├── slim_and_inspect_bag.py   # 实机 rosbag 探查与瘦身工具（核查点云/IMU/GNSS 字段）
│   └── setup_wsl_ros2.sh         # Ubuntu 22.04 + ROS 2 Humble 完整环境初始化脚本参考
├── docs/                         # 调研、技术方案 v1.1、实施计划与审查优化路线图
├── results/                      # 算法架构与实测建图汇报报告（.docx）及公开基准机读指标
├── media/                       # 外场行走和导航地图的无声片段与动图
├── PROGRESS.md                   # 项目阶段进度与关键决策台账
└── README.md                     # 本真机移植与部署说明
```

---

## 2. 真机系统依赖安装（Ubuntu 22.04 + ROS 2 Humble）

整套算法**不依赖 Gazebo 或任何仿真包**，在机载电脑（Jetson Orin / x86 NUC，Ubuntu 22.04 + ROS 2 Humble）上只需安装以下运行与编译依赖：

```bash
sudo apt update && sudo apt install -y \
  build-essential cmake git pkg-config \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-gtsam \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  ros-humble-tf2-ros \
  ros-humble-tf2-eigen \
  ros-humble-rosbag2-storage-mcap \
  libgeographic-dev \
  libpcl-dev \
  libeigen3-dev \
  libgtest-dev \
  python3-colcon-common-extensions \
  python3-pytest
```

> 可选：如果使用 Livox `CustomMsg` 驱动，先在同一工作空间编译安装 `livox_ros_driver2`；若雷达直接输出标准 `sensor_msgs/msg/PointCloud2`（含 Mid-360 `offset_time`、Velodyne、Ouster），无需 `livox_ros_driver2` 即可直接编译运行。

建议在 `~/.bashrc` 中启用 CycloneDDS：

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

---

## 3. 编译与自动化自检

将本仓库的 `ros2_ws/src` 拷贝至真机工作空间（如 `~/rtk_slam_ws/src`）后执行：

```bash
cd ~/rtk_slam_ws
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 运行全部 22 项核心单元测试与节点集成测试（FAST_LIO_ROS2 6 项 + rtk_slam_backend 16 项）
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

---

## 4. 真机适配步骤（单机 YAML 配置）

先按驱动输出的消息格式选择[点云预处理分支](ros2_ws/src/FAST_LIO_ROS2/src/preprocess.cpp)，再核对[字段定义](ros2_ws/src/FAST_LIO_ROS2/src/preprocess.h)和点时间单位。

- **Livox Mid-360** 可参考 [rtk_slam_dataset.yaml](configs/rtk_slam_dataset.yaml)。该配置使用带纳秒级 `offset_time` 的 `PointCloud2`，部署时需替换话题和外参。
- **Velodyne 和 Ouster** 分别核对 `VELO16` 的 `ring`、`time` 和 `OUST64` 的 `ring`、`t` 字段。按实际驱动填写线数、扫描频率和时间单位。
- **Hesai、RoboSense 等其他驱动** 没有专用解析分支。接入前需验证输出与已有分支的字段、类型和时间语义兼容，或先适配点云格式。

[sim_quadruped.yaml](configs/sim_quadruped.yaml) 仅用于 Gazebo 瞬时扫描仿真，配置为 `deskew_enable: false`、`timestamp_unit: 0`。连续扫描的真机应启用运动去畸变，并根据驱动确认时间单位。

上线前务必逐项核对以下 **6 处真机参数**：

1. **话题名称**：核对 `fast_lio.common.{lid_topic, imu_topic}` 与 `rtk_slam_backend.topics.gnss_fix`。
2. **雷达类型与点内时间去畸变**：
   - `preprocess.lidar_type`：`1 = AVIA (CustomMsg)`、`2 = VELO16 (PointCloud2)`、`3 = OUST64`、`4 = MID360 (PointCloud2)`；
   - `preprocess.timestamp_unit`：`0 = SEC`、`1 = MS`、`2 = US`、`3 = NS`；
   - `preprocess.deskew_enable: true`（真机连续扫描务必开启）；
   - `preprocess.imu_acc_scale`：先检查真机 IMU 静止加速度模长——若驱动输出单位为 `m/s²`（约 `9.81`）则设 `1.0`；若单位为 `g`（约 `1.0`）则设 `9.80665`；设 `0.0` 为自动按原版逻辑处理。
3. **静止重力对齐**：真机建议配置 `preprocess.imu_init_static_duration_s: 2.0`，开机后保持静止 2–3 秒完成精确重力对齐（避免斜坡开机引入固定倾角）。
4. **传感器外参（精度建议 ≤ 1 cm）**：
   - `fast_lio.mapping.{extrinsic_T, extrinsic_R}`：LiDAR 到 IMU 的外参；
   - `fast_lio.frames.{t_base_imu, r_base_imu}`：`base_link → imu_link` 外参（用于合规发布 `odom → base_link`）；
   - `rtk_slam_backend.extrinsics.lever_arm_imu`：**IMU 坐标系下 GNSS 天线相位中心位置 `[x, y, z]`（m）**，直接决定坡道与俯仰晃动下的 3D 杆臂精度；
   - `rtk_slam_backend.extrinsics.{t_imu_eval_base, r_imu_eval_base}`：`imu_link → base_link` 逆变换（用于轨迹导出对齐车体中心）。
5. **RTK 状态码映射**：实机务必运行 `ros2 topic echo /gnss/fix --once` 核实驱动实际输出的 `status.status` 与 `position_covariance_type`：
   - 填写 `rtk_slam_backend.gate.fix_status_values` 与 `float_status_values`（严禁把 Single/SPP 单点解误配进 Fix/Float）；
   - 若 GNSS 驱动把 `position_covariance_type` 设为 `0 (UNKNOWN)`，后端 Layer 1 会安全拒收，需在 GNSS 驱动侧正确填充对角协方差（`type >= 1`）。
6. **REP-105 TF 树约束（防双父节点冲突）**：
   - 本系统发布：`map → odom`（后端）与 `odom → base_link`（前端）；
   - 真机 URDF / `robot_state_publisher` 仅负责发布 `base_link → imu_link / lidar_link / gnss_ant_link` 等静态子链；
   - **请关闭底盘自带驱动重复广播 `odom → base_link` TF**（或为前端改名 `odom_frame`）。

---

## 5. 真机启动、运行监控与离线导出

### 5.1 实时启动

```bash
source ~/rtk_slam_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 launch rtk_slam_backend rtk_slam.launch.py \
  config_file:=/abs/path/to/your_robot.yaml \
  use_sim_time:=false \
  output_dir:=/tmp/rtk_slam_run
```

> 离线回放真机 rosbag 验证时，将 `use_sim_time:=true`，并用 `ros2 bag play <bag_dir> --clock` 回放。

### 5.2 运行时输出接口

| 类型 | 名称 | 说明 |
| :--- | :--- | :--- |
| TF（局部连续） | `odom → base_link` | 10 Hz，保持局部连续，供运控与局部避障使用 |
| TF（全局校正） | `map → odom` | 10 Hz，由后端 iSAM2 实时更新全局校正 |
| 话题 | `/lio/odom` | 前端局部激光惯性里程计（10 Hz） |
| 话题 | `/rtk_slam/odom_global` | `map` 坐标系下的全局融合里程计（10 Hz） |
| 话题 | `/rtk_slam/map_cloud` | 全局体素下采样点云地图（1 Hz） |
| 服务 | `/rtk_slam/export_trajectory` | 非破坏性触发一次全图 LM 批优化并导出轨迹快照 |

### 5.3 导出离线精化轨迹与决策审计日志

运行中随时可调用服务（停机 `Ctrl+C` 也会自动导出最终版）：

```bash
ros2 service call /rtk_slam/export_trajectory std_srvs/srv/Trigger "{}"
```

`output_dir` 中生成以下文件：
- `traj_online.txt`：实时因果在线轨迹（TUM 格式，ENU 坐标系）
- `traj_offline.txt`：全图 Levenberg-Marquardt 批精化 + 跨关键帧 SE(3) 插值轨迹（TUM 格式）
- `enu_origin.json`：ENU 地理原点 `[lat0, lon0, alt0]`（WGS84）
- `rtk_decisions.csv`：每条 `/gnss/fix` 的逐条决策（`accepted` / `rejected` / `skipped`）与原因码，便于外场快速定位 RTK 异常

### 5.4 实机录包瘦身与字段探查

真机首包建议录制 `/livox/points`（或雷达话题）、`/imu/data`、`/gnss/fix`、`/tf_static`，可用自带工具抽提并核查字段：

```bash
python3 scripts/slim_and_inspect_bag.py --input /path/to/raw_bag --output /path/to/slim_bag
```
