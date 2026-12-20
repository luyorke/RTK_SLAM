# RTK-SLAM（真机移植精简版）

面向四足 / 轮足机器人（如云深处 M20、宇树 Go2 等）室外自主巡检的 **LiDAR + IMU + RTK 紧耦合定位建图系统**。  
架构采用 **定制 FAST-LIO2 前端（局部连续 `odom → base_link`）+ 自研 GTSAM 4.2 状态感知鲁棒 RTK 因子图后端（全局无漂移 `map → odom`）**，通过单份 YAML 配置文件与具体机器人底盘及雷达外参解耦。

---

## 1. 仓库目录结构

```text
RTK_SLAM/
├── ros2_ws/src/
│   ├── FAST_LIO_ROS2/            # 定制紧耦合 LIO 前端（斜坡重力对齐、Mid-360 去畸变、REP-105 TF）
│   └── rtk_slam_backend/         # 自研 GTSAM 4.2 后端（4-DoF 初始化、3D 杆臂因子、三层门控、异步 GICP 回环）
├── configs/
│   ├── rtk_slam_dataset.yaml     # Livox Mid-360 实机参考配置（公开数据集冻结验证基线）
│   └── sim_quadruped.yaml        # 40 线机械雷达 + 四足高杆臂参考配置
├── scripts/
│   ├── slim_and_inspect_bag.py   # 实机 rosbag 探查与瘦身工具（核查点云/IMU/GNSS 字段）
│   └── setup_wsl_ros2.sh         # Ubuntu 22.04 + ROS 2 Humble 完整环境初始化脚本参考
├── docs/                         # 调研、技术方案 v1.1、实施计划与审查优化路线图
├── results/                      # 算法架构与实测建图汇报报告（.docx）及公开基准机读指标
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

复制一份参考模板并按实际车型修改：
- **Livox Mid-360 固态雷达**：复制 `configs/rtk_slam_dataset.yaml`
- **多线机械旋转雷达（Velodyne / Hesai / RoboSense / Ouster 等）**：复制 `configs/sim_quadruped.yaml`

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
| TF（局部连续） | `odom → base_link` | 10 Hz，永不跳变，供运控与局部避障使用 |
| TF（全局校正） | `map → odom` | 10 Hz，由后端 iSAM2 实时更新全局无漂移校正 |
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
