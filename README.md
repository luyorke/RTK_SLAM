# RTK-SLAM | 四足机器人室外定位与建图

在建筑遮挡、树荫和室内外过渡路段，RTK 可能失锁或出现位置突跳。系统以 **FAST-LIO2** 生成连续的激光惯性里程计，通过 **GTSAM** 融合单天线 RTK，在恢复定位时检查观测质量，再更新全局轨迹。

| [四足机器人外场行走 · 19 秒 MP4](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/field.mp4) | [导航平台航点跟踪 · 20 秒 MP4](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/navigation.mp4) |
| :---: | :---: |
| [![四足机器人沿园区道路行走](media/field.gif)](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/field.mp4) | [![12 月 22 日导航录屏，机器人沿虚线依次经过编号航点](media/navigation.gif)](https://github.com/luyorke/RTK_SLAM/raw/refs/heads/main/media/navigation.mp4) |

左图是四足机器人在园区道路上的跟拍，点击可看原速视频。右图截自 **2026 年 12 月 22 日** 的导航平台录屏，虚线连接编号航点，箭头显示机器人位置和朝向。右侧 MP4 将 8 分钟的航点跟踪过程以 24 倍速展示，动图为 48 倍速预览。左下角的计时从所选片段起点开始，表示实际经过的时间。

两段视频独立拍摄。右图展示导航平台在已有地图上的航点跟踪。新版 RTK-SLAM 的原生建图与导航全流程仍待外场验收。

[公开序列精度](#公开数据集验证) · [五种方案对比](#676-m-园区环路对比) · [运行指南](#编译与测试)

## 系统与部署

1. [FAST-LIO2 前端](ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp)利用 IMU 对点云去畸变，输出连续的 `odom → base_link`。
2. [GTSAM 后端](ros2_ws/src/rtk_slam_backend/src)通过[运动轨迹](ros2_ws/src/rtk_slam_backend/src/global_initializer.cpp)估计初始航向和平移，在因子图中补偿天线与 IMU 的杆臂偏移。[观测筛选](ros2_ws/src/rtk_slam_backend/src/rtk_quality_gate.cpp)和[失锁重捕获](ros2_ws/src/rtk_slam_backend/src/recapture_manager.cpp)共同决定何时恢复融合，后端更新 `map → odom`。
3. 在 ARM64 四足机器人上接入 ROS 2 定位模块，实测激光惯性里程计约 **10 Hz**，核验 Mid-360 点云、室外 RTK 固定解与平台状态回传。公开仓库提供单天线算法、配置和评测资料，机载系统集成与平台回传代码另行维护。

## 公开数据集验证

在 [RTK-SLAM Dataset](https://rtk-slam-dataset.github.io/) 的两条手持采集序列上，用独立实测控制点计算**未经 SE(3) 事后对齐的全局三维 RMSE**。Construction 用于开发，Stadtgarten 沿用冻结参数。在线轨迹只使用当时可获得的数据，离线轨迹经过全局批优化。

| 序列 | 主要场景 | 匹配控制点 | 在线 | 离线 |
| --- | --- | ---: | ---: | ---: |
| Construction Seq. 1 | 约 9 分钟室内无 RTK | 16 / 16 | **0.2163 m** | 0.2227 m |
| Stadtgarten Seq. 1 | 树冠与楼宇遮挡 | 36 / 36 | **0.2638 m** | 0.1018 m |

表中采用 [`ee43794` 冻结配置复跑记录](docs/04_critical_audit_and_optimization_roadmap.md)。[早期评测报告](results/phase2_dataset_benchmark.md)与[原始指标](results/phase2_dataset_metrics.json)记录了此前的运行，在线为 0.215 m 和 0.249 m，离线为 0.225 m 和 0.082 m。`results/` 里的横评报告沿用这组早期公开集数据。

早期报告中 Stadtgarten 的 5% 对应离线结果经 SE(3) 对齐前后的差异（0.082 m 与 0.078 m）。该次在线 RMSE 为 0.249 m。

## 676 m 园区环路对比

用同一段园区实录数据回放五种方案，传感器为 Mid-360、200 Hz IMU 和 10 Hz 单天线 RTK。第 580.4 秒，RTK 高程向下突跳 38.6 cm。本方案拒绝了该次观测，测得净高度偏移 0.0 cm。下表同时列出往返路面高度差，用于比较各方法的局部一致性。

| 方法 | 该次突跳引起的净高度偏移 | 往返路面高度差中位数 |
| --- | ---: | ---: |
| RTK-SLAM | 0.0 cm | 7.20 cm |
| FAST-LIO-SAM | −26.1 cm | 6.12 cm |
| MOLA 3.6 | −34.8 cm | 1.72 cm |
| LIO-SAM | −34.9 cm | 1.64 cm |
| GLIM 1.2 CPU | −28.8 cm | 2.18 cm |

本方案在这次突跳下保持稳定，但往返路面的高度差较大。同一路段的输入 RTK 高程也有慢漂移，北侧路段第二趟相对第一趟的中位差为 −6.1 cm。环路上的 RTK 既参与融合又作为一致性参照，绝对精度见上方公开集的独立控制点。

表中数据取自[横评记录](results/baseline_comparison_metrics.json)的 `real_dataset.sideview_layering_and_multipath_audit`，五种方案共用 3,158 帧点云。RTK-SLAM、LIO-SAM 和 GLIM 使用 0.16 s 时间偏移，FAST-LIO-SAM 和 MOLA 使用 0 s。FAST-LIO-SAM 和 LIO-SAM 另有起始航向辅助。详见[横评报告](results/RTK_SLAM_开源基线横评与选型汇报.docx)。

## 编译与测试

### 安装依赖

以下步骤基于 Ubuntu 22.04 和已安装的 ROS 2 Humble。定位模块可独立运行，无需安装 Gazebo。

```bash
sudo apt update && sudo apt install -y \
  build-essential cmake git pkg-config \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-gtsam \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  ros-humble-tf2-ros \
  ros-humble-tf2-eigen \
  ros-humble-ament-cmake-gtest ros-humble-ament-cmake-pytest \
  ros-humble-sensor-msgs-py ros-humble-rosbag2-storage-default-plugins \
  ros-humble-rosbag2-storage-mcap python3-yaml \
  libgeographic-dev \
  libpcl-dev \
  libeigen3-dev \
  libgtest-dev \
  python3-colcon-common-extensions \
  python3-pytest
```

标准 `PointCloud2` 可直接编译。使用 Livox `CustomMsg` 时，先安装或编译 `livox_ros_driver2` 并加载其环境，再构建前端，确保 CMake 检测到驱动。

### 构建与回归测试

将本仓库的 `ros2_ws/src` 放到 `~/rtk_slam_ws/src`，或使用自己的工作空间。2026 年 12 月 23 日在 WSL2 使用本地构建复跑通过 22 项测试，包括前端 6 项、后端 15 项和 ROS 2 节点集成测试 1 项。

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

## 传感器与坐标系配置

先按驱动输出的消息格式选择[点云预处理分支](ros2_ws/src/FAST_LIO_ROS2/src/preprocess.cpp)，再核对[字段定义](ros2_ws/src/FAST_LIO_ROS2/src/preprocess.h)和点时间单位。

- **Livox Mid-360** 可参考 [rtk_slam_dataset.yaml](configs/rtk_slam_dataset.yaml)。该配置使用带纳秒级 `offset_time` 的 `PointCloud2`，部署时需替换话题和外参。
- **Velodyne 和 Ouster** 分别核对 `VELO16` 的 `ring`、`time` 和 `OUST64` 的 `ring`、`t` 字段。按实际驱动填写线数、扫描频率和时间单位。
- **Hesai、RoboSense 等其他驱动** 没有专用解析分支。接入前需验证输出与已有分支的字段、类型和时间语义兼容，或先适配点云格式。

[sim_quadruped.yaml](configs/sim_quadruped.yaml) 仅用于 Gazebo 瞬时扫描仿真，配置为 `deskew_enable: false`、`timestamp_unit: 0`。连续扫描的真机应启用运动去畸变，并根据驱动确认时间单位。

以下参数名按节点和参数组列出。编辑时在对应节点的 `ros__parameters` 下配置。

1. **话题与时钟**　核对 `fast_lio.common.{lid_topic, imu_topic}` 和 `rtk_slam_backend.topics.gnss_fix`。参考配置使用已同步的传感器时间戳，保持 `time_sync_en: false`。
2. **点云时间与 IMU 单位**　`preprocess.lidar_type` 依次为 `1 AVIA`、`2 VELO16`、`3 OUST64` 和 `4 MID360`。`preprocess.timestamp_unit` 按秒、毫秒、微秒、纳秒分别填 `0/1/2/3`。连续扫描时开启 `preprocess.deskew_enable`。静止加速度模长若约为 9.81 m/s²，`preprocess.imu_acc_scale` 设为 `1.0`。若输出以 g 为单位，设为 `9.80665`。`0.0` 表示自动缩放。
3. **静止重力对齐**　`preprocess.imu_init_static_duration_s` 默认为 `0.0`。若配置为 `2.0`，启动时需让传感器保持静止至少 2 秒。
4. **传感器外参**　`fast_lio.mapping.{extrinsic_T, extrinsic_R}` 描述雷达到 IMU 的变换。`fast_lio.frames.{t_base_imu, r_base_imu}` 给出 IMU 在车体坐标系下的位姿。后端 `extrinsics.lever_arm_imu` 填写天线相位中心在 IMU 坐标系下的位置，单位为米。若导出车体中心轨迹，`extrinsics.{t_imu_eval_base, r_imu_eval_base}` 应填写车体在 IMU 坐标系下的位姿。
5. **RTK 状态码**　用 `ros2 topic echo /gnss/fix --once` 检查 `status.status` 和 `position_covariance_type`。按实际驱动设置后端 `gate.fix_status_values` 和 `gate.float_status_values`，排除单点解。[质量门控](ros2_ws/src/rtk_slam_backend/src/rtk_quality_gate.cpp)只接受协方差类型在 1 至 3 之间的消息，同时校验协方差对角项、时间戳和状态码。
6. **TF 树**　后端发布 `map → odom`，前端发布 `odom → base_link`。每个子坐标系只能有一个父坐标系。使用本前端时，若底盘也向 `base_link` 发布里程计 TF，需关闭底盘的这条 TF 广播。只修改 `odom_frame` 名称仍会导致父节点冲突。传感器静态外参由 URDF 和 `robot_state_publisher` 提供。

## 启动与导出

### 实时启动

```bash
source /opt/ros/humble/setup.bash
source ~/rtk_slam_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
run_dir=$(mktemp -d /tmp/rtk_slam.XXXXXX)
echo "$run_dir"

ros2 launch rtk_slam_backend rtk_slam.launch.py \
  config_file:=/abs/path/to/your_robot.yaml \
  use_sim_time:=false \
  output_dir:="$run_dir"
```

[启动文件](ros2_ws/src/rtk_slam_backend/launch/rtk_slam.launch.py)会覆盖 YAML 中的 `output.dir` 及五个开关。`enable_rtk`、`enable_lever_arm`、`enable_outlier_gating`、`enable_loop_closure`、`use_float` 均默认为 `true`。例如，禁用回环需在启动命令中追加 `enable_loop_closure:=false`。`enable_rtk:=false` 跳过 RTK 因子添加，仍需固定解建立全局坐标系。离线回放时将 `use_sim_time` 改为 `true`，另开终端用 `ros2 bag play <bag_dir> --clock` 播放数据包。

### 运行时输出

[全局初始化](ros2_ws/src/rtk_slam_backend/src/global_initializer.cpp)只使用通过质量筛选的 RTK 固定解，跳过浮点解。在[参考配置](configs/rtk_slam_dataset.yaml)下，连续保留样本的水平间距至少为 0.10 m。样本达到 10 个、相对窗口首样本的最大水平位移达到 3 m 后，再检查拟合误差。初始化前可查看局部里程计。初始化完成后，全局 TF 和全局里程计随前端更新。

| 类型 | 名称 | 说明 |
| :--- | :--- | :--- |
| TF | `odom → base_link` | 前端发布车体局部位姿，频率随点云输入变化 |
| TF | `map → odom` | 后端发布全局校正 |
| 话题 | `/lio/odom` | `odom` 下的 IMU 位姿，按雷达帧更新 |
| 话题 | `/rtk_slam/odom_global` | `map` 下的 IMU 位姿，`child_frame_id` 为 `imu_link` |
| 话题 | `/rtk_slam/map_cloud` | 后端每秒检查一次，有订阅者且地图更新或订阅数增加时发布 |
| 服务 | `/rtk_slam/export_trajectory` | 对全图执行一次 LM 批优化，导出轨迹快照 |

### 导出轨迹

指定 `output_dir` 并完成初始化后，调用以下服务导出快照。节点正常退出时也会尝试导出。

```bash
ros2 service call /rtk_slam/export_trajectory std_srvs/srv/Trigger "{}"
```

[后端](ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp)在输出目录写入轨迹和观测记录。导出的轨迹使用 `t_imu_eval_base` 与 `r_imu_eval_base` 指定的评测参考点。

- `traj_online.txt`：实时因果在线轨迹（TUM 格式，ENU 坐标系）
- `traj_offline.txt`：全图 Levenberg-Marquardt 批精化 + 跨关键帧 SE(3) 插值轨迹（TUM 格式）
- `enu_origin.json`：ENU 地理原点 `[lat0, lon0, alt0]`（WGS84）
- `rtk_decisions.csv`：每条 `/gnss/fix` 的逐条决策（`accepted` / `rejected` / `skipped`）与原因码，便于外场快速定位 RTK 异常

### 录包与字段检查

从仓库根目录运行[筛选脚本](scripts/slim_and_inspect_bag.py)。输入必须是已结束录制、含 `metadata.yaml` 和 `.db3` 文件的 ROS 2 SQLite3 包。脚本只保留 `/livox/points`、`/livox/imu` 和 `/gnss/fix`，三者缺一会报错。其他话题名需先调整 `KEEP_TOPICS_DEFAULT`。以下命令保留原包，输出包不含 TF。输出目录必须为新路径。

```bash
source /opt/ros/humble/setup.bash
python3 scripts/slim_and_inspect_bag.py --input /path/to/raw_bag --output /path/to/slim_bag
```
