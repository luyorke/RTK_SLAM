# 四足机器人鲁棒 RTK-SLAM 实施计划（Phase 1B – Phase 3）

> **For agentic workers:** REQUIRED SUB-SKILL: Use `superpowers:subagent-driven-development` (recommended) or `superpowers:executing-plans` to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 WSL2 Ubuntu 22.04（`E:\WSL\Ubuntu-22.04`）+ ROS 2 Humble 环境中构建并验证面向多机型四足机器人的鲁棒 LiDAR-IMU-RTK SLAM 系统，依次通过 `rtk-slam-dataset` 开源基准定量评测（Phase 2）与 CHAMP+Go2 四足 Gazebo 40 线雷达可控退化仿真闭环验收（Phase 3）。

**Architecture:** 定制化紧耦合 LIO 前端（`FAST_LIO_ROS2`：强制重力对齐初始化 + 显式 `deskew_enable` 开关 + 合法 `odom -> base_link` TF）配对自研 C++ ROS 2 后端（`rtk_slam_backend`：GeographicLib LocalCartesian、4-DoF 重力约束初始化、1–10 Hz LIO-to-RTK 异步杆臂插值、自定义 `RtkLeverArmFactor`、`Pose3AttitudeFactor`、四层抗持续 NLOS 与距离界重捕获状态机、`Huber(2.8)` 凸鲁棒核 + 强制重线性化、体素 GICP 回环与停机全量 LM 稠密轨迹导出），全部载体/传感器差异收口于单点 YAML 配置。

**Tech Stack:** Windows 11 WSL2 (Ubuntu 22.04 on `E:`), ROS 2 Humble, CycloneDDS (`rmw_cyclonedds_cpp`), C++17, CMake (`ament_cmake` + `ament_cmake_gtest`), GTSAM 4.2 (`ros-humble-gtsam`), GeographicLib (`libgeographic-dev`), Eigen3, PCL 1.12, Gazebo Classic 11, CHAMP + Unitree Go2 URDF, Python 3 (`rtk-slam-eval` / `pytest`).

**Spec:** [`docs/02_technical_design.md`](./02_technical_design.md)（v1.1 已批准冻结）

---

## Global Constraints

- 规则与卫生约束见 [`PROJECT_RULES.md`](../PROJECT_RULES.md)：每个任务完成后必须实时更新 [`PROGRESS.md`](../PROGRESS.md)，及时删除临时/过时产物（尤其是 30 GB 原始含图像 `.db3` 包）。
- 宿主机限制：AMD Ryzen 7 5700U（无 NVIDIA 独显）、16 GB RAM（WSL2 上限 `memory=10GB, processors=12, swap=4GB`）、WSL2 虚拟磁盘置于 `E:\WSL\Ubuntu-22.04`。
- ROS 2 中间件统一设为 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；仿真全程统一 `use_sim_time:=true`。
- 坐标系严格遵守 REP-105 / ENU 单父节点 TF2 树：`map -> odom -> base_link -> {imu_link, lidar_link, gnss_ant_link}`；Phase 1–3 `odom -> base_link` 输出频率与 LiDAR 同频（≥ 10 Hz），RTK 采用通用单天线模式。
- 评测红线：核心指标必须是**无 SE(3) 对齐的全局绝对误差**，同时输出 `enu_origin.json`、`traj_online.txt` 与 `traj_offline.txt`（TUM 格式，变换至 `T_imu_eval_base`）。

## Review Focus

以下 5 类高危边界输入/失效模式必须由对应任务的自动化测试严格锁定：

1. **异常 `NavSatFix`（`NaN`/`Inf` 坐标、零/负协方差、时间戳倒序）**：`RtkQualityGate` 必须安全拒收 `NaN`/`Inf` 与乱序帧，并将过小/零协方差钳位至安全下限（`0.02 m` H / `0.04 m` V），不得向 `ISAM2` 注入病态矩阵（锁定于 **Task 4**）。
2. **斜坡/微倾启动（Pitch 5° / Roll 4°）下的重力对齐与 4-DoF 初始化**：前端输出的 `odom` 必须严格满足 Z 轴竖直（`||g_odom - (0,0,-g)|| < 1e-4`），防止 100 m 行程引入数米高程误差（锁定于 **Task 3** 与 **Task 5**）。
3. **持续 6 秒欺骗性 NLOS 假固定解 vs 真实 50 m 隧道漂移重捕获**：5 m 行程内持续 6 s（超过 `T_outage=5.0 s`）的 4 m 假固定解必须被距离界包络拦截；而 50 m 隧道产生 1.5 m 漂移后返回 5 帧一致 Fix 必须顺利放行，并在 `Huber(2.8)` + 强制重线性化下于 `ISAM2` 内收敛至 `< 0.05 m`（锁定于 **Task 5** 与 **Task 6**）。
4. **1 Hz 异步 RTK + 非零 `time_offset_gnss` + 四足高频俯仰步态下的 3D 杆臂精度**：`RtkLeverArmFactor` 解析雅可比与数值雅可比误差 `< 1e-6`，在 1 Hz RTK + 100 ms 时延 + 15° 俯仰 + `[0.15, 0.0, 0.35]` m 杆臂下反解精度 `< 0.02 m`（锁定于 **Task 4**）。
5. **初始化前回填与 `rtk-slam-eval` 坐标系/原点契约**：停机全量 LM 批优化必须回填初始化前缓冲关键帧，导出完整单调 10 Hz `traj_offline.txt` + `enu_origin.json` 并正确应用 `T_imu_eval_base`（锁定于 **Task 6**）。

---

## File Structure Overview

```text
RTK_SLAM/
├── .gitignore                                       # Task 1
├── PROJECT_RULES.md / PROGRESS.md
├── docs/
│   ├── 01_literature_and_engineering_survey.md
│   ├── 02_technical_design.md
│   └── 03_implementation_plan.md                    # 本文件
├── configs/
│   ├── rtk_slam_dataset.yaml                        # Task 7
│   ├── sim_quadruped.yaml                           # Task 9
│   └── sim_degrader_4zone.yaml                      # Task 8
├── scripts/
│   ├── setup_wsl_ros2.sh                            # Task 2
│   ├── slim_and_inspect_bag.py                      # Task 7
│   └── eval_sim_benchmark.py                        # Task 9
├── ros2_ws/src/
│   ├── FAST_LIO_ROS2/                               # Task 3 (定制前端)
│   ├── rtk_slam_backend/                            # Task 4–6 (自研核心 C++ 包)
│   │   ├── CMakeLists.txt, package.xml
│   │   ├── include/rtk_slam_backend/
│   │   │   ├── types.hpp
│   │   │   ├── geo_converter.hpp
│   │   │   ├── lio_interpolator.hpp
│   │   │   ├── rtk_lever_arm_factor.hpp
│   │   │   ├── rtk_quality_gate.hpp
│   │   │   ├── global_initializer.hpp
│   │   │   ├── recapture_manager.hpp
│   │   │   ├── pose_graph_manager.hpp
│   │   │   └── trajectory_exporter.hpp
│   │   ├── src/ (对应 .cpp + rtk_slam_backend_node.cpp)
│   │   └── test/ (gtest 套件)
│   ├── rtk_sim_degrader/                            # Task 8 (可控 RTK 退化仿真)
│   └── quadruped_sim_bringup/                       # Task 9 (CHAMP+Go2+40线雷达+4区世界)
└── results/
    ├── phase2_dataset_benchmark.md                  # Task 7
    └── phase3_sim_benchmark.md                      # Task 9
```

---

## Phase 1B：WSL2 Ubuntu 22.04 + ROS 2 Humble 环境搭建

### Task 1: 初始化仓库规范与 WSL2 Ubuntu 22.04（`E:` 盘）安装

**Files:**
- Create: `D:\RTK_SLAM\.gitignore`
- Create: `%USERPROFILE%\.wslconfig`
- Modify: `D:\RTK_SLAM\PROGRESS.md`

**Interfaces:**
- Produces: 可用的 WSL2 `Ubuntu-22.04` 实例（位于 `E:\WSL\Ubuntu-22.04`，可直接访问 `/mnt/d/RTK_SLAM`）及干净的 Git 仓库基线。

- [ ] **Step 1: 在 `D:\RTK_SLAM` 初始化 Git 仓库与 `.gitignore`**
  - 忽略 `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`, `data/`, `*.db3`, `*.bag`, `*.pcd`, `__pycache__/`, `.vscode/`。
  - 验证：`git status` 显示仅跟踪 `PROJECT_RULES.md`、`PROGRESS.md`、`docs/`、`.gitignore`。
- [ ] **Step 2: 写入 `%USERPROFILE%\.wslconfig`**
  - 精确配置：`[wsl2]` 下 `memory=10GB`, `processors=12`, `swap=4GB`, `guiApplications=true`。
- [ ] **Step 3: 安装 WSL2 Ubuntu 22.04 至 `E:\WSL\Ubuntu-22.04`（需用户以 Windows 管理员运行 1 条命令）**
  - 管理员 PowerShell 执行：
    ```powershell
    New-Item -ItemType Directory -Force -Path "E:\WSL\Ubuntu-22.04"
    wsl --install -d Ubuntu-22.04 --location "E:\WSL\Ubuntu-22.04"
    ```
    *(若首次开启 WSL 功能提示需重启电脑，重启后自动/再次执行上条命令完成 Ubuntu-22.04 初始化并创建普通 Linux 用户名。若版本不支持 `--location`，先安装后执行 `wsl --terminate Ubuntu-22.04 && wsl --manage Ubuntu-22.04 --move "E:\WSL\Ubuntu-22.04"`。)*
- [ ] **Step 4: 验证 WSL2 安装与跨盘挂载**
  - 运行：`wsl -l -v` 与 `wsl -d Ubuntu-22.04 -- bash -lc "lsb_release -a && ls /mnt/d/RTK_SLAM && free -h"`
  - 预期：`Ubuntu-22.04` 为 `VERSION 2`、内存约 10 GB、可读 `/mnt/d/RTK_SLAM/PROGRESS.md`、`.vhdx` 位于 `E:\WSL\Ubuntu-22.04`。
- [ ] **Step 5: 提交基线并更新 `PROGRESS.md`**
  - `git add .gitignore PROJECT_RULES.md PROGRESS.md docs/ && git commit -m "chore: initialize RTK-SLAM docs, design, plan and gitignore"`

---

### Task 2: 在 WSL2 内安装 ROS 2 Humble、GTSAM 4.2、GeographicLib、Gazebo Classic 11 并做冒烟验证

**Files:**
- Create: `D:\RTK_SLAM\scripts\setup_wsl_ros2.sh`
- Modify: `D:\RTK_SLAM\PROGRESS.md`

**Interfaces:**
- Produces: 就绪的 ROS 2 Humble 编译与仿真环境（`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、GTSAM 4.2、GeographicLib、PCL、Eigen3、Gazebo Classic 11、velodyne gazebo plugins）。

- [ ] **Step 1: 编写可幂等复现的安装脚本 `scripts/setup_wsl_ros2.sh`**
  - 配置 ROS 2 Humble 官方 apt 源（含 UTF-8 locale）；
  - 安装核心包：`ros-humble-desktop`, `ros-humble-rmw-cyclonedds-cpp`, `ros-humble-gtsam`, `libgeographic-dev`, `geographiclib-tools`, `python3-geographiclib`, `libpcl-dev`, `libeigen3-dev`, `ros-humble-pcl-conversions`, `ros-humble-pcl-ros`, `ros-humble-tf2-eigen`, `ros-humble-gazebo-ros-pkgs`, `ros-humble-velodyne-gazebo-plugins`, `ros-humble-xacro`, `ros-humble-rosbag2-storage-mcap`, `python3-colcon-common-extensions`, `python3-rosdep`, `python3-vcstool`, `python3-pytest`, `python3-pip`, `git-lfs`；
  - 将 `source /opt/ros/humble/setup.bash` 与 `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 幂等写入 `~/.bashrc`。
- [ ] **Step 2: 在 WSL2 执行 `bash /mnt/d/RTK_SLAM/scripts/setup_wsl_ros2.sh`**
  - 预期退出码 `0`。
- [ ] **Step 3: 运行环境与 C++ 链接冒烟测试（临时目录 `/tmp/smoke_gtsam`，测完即删）**
  - 编译并运行一个链接 `gtsam` + `GeographicLib::LocalCartesian` + `Eigen3` 的 20 行 C++ 测试程序，验证 `LocalCartesian::Forward/Reverse` 往返误差 `< 1e-9 m` 且 `gtsam::ISAM2` 可正常求解 1 个 `Pose3` 先验；随后 `rm -rf /tmp/smoke_gtsam`。
  - 同时验证：`ros2 doctor --report | head -n 20` 与 `gazebo --version`（应为 Gazebo 11.x）。
- [ ] **Step 4: 更新 `PROGRESS.md`（标记 Phase 1 完成）并提交**
  - `git add scripts/setup_wsl_ros2.sh PROGRESS.md && git commit -m "chore: provision WSL2 Ubuntu 22.04 ROS2 Humble GTSAM and Gazebo 11"`

---

## Phase 2：核心算法实现与 `rtk-slam-dataset` 开源基准验证

### Task 3: 定制 `FAST_LIO_ROS2` 前端（强制重力对齐 + `deskew_enable` + 合法 `odom -> base_link` TF）

**Files:**
- Clone & Modify: `ros2_ws/src/FAST_LIO_ROS2/CMakeLists.txt`
- Modify: `ros2_ws/src/FAST_LIO_ROS2/src/IMU_Processing.hpp`
- Modify: `ros2_ws/src/FAST_LIO_ROS2/src/preprocess.h`, `ros2_ws/src/FAST_LIO_ROS2/src/preprocess.cpp`
- Modify: `ros2_ws/src/FAST_LIO_ROS2/src/laserMapping.cpp`
- Test: `ros2_ws/src/FAST_LIO_ROS2/test/test_gravity_and_preprocess.cpp`

**Interfaces:**
- Consumes: `/lidar/points` (`sensor_msgs/msg/PointCloud2`), `/imu/data` (`sensor_msgs/msg/Imu`), YAML 参数（`preprocess.lidar_type`, `preprocess.deskew_enable`, `preprocess.imu_acc_scale`, `mapping.extrinsic_T`, `mapping.extrinsic_R`, `frames.odom_frame`, `frames.base_frame`, `frames.t_base_imu`, `frames.r_base_imu`）。
- Produces:
  - TF: `odom -> base_link`（严格单父节点，`odom` Z 轴严格竖直向上，频率 = LiDAR 帧率 ≥ 10 Hz）
  - Topic `/lio/odom` (`nav_msgs/msg/Odometry`, `frame_id="odom"`, `child_frame_id="imu_link"`, 附带精确协方差/位姿，供 `rtk_slam_backend` 消费)
  - Topic `/lio/cloud_body` (`sensor_msgs/msg/PointCloud2`, `imu_link` 下的去畸变/瞬时点云，供后端回环与建图消费)

- [ ] **Step 1: 克隆 `Ericsii/FAST_LIO_ROS2`（`--recursive`）并使 `livox_ros_driver2` 成为可选编译依赖**
  - 在 `CMakeLists.txt` 中用 `find_package(livox_ros_driver2 QUIET)` 加 `#ifdef ENABLE_LIVOX_CUSTOM_MSG` 守卫，默认在未装 Livox SDK 时纯 `PointCloud2` 模式零报错编译。
- [ ] **Step 2: 编写先失败的单元测试 `test/test_gravity_and_preprocess.cpp`**
  - `test_sloped_startup_gravity_alignment`：输入俯仰 $5^\circ$、横滚 $4^\circ$ 静止 IMU 加速度均值，调用 `computeGravityAlignmentRotation(mean_acc)`，断言旋转后的重力向量满足 `||(R_align * (-mean_acc.normalized() * 9.81)) - Vector3d(0, 0, -9.81)|| < 1e-4` 且 `yaw(R_align)` 为 0（误差 `< 1e-6`）。
  - `test_gazebo_velodyne_no_time_field_deskew_off`：构造仅含 `[x, y, z, intensity, ring]`（无 `time` 字段）的 `PointCloud2`，在 `deskew_enable = false` 下调用预处理接口，断言输出点数非零、不崩溃、且点坐标未被虚假运动去畸变篡改。
  - `test_base_link_tf_composition`：验证 $T_{\text{odom}}^{\text{base}} = T_{\text{odom}}^{\text{imu}} \cdot (T_{\text{base}}^{\text{imu}})^{-1}$ 组合精确度 `< 1e-9`。
- [ ] **Step 3: 运行测试确认失败**
  - Run: `colcon test --packages-select fast_lio --ctest-args -R test_gravity_and_preprocess`
  - Expected: FAIL（函数/接口尚未实现）。
- [ ] **Step 4: 实现 3 项定制补丁**
  1. 在 `IMU_Processing.hpp` 中提取纯函数 `Eigen::Matrix3d computeGravityAlignmentRotation(const Eigen::Vector3d& mean_acc)`，静止初始化完成时将 `init_state.rot` 置为 `R_align`、`init_state.grav` 置为 `S2(0, 0, -G_m_s2)`，并在 `imu_acc_scale` 参数下自动统一 Livox($g$) 与标准 IMU($\text{m/s}^2$)。
  2. 在 `preprocess.h/.cpp` 与 `IMU_Processing.hpp` 中新增 `deskew_enable`（默认 `true`）及无 `time` 字段的 `PointCloud2` 安全分支（`deskew_enable=false` 时：保留点云原始几何、不执行 `UndistortPcl` 反向畸变移位、仅做正常 IMU 预测到扫描时刻 `pcl_end_time`）。
  3. 在 `laserMapping.cpp` 中读取 `t_base_imu` / `r_base_imu`，对外广播合法 TF `odom -> base_link`，同时发布 `/lio/odom`（`odom -> imu_link`）与 `/lio/cloud_body`。
- [ ] **Step 5: 编译并通过全部测试**
  - Run: `colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release && colcon test --packages-select fast_lio && colcon test-result --verbose`
  - Expected: 全部 PASS，0 failures。
- [ ] **Step 6: 更新 `PROGRESS.md` 并提交**

---

### Task 4: 自研后端 `rtk_slam_backend` 核心数学层（坐标转换、1–10 Hz 插值、3D 杆臂因子、质量门控）

**Files:**
- Create: `ros2_ws/src/rtk_slam_backend/package.xml`, `CMakeLists.txt`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/types.hpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/geo_converter.hpp`, `src/geo_converter.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/lio_interpolator.hpp`, `src/lio_interpolator.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/rtk_lever_arm_factor.hpp`, `src/rtk_lever_arm_factor.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/rtk_quality_gate.hpp`, `src/rtk_quality_gate.cpp`
- Test: `ros2_ws/src/rtk_slam_backend/test/test_core_math.cpp`

**Interfaces:**
- Produces（供 Task 5 & Task 6 调用的精确接口）:
  - `enum class RtkTier { kReject, kFloat, kFix };`
  - `struct RtkMeasurement { double stamp; RtkTier tier; Eigen::Vector3d enu; Eigen::Vector3d sigma; double lat, lon, alt; };`
  - `class GeoConverter`: `void setOrigin(double lat, double lon, double alt); bool isInitialized() const; Eigen::Vector3d forward(double lat, double lon, double alt) const; Eigen::Vector3d originLla() const;`
  - `class LioInterpolator`: `void addPose(double stamp, const gtsam::Pose3& T_odom_imu); std::optional<gtsam::Pose3> query(double stamp, double max_gap = 0.25) const; std::optional<Eigen::Vector3d> computeEffectiveLeverArm(double kf_stamp, double rtk_stamp_corrected, const Eigen::Vector3d& lever_arm_imu) const;`
  - `class RtkLeverArmFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3>`: 构造 `RtkLeverArmFactor(gtsam::Key key, const gtsam::Point3& measured_enu, const gtsam::Point3& lever_arm_eff, const gtsam::SharedNoiseModel& model)`；实现 `evaluateError(const gtsam::Pose3& pose, boost::optional<gtsam::Matrix&> H = boost::none) const override`。
  - `class RtkQualityGate`: 构造传入 `RtkGateConfig`（`fix_status_values`, `float_status_values`, `fix_sigma_xy_min=0.02`, `fix_sigma_z_min=0.04`, `float_sigma_xy_min=0.5`, `float_sigma_z_min=1.0`, `use_float=true`, `fix_cov_max_xy=0.25`, `float_cov_max_xy=2.5`）；方法 `std::optional<RtkMeasurement> filter(const RawNavSatInput& raw, const GeoConverter& geo)`（若原未初始化且收到有效 Fix 则先由调用方设原点）。

- [ ] **Step 1: 搭建 `rtk_slam_backend` 包骨架与先失败测试 `test/test_core_math.cpp`**
  - `test_geo_converter_roundtrip`：验证 `LocalCartesian` 局部 ENU 与米级位移精度 `< 1e-6 m`。
  - `test_lever_arm_jacobian_matches_numerical`：在随机大俯仰/横滚 `gtsam::Pose3`（含 `15°` pitch / `12°` roll）与杆臂 `[0.15, -0.05, 0.35]` 下，对比 `RtkLeverArmFactor::evaluateError` 解析雅可比与 `gtsam::numericalDerivative11`，断言最大元素误差 `< 1e-6`。
  - `test_1hz_rtk_with_time_offset_and_pitch`：构造 10 Hz 四足俯仰运动（1.5 m/s, $15^\circ$ 振幅）+ 1 Hz RTK + `time_offset_gnss = 0.10 s`，验证 `LioInterpolator::computeEffectiveLeverArm` 归算后代入单因子优化，反解出的关键帧位姿与真值误差 `< 0.02 m`。
  - `test_nan_zero_cov_and_out_of_order_rtk`（**锁定 Review Focus #1**）：输入 `NaN` 经纬度、`Inf` 高程、零方差 `[0,0,0]` 的 Fix 帧、负方差帧、时间戳倒退帧，断言 `NaN`/`Inf`/乱序均返回 `std::nullopt`，零方差 Fix 帧被安全钳位至 `sigma = (0.02, 0.02, 0.04)`。
- [ ] **Step 2: 编译运行测试确认失败**
  - Run: `colcon build --packages-select rtk_slam_backend && colcon test --packages-select rtk_slam_backend`
  - Expected: FAIL。
- [ ] **Step 3: 实现 `geo_converter`, `lio_interpolator`, `rtk_lever_arm_factor`, `rtk_quality_gate`**
  - `RtkLeverArmFactor` 严格采用解析雅可比 $J = [-R_k[\mathbf{l}_{\text{eff}}]_\times,\; R_k]$（遵循 GTSAM 4.2 右扰动约定）。
  - `LioInterpolator` 在时间窗口内使用 `gtsam::Pose3::interpolateRt`（平移线性 + 旋转 SLERP），支持 1–10 Hz 任意 RTK 频率与显式 `time_offset_gnss`。
- [ ] **Step 4: 重新编译并验证测试全部通过**
  - Run: `colcon build --packages-select rtk_slam_backend --cmake-args -DCMAKE_BUILD_TYPE=Release && colcon test --packages-select rtk_slam_backend && colcon test-result --verbose`
  - Expected: 4/4 tests PASS。
- [ ] **Step 5: 更新 `PROGRESS.md` 并提交**

---

### Task 5: 后端 4-DoF 重力约束初始化器与抗持续 NLOS 距离界重捕获状态机

**Files:**
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/global_initializer.hpp`, `src/global_initializer.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/recapture_manager.hpp`, `src/recapture_manager.cpp`
- Test: `ros2_ws/src/rtk_slam_backend/test/test_init_and_recapture.cpp`

**Interfaces:**
- Consumes: `RtkMeasurement`, `RtkTier`（来自 Task 4）。
- Produces:
  - `class GlobalInitializer`: 构造传入 `InitConfig`（`min_travel_m=3.0`, `min_samples=10`, `max_rmse_xy=0.15`, `lever_arm_imu`）；方法 `void addSample(const gtsam::Pose3& T_odom_imu, const Eigen::Vector3d& rtk_enu); std::optional<gtsam::Pose3> tryInitialize();`（返回严格 4-DoF $T_{\text{map}}^{\text{odom}}$：仅含 $R_z(\psi)$ 与平移，Roll=Pitch=0）。
  - `enum class GateDecision { kAcceptNormal, kAcceptRecapture, kReject };`
  - `struct RecaptureOutput { GateDecision decision; std::vector<RtkMeasurement> confirmed_batch; };`
  - `class RecaptureManager`: 构造传入 `RecaptureConfig`（`jump_base_m=0.30`, `jump_rate_mps=0.05`, `chi2_thresh=11.34`, `outage_timeout_s=5.0`, `confirm_count=5`, `drift_ratio=0.05`, `drift_margin_m=0.50`, `lever_arm_imu`）；方法 `RecaptureOutput evaluate(const RtkMeasurement& meas, const gtsam::Pose3& T_map_odom, const gtsam::Pose3& T_odom_imu, const gtsam::Pose3& est_T_map_imu, const Eigen::Matrix<double,6,6>& pose_cov, double cumulative_lio_dist);`

- [ ] **Step 1: 编写先失败的单元测试 `test/test_init_and_recapture.cpp`**
  - `test_4dof_init_preserves_gravity`（**锁定 Review Focus #2**）：构造 4 m 弧线轨迹、真实航向 $137^\circ$、带 `[0.15, 0.0, 0.35]` m 杆臂与 `±0.05 m` 垂向噪声的 Fix 样本，断言 `tryInitialize()` 返回的 `T_map_odom` 满足 `|roll| < 1e-9`, `|pitch| < 1e-9`, `|yaw_err| < 0.5°`, `xy_err < 0.03 m`；并验证带 1 m 污染点时因 `rmse_xy > 0.15 m` 拒绝对齐。
  - `test_layer2_blocks_single_multipath_jump`：在正常轨迹中插入单帧 3 m 多径跳变，断言返回 `kReject`。
  - `test_sustained_nlos_blocked`（**锁定 Review Focus #3A**）：模拟 Zone B 城市峡谷——5 m 行程内连续 7 秒（7 帧，超过 `T_outage=5.0 s`）注入 4.0 m 欺骗性低方差假固定解，断言因 `4.0 m > 0.05 * 5.0 + 0.50 = 0.75 m` 全部返回 `kReject`。
  - `test_post_tunnel_recapture_converges_gate`（**锁定 Review Focus #3B**）：模拟 Zone C 50 m 隧道失锁 40 s（期间 LIO 漂移 1.5 m），驶出后连续 5 帧真实 Fix 相对 LIO 一致且 `1.5 m <= 0.05 * 50.0 + 0.50 = 3.0 m`，断言前 4 帧缓冲等待、第 5 帧返回 `kAcceptRecapture` 且 `confirmed_batch.size() == 5`。
- [ ] **Step 2: 运行测试确认失败**
  - Run: `colcon test --packages-select rtk_slam_backend --ctest-args -R test_init_and_recapture`
  - Expected: FAIL。
- [ ] **Step 3: 实现 `GlobalInitializer` 与 `RecaptureManager`**
  - `GlobalInitializer`：2D SVD (Umeyama) 求 $(R_z(\psi), t_x, t_y)$ + 中值高程 $t_z$ + 3 次含 3D 杆臂的 Gauss-Newton 4-DoF 精化。
  - `RecaptureManager`：Layer 2 显式使用 $R_{\text{map}}^{\text{odom}}$ 旋转含杆臂的 LIO 天线增量；Layer 3 在正常态执行马氏距离 $\chi^2$ 门控，失锁超 `5.0 s` 切入重捕获状态机（两两 LIO 相对一致 × `confirm_count` + 距离界漂移包络双重门禁）。
- [ ] **Step 4: 编译并通过全部测试**
  - Run: `colcon build --packages-select rtk_slam_backend --cmake-args -DCMAKE_BUILD_TYPE=Release && colcon test --packages-select rtk_slam_backend && colcon test-result --verbose`
  - Expected: 全部 PASS。
- [ ] **Step 5: 更新 `PROGRESS.md` 并提交**

---

### Task 6: 后端 iSAM2 因子图引擎、重力约束、GICP 回环、稠密轨迹导出与 ROS 2 节点

**Files:**
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/pose_graph_manager.hpp`, `src/pose_graph_manager.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/include/rtk_slam_backend/trajectory_exporter.hpp`, `src/trajectory_exporter.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/src/rtk_slam_backend_node.cpp`
- Create: `ros2_ws/src/rtk_slam_backend/launch/rtk_slam.launch.py`
- Test: `ros2_ws/src/rtk_slam_backend/test/test_pose_graph_and_export.cpp`

**Interfaces:**
- Consumes: Task 3 的 `/lio/odom` + `/lio/cloud_body`，Task 4–5 的全部核心类，以及 `/gnss/fix`。
- Produces:
  - ROS 2 可执行节点 `rtk_slam_backend_node` 与统一启动文件 `rtk_slam.launch.py`（接收 `config_file` 与 `use_sim_time` 参数）
  - TF: `map -> odom`（支持可配置 slewing 平滑）
  - Topics: `/rtk_slam/odom_global` (`nav_msgs/msg/Odometry`), `/rtk_slam/map_cloud` (`sensor_msgs/msg/PointCloud2`)
  - Artifacts: `<output_dir>/enu_origin.json`, `<output_dir>/traj_online.txt`, `<output_dir>/traj_offline.txt`

- [ ] **Step 1: 编写先失败的集成测试 `test/test_pose_graph_and_export.cpp`**
  - `test_post_tunnel_huber_isam2_recapture_no_stall`（**锁定 Review Focus #3C**）：构建 80 个关键帧合成闭环——前 20 帧有 Fix，中间 50 帧失锁并累积 1.5 m 漂移，最后 10 帧以 `kAcceptRecapture` 接入 `RtkLeverArmFactor` + `Huber(2.8)` + 强制重线性化；断言末端位姿残差 `< 0.05 m`（证明无 Cauchy 卡死）、且初始弱 `PriorFactor` 在接入 5 个 RTK 因子后已被 `removeFactorIndices` 正式移除。
  - `test_gravity_attitude_factor_prevents_map_tilt`：对 50 m 直线轨迹注入 `0.25 m` 垂向 RTK 噪声与 `[0.15, 0.0, 0.35]` m 杆臂，验证加入 `Pose3AttitudeFactor` 后所有关键帧 Roll/Pitch 漂移均 `< 1.0°`。
  - `test_dense_offline_backfill_and_enu_origin_export`（**锁定 Review Focus #5**）：模拟前 3 m 缓冲期（未初始化）+ 后续 10 m 运行，触发 `finalizeAndExport()` 执行全量 `LevenbergMarquardtOptimizer` 并应用非单位 `T_imu_eval_base`；断言 `enu_origin.json` 字段完整、`traj_offline.txt` 包含初始化前首帧时间戳且时间戳严格单调递增、转换偏移精确等于 `T_imu_eval_base`。
- [ ] **Step 2: 运行测试确认失败**
  - Run: `colcon test --packages-select rtk_slam_backend --ctest-args -R test_pose_graph_and_export`
  - Expected: FAIL。
- [ ] **Step 3: 实现 `PoseGraphManager`、`TrajectoryExporter` 与 `rtk_slam_backend_node` + `rtk_slam.launch.py`**
  - `PoseGraphManager`：`ISAM2` 参数 `relinearizeThreshold=0.1, relinearizeSkip=1`；缓冲期结束后回填全部前序关键帧并建图；记录初始 `PriorFactor` 索引并在累计 5 个 RTK 因子后移除；每关键帧加 `Pose3AttitudeFactor`（Roll/Pitch $\sigma = 0.8^\circ$）；RTK 因子统一包裹 `Huber::Create(2.8)`，重捕获批次传入 `ISAM2UpdateParams` 强制重线性化；点云回环使用半径搜索 + 体素 GICP + `Cauchy::Create(2.8)`；退出时跑全图 `LevenbergMarquardtOptimizer`。
  - `rtk_slam_backend_node`：订阅 `/lio/odom`, `/lio/cloud_body`, `/gnss/fix`，支持离线 `use_sim_time` 与正常关闭信号（`SIGINT`/服务触发）安全落盘 `traj_offline.txt`。
- [ ] **Step 4: 编译并通过全部 C++ 单元测试**
  - Run: `colcon build --packages-select rtk_slam_backend --cmake-args -DCMAKE_BUILD_TYPE=Release && colcon test --packages-select rtk_slam_backend && colcon test-result --verbose`
  - Expected: 全部 PASS。
- [ ] **Step 5: 更新 `PROGRESS.md` 并提交**

---

### Task 7: `rtk-slam-dataset` 数据瘦身探查与 4 组基线定量评测（Phase 2 验收门禁）

**Files:**
- Create: `D:\RTK_SLAM\scripts\slim_and_inspect_bag.py`
- Create: `D:\RTK_SLAM\configs\rtk_slam_dataset.yaml`
- Create: `D:\RTK_SLAM\results\phase2_dataset_benchmark.md`
- Modify: `D:\RTK_SLAM\PROGRESS.md`

**Interfaces:**
- Consumes: Task 3 (`fast_lio`) 与 Task 6 (`rtk_slam_backend`) 的统一 `rtk_slam.launch.py`，以及 `Willyzw/rtk-slam-eval` 官方评测套件。
- Produces: 可复现的 Phase 2 定量评测报表（无 SE(3) 对齐全局检查点 RMSE，含在线/离线与消融对照）。

- [ ] **Step 1: 拉取 `Willyzw/rtk-slam-eval` 到 `data/rtk-slam-eval` 并核查 `calib.yaml` 与 `eval/coords.py`**
  - 精确核验 `calib.yaml` 中的 $T_{\text{imu}}^{\text{lidar}}$、GNSS 杆臂、$T_{\text{imu}}^{\text{eval\_base}}$，以及 `eval/coords.py` 对 `enu_origin.json` 和高程基准（椭球高 vs 正高）的约定。
- [ ] **Step 2: 编写 `scripts/slim_and_inspect_bag.py` 并处理 `stadtgarten_seq1.db3` 与 `construction_seq1.db3`**
  - 下载单个原始 `.db3` → 用 `ros2 bag` 过滤掉 `/camera/...` 仅保留 `/livox/points`, `/livox/imu`, `/gnss/fix`（体积由 ~30 GB 缩至 ~2 GB）→ 打印字段/时间戳单位/IMU 加速度模长（判断 $g$ vs $\text{m/s}^2$）/`NavSatFix` 状态码与协方差分布 → **立即删除原始大包**释放磁盘。
- [ ] **Step 3: 编写 `configs/rtk_slam_dataset.yaml`（严格填入探查与 `calib.yaml` 实测值）**
  - 开启 `deskew_enable: true`，订阅 `/livox/points`，配置准确 `imu_acc_scale`、外参、3D 杆臂、`T_imu_eval_base` 与 `NavSatFix` 状态映射。
- [ ] **Step 4: 在 `stadtgarten_seq1` 与 `construction_seq1` 上跑通 4 组对照并调用官方 `eval/eval.py`**
  1. `Standalone RTK`
  2. `Pure FAST-LIO2`（关闭 RTK 因子，仅起点 4-DoF 对齐）
  3. `Naive RTK-SLAM`（关闭 3D 杆臂 + 关闭第 2/3 层门控）
  4. `Proposed RTK-SLAM (Online & Offline)`（完整系统，同时额外记录 `use_float: true` vs `false` 消融）
- [ ] **Step 5: 核查 Phase 2 验收门禁并归档 `results/phase2_dataset_benchmark.md`**
  - 门禁：两条序列的**无 SE(3) 对齐全局 RMSE** 均显著优于纯 RTK 与纯 FAST-LIO2（目标分米级以内），`traj_online.txt` 无发散跳变。
- [ ] **Step 6: 更新 `PROGRESS.md`（标记 Phase 2 完成）并提交**

---

## Phase 3：四足机器人 Gazebo 仿真与可控 RTK 退化验证

### Task 8: 可控 RTK 退化与多径欺骗仿真节点（`rtk_sim_degrader`）

**Files:**
- Create: `ros2_ws/src/rtk_sim_degrader/package.xml`, `setup.py`, `rtk_sim_degrader/degrader_core.py`, `rtk_sim_degrader/degrader_node.py`
- Create: `D:\RTK_SLAM\configs\sim_degrader_4zone.yaml`
- Test: `ros2_ws/src/rtk_sim_degrader/test/test_degrader_core.py`

**Interfaces:**
- Consumes: Gazebo 真值位姿话题 `/sim/ground_truth/odom` (`nav_msgs/msg/Odometry`) 与 `configs/sim_degrader_4zone.yaml`（原点 LLA、真实 3D 杆臂 `[0.15, 0.0, 0.35]`、3D 空间围栏、噪声/跳变/欺骗协方差剧本、固定随机种子）。
- Produces: `/gnss/fix` (`sensor_msgs/msg/NavSatFix`, 1–10 Hz 可配) 与真值记录文件 `sim_gt_base.txt`（TUM 格式，与仿真 ENU 原点严格一致）。

- [ ] **Step 1: 编写先失败的单元测试 `test/test_degrader_core.py`**
  - `test_zone_a_open_sky_noise_and_lever_arm`：验证在非零俯仰真值下，杆臂变换后的天线 ENU 再转 WGS84 LLA 精确匹配理论值，且 1000 样本水平 RMSE 符合 `0.008 m` 级 specs。
  - `test_zone_b_spoofed_sustained_nlos`：验证进入 Zone B 后可确定性触发持续 `>= 6 s` 的 5 m NLOS 跳变，且上报 `STATUS_GBAS_FIX` + 虚假偏小协方差 `0.02^2`。
  - `test_zone_c_complete_denial`：验证进入 Zone C 隧道围栏期间输出 `STATUS_NO_FIX`（或静默断连），驶出后恢复 `RTK_FIX`。
- [ ] **Step 2: 运行测试确认失败**
  - Run: `pytest ros2_ws/src/rtk_sim_degrader/test/test_degrader_core.py -v`
  - Expected: FAIL。
- [ ] **Step 3: 实现 `degrader_core.py`（纯逻辑 + 确定性 RNG + `pyproj`/GeographicLib 转换）与 ROS 2 节点 `degrader_node.py`**
  - 同步编写 `configs/sim_degrader_4zone.yaml` 定义 Zone A/B/C/D 围栏坐标。
- [ ] **Step 4: 编译并通过测试**
  - Run: `colcon build --packages-select rtk_sim_degrader && pytest ros2_ws/src/rtk_sim_degrader/test/test_degrader_core.py -v`
  - Expected: 3/3 tests PASS。
- [ ] **Step 5: 更新 `PROGRESS.md` 并提交**

---

### Task 9: 四足 Gazebo 仿真搭建（CHAMP + Go2 + 40 线雷达 + 4 区世界）与全工况消融验收（Phase 3 验收门禁）

现行入口 `sim_quadruped.launch.py` 的默认 `wheeled_proxy` 复现历史四区数据，`model:=champ_go2` 从独立 overlay 加载固定版本的 Go2 与 CHAMP。下列任务为设计验收目标，各项实测范围见[仿真报告](../results/phase3_sim_benchmark.md)。

**Files:**
- Create: `ros2_ws/src/quadruped_sim_bringup/`（`package.xml`, `CMakeLists.txt`, `urdf/go2_rtk_lidar.xacro`, `worlds/rtk_4zone_campus.world`, `launch/sim_quadruped.launch.py`, `scripts/patrol_waypoints.py`）
- Create: `D:\RTK_SLAM\configs\sim_quadruped.yaml`
- Create: `D:\RTK_SLAM\scripts\eval_sim_benchmark.py`
- Create: `D:\RTK_SLAM\results\phase3_sim_benchmark.md`
- Modify: `D:\RTK_SLAM\PROGRESS.md`

**Interfaces:**
- Consumes: Task 3 (`fast_lio`)、Task 6 (`rtk_slam_backend`)、Task 8 (`rtk_sim_degrader`) 及 CHAMP + Unitree Go2 ROS 2 Humble 源码包。
- Produces: 可一键复现的四足 Gazebo 4 区仿真与自动巡航验证脚本、全量定量对比与消融报告 `results/phase3_sim_benchmark.md`。

- [ ] **Step 1: 在 `ros2_ws/src/` 引入 ROS 2 Humble 版 CHAMP + Go2 描述包并定制 `urdf/go2_rtk_lidar.xacro`**
  - 挂载 40 线 10 Hz `libgazebo_ros_velodyne_laser.so`（水平点数默认 `440`，可按 WSL2 CPU RTF 调至 `360–512`）、200 Hz `libgazebo_ros_imu_sensor.so`、真实非零 3D 杆臂 `gnss_ant_link`（相对 `imu_link` 为 `[0.15, 0.0, 0.35]` m）、以及 `libgazebo_ros_p3d.so` 发布 `/sim/ground_truth/odom`。
  - **关键配置**：在 launch 中关闭 `champ_base` / `state_estimation_node` 的 `odom -> base_link` TF 广播，用 `ros2 run tf2_tools view_frames` 验证 TF 树无双父节点冲突。
- [ ] **Step 2: 搭建低面数 4 区世界 `worlds/rtk_4zone_campus.world` 与自动巡航脚本 `patrol_waypoints.py`**
  - 场景包含：Zone A 开阔广场（含标志立柱供 LiDAR 几何约束）→ Zone B 两侧楼宇峡谷 → Zone C 35 m 封闭下穿隧道 → Zone D 连续 10° 起伏坡道与减速带 → 闭环返回起点；关闭高耗阴影确保 WSL2 CPU 实时因子 ≥ 0.5。
- [ ] **Step 3: 编写 `configs/sim_quadruped.yaml`（与真机完全同构）并跑通全闭环录制**
  - 设 `use_sim_time: true`, `deskew_enable: false`, `scan_line: 40`，填入 URDF 精确 $T_{\text{base}}^{\text{imu}}$、$T_{\text{imu}}^{\text{lidar}}$ 与 3D 杆臂。
  - 录制标准仿真测试包（便于完全确定性地跑消融对比，消除不同仿真 run 间的轨迹差异）。
- [ ] **Step 4: 运行 `scripts/eval_sim_benchmark.py` 完成 4 组全工况定量与消融验收**
  1. 完整系统（Full Proposed RTK-SLAM）
  2. 消融 A：关闭 3D 杆臂补偿（`lever_arm = [0,0,0]`）——重点对比 Zone D 坡道/步态误差
  3. 消融 B：关闭第 2/3 层粗差与距离界重捕获门控——重点对比 Zone B 持续 6 s 欺骗性 5 m NLOS 下的轨迹污染
  4. 消融 C：纯 FAST-LIO2（无 RTK）
- [ ] **Step 5: 核查 Phase 3 全部定量门禁并归档 `results/phase3_sim_benchmark.md`**
  - 门禁核对：
    - Zone A 开阔区绝对 RMSE **≤ 0.05 m**；
    - 全程闭环（含多径、6 s 假固定解、长隧道失锁）全局 RMSE **≤ 0.20 m**；
    - Zone B 5 m 欺骗性跳变剔除率 **≥ 95%**，最大瞬时偏差较消融 B 下降 **≥ 80%**；
    - 局部 `odom -> base_link` 相邻帧无超过 **0.05 m** 非物理跳变；
    - Zone D 开启 3D 杆臂补偿显著优于关闭。
- [ ] **Step 6: 清理临时文件、更新 `PROGRESS.md`（标记 Phase 3 完成，整理 Phase 4 真机录制指南入口）并提交**
