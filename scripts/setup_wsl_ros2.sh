#!/usr/bin/env bash
set -euo pipefail

TARGET_USER="${1:-luyorke}"

echo "=== [0/5] Ensure default user ${TARGET_USER} & /etc/wsl.conf ==="
if ! id -u "${TARGET_USER}" >/dev/null 2>&1; then
  useradd -m -s /bin/bash -G sudo "${TARGET_USER}"
fi
echo "${TARGET_USER} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${TARGET_USER}"
chmod 440 "/etc/sudoers.d/${TARGET_USER}"
cat > /etc/wsl.conf <<EOF
[user]
default=${TARGET_USER}
[automount]
options="metadata"
EOF

echo "=== [1/5] Configure apt mirrors, locale & base tools ==="
export DEBIAN_FRONTEND=noninteractive
sed -i 's|https\?://archive.ubuntu.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g; s|https\?://security.ubuntu.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g; s|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list
cat > /etc/apt/apt.conf.d/99rtk-slam <<'APTEOF'
Acquire::http::Timeout "20";
Acquire::https::Timeout "20";
Acquire::Retries "3";
Acquire::ForceIPv4 "true";
APTEOF
apt-get update
apt-get install -y --no-install-recommends \
  locales software-properties-common curl gnupg2 lsb-release \
  build-essential cmake git git-lfs pkg-config ca-certificates wget unzip

locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "=== [2/5] Configure ROS 2 Humble apt repository (TUNA mirror) ==="
add-apt-repository -y universe
curl -fsSL http://mirrors.tuna.tsinghua.edu.cn/rosdistro/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg || \
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME}") main" \
  > /etc/apt/sources.list.d/ros2.list

apt-get update

echo "=== [3/5] Install ROS 2 Humble, CycloneDDS, GTSAM 4.2, GeographicLib, PCL, Gazebo 11 ==="
apt-get install -y --no-install-recommends \
  ros-humble-desktop \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-gtsam \
  ros-humble-pcl-conversions \
  ros-humble-pcl-ros \
  ros-humble-tf2-eigen \
  ros-humble-tf2-tools \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-velodyne-gazebo-plugins \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control \
  libgeographic-dev \
  geographiclib-tools \
  python3-geographiclib \
  libpcl-dev \
  libeigen3-dev \
  libyaml-cpp-dev \
  libgtest-dev \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-pytest \
  python3-pip \
  python3-numpy \
  python3-scipy \
  python3-yaml \
  python3-matplotlib

echo "=== [4/5] Initialize rosdep & default user shell environment ==="
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  rosdep init || true
fi

if id "${TARGET_USER}" >/dev/null 2>&1; then
  su - "${TARGET_USER}" -c "rosdep update" || true
  BASHRC="/home/${TARGET_USER}/.bashrc"
  touch "${BASHRC}"
  grep -qxF 'source /opt/ros/humble/setup.bash' "${BASHRC}" || echo 'source /opt/ros/humble/setup.bash' >> "${BASHRC}"
  grep -qxF 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' "${BASHRC}" || echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> "${BASHRC}"
  chown "${TARGET_USER}:${TARGET_USER}" "${BASHRC}"
fi

echo "=== [5/5] Done ==="
