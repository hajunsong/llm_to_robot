#!/usr/bin/env bash
# sudo가 필요한 시스템 설치 (ROS 2 Jazzy, 두산 패키지 의존성, MuJoCo ros2_control, Ollama)
# 사용법: bash scripts/install_system.sh   (중간에 sudo 비밀번호 입력)
set -euo pipefail

# --- ROS 2 Jazzy apt 저장소 ---
sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt-get update

# --- ROS 2 Jazzy + 빌드 도구 ---
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions

# --- doosan-robot2 README의 의존성 ---
sudo apt-get install -y libpoco-dev libyaml-cpp-dev wget \
  ros-jazzy-control-msgs ros-jazzy-realtime-tools ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-gazebo-msgs ros-jazzy-moveit-msgs \
  dbus-x11 ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-move-group \
  ros-jazzy-example-interfaces

# --- MuJoCo(ros2_control), D435 외형, 카메라 메시지 ---
sudo apt-get install -y ros-jazzy-mujoco-ros2-control ros-jazzy-mujoco-ros2-control-plugins ros-jazzy-realsense2-description \
  ros-jazzy-cv-bridge ros-jazzy-image-transport

# --- 마커(AprilTag) 인식. 틀 장면에서만 쓴다 ---
python3 -m pip install --user --break-system-packages --no-deps pupil-apriltags

# --- rosdep ---
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths "$HOME/ros2_ws/src" --ignore-src --rosdistro jazzy -y

# --- Ollama ---
if ! command -v ollama >/dev/null 2>&1; then
  curl -fsSL https://ollama.com/install.sh | sh
fi

echo "설치 완료. 이후 빌드는 scripts/build_ws.sh 로 진행합니다."
