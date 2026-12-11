#!/usr/bin/env bash
# 두산 ROS 2 워크스페이스 빌드 (sudo 불필요)
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$HOME/ros2_ws"
colcon build --symlink-install
echo "빌드 완료. 사용 전: source ~/ros2_ws/install/setup.bash"
