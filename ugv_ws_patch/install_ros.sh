#!/bin/bash

## TODO: install domain bridge!!
## Done!


bash ../../ugv_ws/ros2_humble.sh
# get docker container name
CONTAINER_NAME=$(docker ps --filter "name=ros_humble" --format "{{.Names}}")
if [ -z "$CONTAINER_NAME" ]; then
  echo "No running container found from ros:humble image. Please start the container first."
  exit 1
fi
echo "Found container from ros:humble image: $CONTAINER_NAME"

# Old images ship an expired ROS apt key (EXPKEYSIG F42ED6FBAB17C654), so apt keeps a
# stale index and packages.ros.org returns 404 for removed .deb builds.
# Replace the old key/source with the official ros2-apt-source package, then install.
docker exec -i $CONTAINER_NAME bash -s <<'EOF' || { echo "Failed to install ros-humble-domain-bridge."; exit 1; }
set -e
export DEBIAN_FRONTEND=noninteractive
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  echo "[install_ros] Replacing expired ROS apt key with ros2-apt-source..."
  # Remove old ROS source entries (they would conflict on Signed-By) and the old key
  grep -l "packages.ros.org" /etc/apt/sources.list.d/*.list 2>/dev/null | xargs -r rm -f
  rm -f /usr/share/keyrings/ros-archive-keyring.gpg
  apt-get update
  apt-get install -y curl ca-certificates
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
  CODENAME=$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})
  curl -fL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
  dpkg -i /tmp/ros2-apt-source.deb
  rm -f /tmp/ros2-apt-source.deb
fi
apt-get update
apt-get install -y ros-humble-domain-bridge
EOF
docker exec -it $CONTAINER_NAME bash -c "cd /root && source .bashrc && cd /home/ws/ugv_ws && source install/setup.bash && colcon build --symlink-install --packages-select ugv_nav"
