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

# Refresh apt index first: packages.ros.org drops old .deb builds after each sync,
# so a stale index gives 404 on ros-humble-domain-bridge.
docker exec -it $CONTAINER_NAME bash -c "apt-get update && apt-get install -y ros-humble-domain-bridge" || {
  echo "Failed to install ros-humble-domain-bridge. If apt-get update shows a GPG/EXPKEYSIG error, the ROS apt key in the container is expired; see https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html (ros2-apt-source)."
  exit 1
}
docker exec -it $CONTAINER_NAME bash -c "cd /root && source .bashrc && cd /home/ws/ugv_ws && source install/setup.bash && colcon build --symlink-install --packages-select ugv_nav"
