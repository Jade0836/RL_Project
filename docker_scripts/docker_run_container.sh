#!/bin/bash
set -e
THISDIR=$(dirname "$(realpath "$0")")

IMAGE_NAME="rad_check_sim_image"
CNT_NAME="rad_check_sim_cnt"

EXTRA_ARGS=()
if [ -e /dev/dri ]; then
  EXTRA_ARGS+=(--device=/dev/dri:/dev/dri)
fi
if [ -e /dev/video0 ]; then
  EXTRA_ARGS+=(--device=/dev/video0:/dev/video0)
fi

xhost +local:root
docker run --rm -it --net=host \
	--env="DISPLAY=$DISPLAY" \
	--env="QT_X11_NO_MITSHM=1" \
	--env="XDG_RUNTIME_DIR=/tmp/runtime-root" \
	--volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
	--volume="$THISDIR/../src:/root/ros2_ws/src:rw" \
	"${EXTRA_ARGS[@]}" \
	--privileged \
	--name="$CNT_NAME" \
	--workdir "/root/ros2_ws" \
	"$IMAGE_NAME" \
	bash -lc "source /opt/ros/${ROS_DISTRO:-humble}/setup.bash && colcon build --symlink-install && source /root/ros2_ws/install/setup.bash && exec bash"

xhost -local:root
