#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
RELEASE_DIR=$(cd "${SCRIPT_DIR}/.." && pwd)

if [[ -f "${RELEASE_DIR}/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "${RELEASE_DIR}/.env"
  set +a
fi

IMAGE_NAME=${IMAGE_NAME:-camera-eval-web:humble}
CONTAINER_NAME=${CONTAINER_NAME:-camera-eval-web}
PORT=${PORT:-8088}
BIND_HOST=${BIND_HOST:-127.0.0.1}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}

mkdir -p \
  "${RELEASE_DIR}/results" \
  "${RELEASE_DIR}/resultsnew" \
  "${RELEASE_DIR}/images" \
  "${RELEASE_DIR}/ros_logs"

docker run --rm -it \
  --name "${CONTAINER_NAME}" \
  --network host \
  -e PORT="${PORT}" \
  -e BIND_HOST="${BIND_HOST}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
  -e ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY}" \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
  -e ROS_LOG_DIR=/home/camera/ros2_ws/ros_logs \
  -v "${RELEASE_DIR}/results:/home/camera/ros2_ws/results" \
  -v "${RELEASE_DIR}/resultsnew:/home/camera/ros2_ws/resultsnew" \
  -v "${RELEASE_DIR}/images:/home/camera/ros2_ws/images" \
  -v "${RELEASE_DIR}/ros_logs:/home/camera/ros2_ws/ros_logs" \
  "${IMAGE_NAME}"
