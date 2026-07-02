#!/usr/bin/env bash
set -euo pipefail

WS=${WS:-/home/camera/ros2_ws}
export HOME=${HOME:-/home/camera}
export PORT=${PORT:-8088}
export BIND_HOST=${BIND_HOST:-127.0.0.1}
export ROS_LOG_DIR=${ROS_LOG_DIR:-${WS}/ros_logs}

mkdir -p "${WS}/results" "${WS}/resultsnew" "${WS}/images" "${ROS_LOG_DIR}"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WS}/install/setup.bash" ]]; then
  source "${WS}/install/setup.bash"
fi
set -u

if [[ "$#" -eq 0 || "${1:-}" == "server" ]]; then
  if [[ "${1:-}" == "server" ]]; then
    shift
  fi
  exec python3 "${WS}/src/camera_eval_pkg/camera_eval_web/server.py" \
    --host "${BIND_HOST}" \
    --port "${PORT}" \
    "$@"
fi

exec "$@"
