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
INSTALL_PUPIL_APRILTAG=${INSTALL_PUPIL_APRILTAG:-true}
PUPIL_APRILTAG_VERSION=${PUPIL_APRILTAG_VERSION:-1.0.4.post11}
USER_UID=${USER_UID:-$(id -u)}
USER_GID=${USER_GID:-$(id -g)}

docker build \
  --build-arg INSTALL_PUPIL_APRILTAG="${INSTALL_PUPIL_APRILTAG}" \
  --build-arg PUPIL_APRILTAG_VERSION="${PUPIL_APRILTAG_VERSION}" \
  --build-arg USER_UID="${USER_UID}" \
  --build-arg USER_GID="${USER_GID}" \
  -t "${IMAGE_NAME}" \
  "$@" \
  "${RELEASE_DIR}"
