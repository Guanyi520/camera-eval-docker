FROM ros:humble-ros-base-jammy

SHELL ["/bin/bash", "-c"]

ARG DEBIAN_FRONTEND=noninteractive
ARG INSTALL_PUPIL_APRILTAG=true
ARG PUPIL_APRILTAG_VERSION=1.0.4.post11
ARG USERNAME=camera
ARG USER_UID=1000
ARG USER_GID=1000

ENV WS=/home/camera/ros2_ws \
    HOME=/home/camera \
    PORT=8088 \
    BIND_HOST=127.0.0.1 \
    ROS_LOG_DIR=/home/camera/ros2_ws/ros_logs \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    libgl1 \
    libglib2.0-0 \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-opencv \
    python3-pip \
    python3-setuptools \
    ros-humble-cv-bridge \
    ros-humble-launch \
    ros-humble-launch-ros \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-usb-cam \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN if [[ "${INSTALL_PUPIL_APRILTAG}" == "true" ]]; then \
      python3 -m pip install --no-cache-dir --no-deps "pupil-apriltags==${PUPIL_APRILTAG_VERSION}"; \
    fi

RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd --uid "${USER_UID}" --gid "${USER_GID}" \
      --home-dir /home/camera --create-home --shell /bin/bash "${USERNAME}"

WORKDIR ${WS}

COPY src ./src
COPY docker ./docker

RUN mkdir -p results resultsnew images ros_logs \
    && chmod +x docker/entrypoint.sh \
    && source /opt/ros/humble/setup.bash \
    && colcon build --symlink-install --packages-select camera_eval_pkg \
    && chown -R "${USERNAME}:${USERNAME}" /home/camera

EXPOSE 8088

USER ${USERNAME}
ENTRYPOINT ["/home/camera/ros2_ws/docker/entrypoint.sh"]
CMD ["server"]
