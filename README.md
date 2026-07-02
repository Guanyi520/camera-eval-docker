# Camera Eval Docker

Camera Eval Docker is a Dockerized ROS 2 Humble web application for camera
performance evaluation. It packages the ROS 2 nodes, web UI, and runtime
dependencies needed to run camera tests from a browser.

The default web address is:

```text
http://127.0.0.1:8088/
```

## Features

- Browser-based camera evaluation UI
- ROS 2 Humble runtime inside Docker
- USB camera mode with `usb_cam`
- External ROS image topic mode
- Evaluation pages for response time, AprilGrid calibration, sharpness, MTF50,
  IR fill, SNR, and dynamic range
- Persistent output folders for results, saved images, and ROS logs

## Requirements

- Ubuntu/Linux host recommended
- Docker
- Optional: Docker Compose plugin
- Optional for USB camera mode: a V4L2 device such as `/dev/video0`

Check Docker:

```bash
docker --version
docker ps
```

If `docker ps` reports a permission error, either run Docker commands with
`sudo` or add your user to the Docker group:

```bash
sudo usermod -aG docker "$USER"
```

Log out and back in, or reboot, then run `docker ps` again.

## Quick Start

Clone the repository:

```bash
git clone https://github.com/Guanyi520/camera-eval-docker.git
cd camera-eval-docker
```

Build the image:

```bash
./scripts/build-image.sh
```

If your network cannot access PyPI, disable the optional `pupil-apriltags`
package during build:

```bash
INSTALL_PUPIL_APRILTAG=false ./scripts/build-image.sh
```

Start the web app without launching a USB camera:

```bash
./scripts/run-external-topic.sh
```

Open:

```text
http://127.0.0.1:8088/
```

Press `Ctrl+C` in the terminal to stop the container.

## Run With a USB Camera

Check that the device exists:

```bash
ls -l /dev/video0
```

Start the container:

```bash
./scripts/run-usb-camera.sh
```

Open the web UI and enable camera startup on the test page. The default camera
device is `/dev/video0`, and the usual image topic is:

```text
/image_raw
```

Use another video device if needed:

```bash
VIDEO_DEVICE=/dev/video2 ./scripts/run-usb-camera.sh
```

## Run With an External ROS Topic

Use this mode when a camera node is already publishing a
`sensor_msgs/msg/Image` topic on the host or in the same ROS network.

```bash
./scripts/run-external-topic.sh
```

In the web UI, keep camera startup disabled and set the image topic to the
external topic, for example:

```text
/image_raw
```

The container and the external ROS node must use the same `ROS_DOMAIN_ID`:

```bash
ROS_DOMAIN_ID=12 ./scripts/run-external-topic.sh
```

## Docker Compose

Copy the example environment file:

```bash
cp env.example .env
```

USB camera with host networking:

```bash
docker compose --profile usb up --build
```

External ROS topic with host networking:

```bash
docker compose --profile external up --build
```

USB camera with HTTP port mapping:

```bash
docker compose --profile usb-ports up --build
```

If your Docker Compose installation does not support `docker compose`, install
the Docker Compose plugin or use the script-based workflow above.

## Configuration

The scripts read optional overrides from `.env` in the repository root. Start
from:

```bash
cp env.example .env
```

Common variables:

| Variable | Default | Description |
| --- | --- | --- |
| `IMAGE_NAME` | `camera-eval-web:humble` | Docker image name |
| `CONTAINER_NAME` | `camera-eval-web` | Docker container name |
| `PORT` | `8088` | Web UI port |
| `BIND_HOST` | `127.0.0.1` | Web UI bind address |
| `VIDEO_DEVICE` | `/dev/video0` | USB camera device |
| `ROS_DOMAIN_ID` | `0` | ROS 2 domain ID |
| `ROS_LOCALHOST_ONLY` | `0` | ROS 2 localhost-only mode |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | ROS middleware implementation |
| `INSTALL_PUPIL_APRILTAG` | `true` | Install optional AprilTag backend |
| `PUPIL_APRILTAG_VERSION` | `1.0.4.post11` | Optional AprilTag backend version |
| `USER_UID` / `USER_GID` | current user in script build | Container user ID/group ID |
| `VIDEO_GROUP_ID` | `44` in Compose | Extra group for USB camera access |

To allow other machines on the same trusted LAN to access the web UI:

```bash
BIND_HOST=0.0.0.0 ./scripts/run-usb-camera.sh
```

## Output Files

Runtime outputs are written to host-mounted folders:

```text
results/      CSV/YAML test results
resultsnew/   JSON results saved from the web UI
images/       saved test images
ros_logs/     ROS logs
```

These folders are ignored by Git.

## Manual Docker Commands

The scripts are the recommended path. If you need to run Docker manually, build
with:

```bash
docker build \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  -t camera-eval-web:humble .
```

For HTTP port mapping with bridge networking, the service must bind to
`0.0.0.0` inside the container:

```bash
docker run --rm -it \
  --name camera-eval-web \
  --device /dev/video0:/dev/video0 \
  -p 8088:8088 \
  -e PORT=8088 \
  -e BIND_HOST=0.0.0.0 \
  -e ROS_LOG_DIR=/home/camera/ros2_ws/ros_logs \
  -v "$PWD/results:/home/camera/ros2_ws/results" \
  -v "$PWD/resultsnew:/home/camera/ros2_ws/resultsnew" \
  -v "$PWD/images:/home/camera/ros2_ws/images" \
  -v "$PWD/ros_logs:/home/camera/ros2_ws/ros_logs" \
  camera-eval-web:humble
```

Port mapping exposes only the HTTP UI. For ROS 2 DDS discovery across the host
network, host networking is usually easier:

```bash
./scripts/run-external-topic.sh
```

## Troubleshooting

Docker permission error:

```text
permission denied while trying to connect to the docker API
```

Run with `sudo`, or add your user to the Docker group and log in again.

Port already in use:

```bash
PORT=8090 ./scripts/run-external-topic.sh
```

Then open:

```text
http://127.0.0.1:8090/
```

USB camera not found:

```bash
ls -l /dev/video*
VIDEO_DEVICE=/dev/video2 ./scripts/run-usb-camera.sh
```

External ROS topic is not visible in the container:

```bash
source /opt/ros/humble/setup.bash
ros2 topic list
ros2 topic info /image_raw
```

Make sure the host node and container use the same `ROS_DOMAIN_ID`,
`ROS_LOCALHOST_ONLY`, and compatible RMW/DDS settings.

## Project Structure

```text
.
├── Dockerfile
├── docker-compose.yml
├── env.example
├── docker/
│   └── entrypoint.sh
├── scripts/
│   ├── build-image.sh
│   ├── run-external-topic.sh
│   └── run-usb-camera.sh
└── src/
    └── camera_eval_pkg/
```

## Security Notes

- The web app is intended for trusted lab and test environments.
- The default bind address is `127.0.0.1`.
- Set `BIND_HOST=0.0.0.0` only on trusted networks.
- USB camera mode passes a host video device into the container.
- Test images, logs, and result files may contain sensitive environment data.

## License

This project is licensed under the Apache License 2.0. See [LICENSE](LICENSE).
