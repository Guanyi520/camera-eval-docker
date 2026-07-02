# Camera Eval Docker Release

这是摄像头性能评估网页的 Docker 发布包。目录内已经包含
`src/camera_eval_pkg` 源码副本，构建时会在镜像内创建 ROS2 工作区：

```text
/home/camera/ros2_ws
```

如果要发布到 GitHub，可以把当前 `camera_eval_docker_release` 目录作为仓库根目录上传。
测试员只需要安装 Docker，clone 这个仓库后按下面的构建和运行命令操作。

## 发布前检查清单

- 确认 `src/camera_eval_pkg/package.xml` 和 `setup.py` 中的维护者姓名、
  邮箱是当前发布使用的真实联系方式。
- 确认 `LICENSE`、`package.xml` 和 `setup.py` 的许可证一致。当前发布副本按
  ROS 常见做法填写为 `Apache-2.0`。
- 根据实际发布节奏更新 `package.xml`、`setup.py` 版本号和 Docker 镜像 tag。
- 发布前检查 `results/`、`resultsnew/`、`images/`、`ros_logs/`、ROS bag 等
  运行产物，不要提交设备数据、内部路径、测试图片或日志。
- 在目标硬件或等效环境中至少跑通一次 USB 相机模式或外部 ROS Topic 模式。

容器默认启动：

```bash
python3 /home/camera/ros2_ws/src/camera_eval_pkg/camera_eval_web/server.py --host ${BIND_HOST:-127.0.0.1} --port ${PORT:-8088}
```

网页地址默认是：

```text
http://127.0.0.1:8088/
```

## 安全说明

- USB 相机模式会把宿主机视频设备传入容器，脚本还会使用 `--network host`、
  `--device` 和本地目录挂载。只运行来自可信来源的镜像和代码。
- 使用 host network 时，网页会直接监听宿主机网络命名空间。默认
  `BIND_HOST=127.0.0.1`，只允许本机访问；只有在确实需要局域网访问时才设置
  `BIND_HOST=0.0.0.0`。如果需要对外开放，请先配置反向代理、TLS、认证和防火墙。
- `.env` 适合保存本机运行配置，已被 `.gitignore` 忽略；公开仓库只应提交
  `env.example`。
- 测试结果、图片、日志和 ROS bag 可能包含敏感环境信息。发布 issue、样例数据或
  release 附件前请先脱敏。
- 本项目面向测试和实验场景，不提供生产级访问控制、审计或隔离保证。

## 目录内容

```text
.
├── Dockerfile
├── docker-compose.yml
├── env.example
├── docker/entrypoint.sh
├── scripts/build-image.sh
├── scripts/run-usb-camera.sh
├── scripts/run-external-topic.sh
└── src/camera_eval_pkg/
```

运行结果会写入以下可挂载目录：

```text
results/     常规测试 CSV/YAML 结果
resultsnew/  网页端保存的新结果 JSON
images/      网页端保存的测试图片
ros_logs/    ROS 日志
```

## 构建镜像

先确认测试机已经安装 Docker：

```bash
docker --version
```

```bash
cd camera_eval_docker_release
./scripts/build-image.sh
```

等价的原生命令：

```bash
docker build -t camera-eval-web:humble .
```

镜像基于 `ros:humble-ros-base-jammy`，并安装 `cv_bridge`、`usb_cam`、
OpenCV、`v4l2-ctl` 等运行依赖。ROS package 元数据中也声明了 `usb_cam`
运行依赖，以便与镜像内依赖保持一致。默认还会通过 pip 安装可选且已固定版本的
`pupil-apriltags` AprilTag 后端；如果构建环境不能访问 PyPI，可以关闭它：

```bash
docker build --build-arg INSTALL_PUPIL_APRILTAG=false -t camera-eval-web:humble .
```

镜像默认以非 root 用户运行。`./scripts/build-image.sh` 会使用当前宿主用户的
UID/GID 作为容器用户，减少挂载 `results/`、`images/`、`ros_logs/` 时的权限问题。
如果手动使用 `docker build`，可以显式指定：

```bash
docker build \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  -t camera-eval-web:humble .
```

## USB 相机模式

适用于测试员直接把 USB 相机暴露给容器，默认设备是 `/dev/video0`。

```bash
./scripts/run-usb-camera.sh
```

脚本会使用：

```text
--network host
--device /dev/video0:/dev/video0
```

打开网页后，在测试页面里启用网页启动相机，设备保持 `/dev/video0`，
图像话题通常使用 `/image_raw`。

可覆盖常用参数：

```bash
PORT=8090 VIDEO_DEVICE=/dev/video2 ./scripts/run-usb-camera.sh
```

默认网页只监听本机：

```text
http://127.0.0.1:8088/
```

如果确实需要同一局域网其他机器访问网页，可以显式开放监听地址：

```bash
BIND_HOST=0.0.0.0 ./scripts/run-usb-camera.sh
```

## 外部 ROS Topic 模式

适用于宿主机或同一 ROS 网络里已经有相机节点在发布
`sensor_msgs/msg/Image`。

```bash
./scripts/run-external-topic.sh
```

网页中关闭“启动相机”，并把图像话题设置为外部发布的话题，例如
`/image_raw`。容器和外部 ROS 节点需要使用相同的 `ROS_DOMAIN_ID`。

```bash
ROS_DOMAIN_ID=12 ./scripts/run-external-topic.sh
```

## `--network host` 与 `-p` 的区别

推荐优先使用 `--network host`。ROS2 DDS 发现外部 topic 时通常需要容器
共享宿主机网络；使用 host network 时不要再加 `-p`，网页端口会按
`${BIND_HOST:-127.0.0.1}:${PORT:-8088}` 监听在宿主机网络上。

如果只需要把网页 HTTP 端口映射出来，可以使用 bridge 网络和 `-p`：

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

注意：bridge 网络下必须设置 `BIND_HOST=0.0.0.0`，否则服务只会监听容器内的
loopback。`-p` 只映射网页 HTTP 端口，不解决 ROS2 DDS 发现问题。需要读取宿主机
外部 ROS topic 时，仍建议使用 `--network host`。

## Docker Compose

如果使用 Compose，建议先复制一份 `.env`。Compose 的 `${VIDEO_DEVICE}`、
`${PORT}`、`${IMAGE_NAME}` 等变量会从 `.env` 或当前 shell 环境读取；
`env.example` 只是默认模板。

```bash
cp env.example .env
```

USB 相机，host network：

```bash
docker compose --profile usb up --build
```

外部 ROS topic，host network：

```bash
docker compose --profile external up --build
```

USB 相机，HTTP 端口映射模式：

```bash
docker compose --profile usb-ports up --build
```

## 环境变量

可参考 `env.example`。脚本会自动读取发布目录下的 `.env`，也可以直接在命令
前临时设置变量。

```text
IMAGE_NAME        镜像名，默认 camera-eval-web:humble
CONTAINER_NAME    容器名，默认 camera-eval-web
PORT              网页端口，默认 8088
BIND_HOST         监听地址，默认 127.0.0.1；局域网访问可设 0.0.0.0
VIDEO_DEVICE      USB 相机设备，默认 /dev/video0
ROS_DOMAIN_ID     ROS2 域 ID，默认 0
ROS_LOCALHOST_ONLY 默认 0
RMW_IMPLEMENTATION 默认 rmw_fastrtps_cpp
INSTALL_PUPIL_APRILTAG 构建时是否安装 pupil-apriltags，默认 true
PUPIL_APRILTAG_VERSION pupil-apriltags 版本，默认 1.0.4.post11
USER_UID/USER_GID 构建镜像内非 root 用户的 UID/GID
VIDEO_GROUP_ID    Compose USB profile 额外加入的视频设备组 ID
```

## 常见检查

确认 USB 设备存在：

```bash
ls -l /dev/video0
```

确认外部图像话题存在：

```bash
source /opt/ros/humble/setup.bash
ros2 topic list
ros2 topic info /image_raw
```

确认容器也能发现外部 ROS topic：

```bash
docker run --rm -it \
  --network host \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e ROS_LOCALHOST_ONLY=0 \
  camera-eval-web:humble \
  bash -lc "source /opt/ros/humble/setup.bash && ros2 topic list"
```

如果宿主机能看到 topic、容器看不到，优先检查 `ROS_DOMAIN_ID`、
`ROS_LOCALHOST_ONLY` 和 RMW/DDS 实现是否一致。

端口冲突时换端口：

```bash
PORT=8090 ./scripts/run-external-topic.sh
```
