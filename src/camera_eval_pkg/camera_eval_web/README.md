# Camera Eval Web

This folder is the new web system entry for the camera evaluation package.
Implemented pages include response-time evaluation, AprilGrid calibration,
sharpness testing, MTF50 testing, IR fill testing, SNR testing, and dynamic
range testing.

Run:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOG_DIR=/tmp/ros_logs python3 src/camera_eval_pkg/camera_eval_web/server.py
```

Then open:

```text
http://127.0.0.1:8088/
```

SNR testing page:

```text
http://127.0.0.1:8088/snr.html
```

Sharpness testing page:

```text
http://127.0.0.1:8088/sharpness.html
```

MTF50 testing page:

```text
http://127.0.0.1:8088/mtf50.html
```

The response-time page starts the existing ROS2 node:

```bash
ros2 run camera_eval_pkg response_time_eval_node
```

The web layer does not reimplement the response-time algorithm. It passes
parameters to the existing node, subscribes to its ROS topics, streams the
published overlay image, and reads the node CSV/log output for per-sample data.

The node's response-time output topics are remapped into this web system's
namespace:

```text
/camera_eval_web/response_time/delay_ms
/camera_eval_web/response_time/average_delay_ms
/camera_eval_web/response_time/valid_samples
/camera_eval_web/response_time/overlay_image
```

This keeps the new web UI from consuming or polluting the original
`/response_time/*` topics used by direct CLI runs or the older frontend.

Important parameters exposed by the page:

- `sample_count`
- `image_topic`
- `start_camera`
- `video_device`
- manual ROI values `roi_x`, `roi_y`, `roi_w`, `roi_h`
- optional OpenCV stopwatch window display

## Sharpness testing

The sharpness page starts the existing ROS2 node:

```bash
ros2 run camera_eval_pkg sharpness_eval_node
```

The web layer passes `image_topic`, `sample_count`, test distance, ambient lux,
ROI parameters, and camera launch options to the node. The page displays a
movable and resizable ROI over the camera stream. The result topic and overlay
are remapped into the web namespace:

```text
/camera_eval_web/sharpness/laplacian_variance
/camera_eval_web/sharpness/overlay_image
```

Important parameters exposed by the sharpness page:

- `image_topic`
- `sample_count`
- test distance label
- ambient lux value
- manual ROI values `roi_x`, `roi_y`, `roi_w`, `roi_h`
- optional web-launched camera settings

## MTF50 testing

The MTF50 page starts the existing ROS2 node:

```bash
ros2 run camera_eval_pkg mtf50_eval_node
```

The web layer passes `image_topic`, `capture_count`, test distance, ROI
parameters, and camera launch options to the node. The page displays a movable
and resizable ROI over the camera stream. The selected ROI is passed as explicit
`roi_x`, `roi_y`, `roi_w`, and `roi_h` values. The result topic and overlay are
remapped into the web namespace:

```text
/camera_eval_web/mtf50/value
/camera_eval_web/mtf50/overlay_image
```

Important parameters exposed by the MTF50 page:

- `image_topic`
- `sample_count` / node `capture_count`
- test distance label
- manual ROI values `roi_x`, `roi_y`, `roi_w`, `roi_h`
- optional web-launched camera settings

## SNR testing

The SNR page starts the existing ROS2 node:

```bash
ros2 run camera_eval_pkg snr_eval_node
```

The web layer passes `image_topic`, `sample_count`, ROI parameters, and camera
launch options to the node. The SNR node does not publish a result topic, so the
web bridge reads the node log output and CSV path, parses `Collected frame`,
`ROI`, `SNR`, and `SNR(dB)` lines, and returns those values from `/api/snr/status`.

Important parameters exposed by the SNR page:

- `image_topic`
- `sample_count`
- test distance label
- ambient lux value
- ROI mode: center ROI or manual ROI
- manual ROI values `roi_x`, `roi_y`, `roi_w`, `roi_h`
- optional web-launched camera settings

For center ROI mode, the page computes a centered rectangle and passes it to
`snr_eval_node` as explicit `roi_x`, `roi_y`, `roi_w`, and `roi_h` values. This
keeps rectangular ROI dimensions consistent with the preview while leaving the
node's SNR algorithm unchanged.
