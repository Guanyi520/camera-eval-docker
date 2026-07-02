from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')
    eval_node = LaunchConfiguration('eval_node')
    start_camera = LaunchConfiguration('start_camera')
    video_device = LaunchConfiguration('video_device')
    pixel_format = LaunchConfiguration('pixel_format')
    framerate = LaunchConfiguration('framerate')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    tag_family = LaunchConfiguration('tag_family')
    debug_image_topic = LaunchConfiguration('debug_image_topic')
    show_window = LaunchConfiguration('show_window')
    window_name = LaunchConfiguration('window_name')
    rows = LaunchConfiguration('rows')
    cols = LaunchConfiguration('cols')
    tag_size = LaunchConfiguration('tag_size')
    tag_spacing = LaunchConfiguration('tag_spacing')
    start_id = LaunchConfiguration('start_id')
    id_order = LaunchConfiguration('id_order')
    id_origin = LaunchConfiguration('id_origin')
    tag_corner_rotation = LaunchConfiguration('tag_corner_rotation')
    origin = LaunchConfiguration('origin')
    sample_count = LaunchConfiguration('sample_count')
    response_sample_count = LaunchConfiguration('response_sample_count')
    sharpness_sample_count = LaunchConfiguration('sharpness_sample_count')
    selected_sample_count = PythonExpression([
        response_sample_count,
        " if '",
        eval_node,
        "' == 'response_time_eval_node' else ",
        sharpness_sample_count,
        " if '",
        eval_node,
        "' == 'sharpness_eval_node' else ",
        sample_count,
    ])
    min_calibration_samples = LaunchConfiguration('min_calibration_samples')
    min_detected_tags = LaunchConfiguration('min_detected_tags')
    auto_capture = LaunchConfiguration('auto_capture')
    min_sample_interval_sec = LaunchConfiguration('min_sample_interval_sec')
    min_motion_px = LaunchConfiguration('min_motion_px')
    min_area_change_ratio = LaunchConfiguration('min_area_change_ratio')
    save_dir = LaunchConfiguration('save_dir')
    status_topic = LaunchConfiguration('status_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    horizontal_fov_topic = LaunchConfiguration('horizontal_fov_topic')
    vertical_fov_topic = LaunchConfiguration('vertical_fov_topic')
    detection_backend = LaunchConfiguration('detection_backend')
    pupil_quad_decimate = LaunchConfiguration('pupil_quad_decimate')
    pupil_quad_sigma = LaunchConfiguration('pupil_quad_sigma')
    pupil_refine_edges = LaunchConfiguration('pupil_refine_edges')
    pupil_decode_sharpening = LaunchConfiguration('pupil_decode_sharpening')
    pupil_nthreads = LaunchConfiguration('pupil_nthreads')

    return LaunchDescription([
        DeclareLaunchArgument(
            'eval_node',
            default_value='snr_eval_node',
            description=(
                'Evaluation executable: snr_eval_node, mtf50_eval_node, '
                'sharpness_eval_node, gray_levels_eval_node, '
                'brightness_eval_node, '
                'ir_fill_eval_node, response_time_eval_node, '
                'dynamic_range_eval_node, or '
                'aprilgrid_calibration_node.'
            ),
        ),
        DeclareLaunchArgument(
            'image_topic',
            default_value='/image_raw',
            description='Image topic used by the evaluation node.',
        ),
        DeclareLaunchArgument(
            'start_camera',
            default_value='false',
            description='Whether to start a usb_cam node in this launch file.',
        ),
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video0',
            description='USB camera device used when start_camera=true.',
        ),
        DeclareLaunchArgument(
            'pixel_format',
            default_value='yuyv',
            description='usb_cam pixel_format parameter.',
        ),
        DeclareLaunchArgument(
            'framerate',
            default_value='30.0',
            description='usb_cam framerate parameter.',
        ),
        DeclareLaunchArgument(
            'image_width',
            default_value='640',
            description='usb_cam image_width parameter.',
        ),
        DeclareLaunchArgument(
            'image_height',
            default_value='480',
            description='usb_cam image_height parameter.',
        ),
        DeclareLaunchArgument(
            'tag_family',
            default_value='tag36h11',
            description='AprilTag family used by AprilGrid calibration.',
        ),
        DeclareLaunchArgument(
            'debug_image_topic',
            default_value='/aprilgrid_calibration/debug_image',
            description=(
                'Debug image topic published by AprilGrid calibration.'
            ),
        ),
        DeclareLaunchArgument(
            'show_window',
            default_value='true',
            description=(
                'Whether the evaluation node opens an OpenCV window.'
            ),
        ),
        DeclareLaunchArgument(
            'window_name',
            default_value='Camera Evaluation',
            description='OpenCV window name.',
        ),
        DeclareLaunchArgument(
            'rows',
            default_value='6',
            description='AprilGrid tag rows.',
        ),
        DeclareLaunchArgument(
            'cols',
            default_value='6',
            description='AprilGrid tag columns.',
        ),
        DeclareLaunchArgument(
            'tag_size',
            default_value='0.088',
            description='AprilTag black square size in meters.',
        ),
        DeclareLaunchArgument(
            'tag_spacing',
            default_value='0.3',
            description='AprilGrid spacing ratio: gap / tag_size.',
        ),
        DeclareLaunchArgument(
            'start_id',
            default_value='0',
            description='ID of the tag at row 0, column 0.',
        ),
        DeclareLaunchArgument(
            'id_order',
            default_value='row_major',
            description='AprilGrid ID order: row_major or column_major.',
        ),
        DeclareLaunchArgument(
            'id_origin',
            default_value='bottom_left',
            description='AprilGrid ID start corner: top_left or bottom_left.',
        ),
        DeclareLaunchArgument(
            'tag_corner_rotation',
            default_value='2',
            description=(
                'Per-tag corner order rotation used to match detector corners.'
            ),
        ),
        DeclareLaunchArgument(
            'origin',
            default_value='center',
            description='AprilGrid object frame origin: center or top_left.',
        ),
        DeclareLaunchArgument(
            'sample_count',
            default_value='60',
            description='Number of calibration frames to capture.',
        ),
        DeclareLaunchArgument(
            'response_sample_count',
            default_value='5',
            description='Number of response-time samples to capture.',
        ),
        DeclareLaunchArgument(
            'sharpness_sample_count',
            default_value='30',
            description='Number of sharpness frames to capture.',
        ),
        DeclareLaunchArgument(
            'min_calibration_samples',
            default_value='15',
            description='Minimum samples required before calibration.',
        ),
        DeclareLaunchArgument(
            'min_detected_tags',
            default_value='8',
            description='Minimum known tags required to accept one frame.',
        ),
        DeclareLaunchArgument(
            'auto_capture',
            default_value='true',
            description='Whether to automatically capture diverse frames.',
        ),
        DeclareLaunchArgument(
            'min_sample_interval_sec',
            default_value='0.6',
            description='Minimum seconds between automatic samples.',
        ),
        DeclareLaunchArgument(
            'min_motion_px',
            default_value='45.0',
            description='Minimum image-space motion for automatic sampling.',
        ),
        DeclareLaunchArgument(
            'min_area_change_ratio',
            default_value='0.10',
            description='Minimum board area change ratio for auto sampling.',
        ),
        DeclareLaunchArgument(
            'save_dir',
            default_value='~/ros2_ws/results/aprilgrid_calibration',
            description='Directory for saved calibration YAML files.',
        ),
        DeclareLaunchArgument(
            'status_topic',
            default_value='/aprilgrid_calibration/status',
            description='Calibration status topic.',
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/aprilgrid_calibration/camera_info',
            description='Calibrated CameraInfo topic.',
        ),
        DeclareLaunchArgument(
            'horizontal_fov_topic',
            default_value='/aprilgrid_calibration/horizontal_fov_deg',
            description='Horizontal FOV topic published after calibration.',
        ),
        DeclareLaunchArgument(
            'vertical_fov_topic',
            default_value='/aprilgrid_calibration/vertical_fov_deg',
            description='Vertical FOV topic published after calibration.',
        ),
        DeclareLaunchArgument(
            'detection_backend',
            default_value='opencv',
            description=(
                'AprilTag detection backend: auto, pupil_apriltags, or '
                'opencv.'
            ),
        ),
        DeclareLaunchArgument(
            'pupil_quad_decimate',
            default_value='1.0',
            description='pupil_apriltags quad_decimate parameter.',
        ),
        DeclareLaunchArgument(
            'pupil_quad_sigma',
            default_value='0.0',
            description='pupil_apriltags quad_sigma parameter.',
        ),
        DeclareLaunchArgument(
            'pupil_refine_edges',
            default_value='true',
            description='pupil_apriltags refine_edges parameter.',
        ),
        DeclareLaunchArgument(
            'pupil_decode_sharpening',
            default_value='0.25',
            description='pupil_apriltags decode_sharpening parameter.',
        ),
        DeclareLaunchArgument(
            'pupil_nthreads',
            default_value='2',
            description='pupil_apriltags nthreads parameter.',
        ),
        Node(
            condition=IfCondition(start_camera),
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam',
            output='screen',
            parameters=[{
                'video_device': video_device,
                'pixel_format': pixel_format,
                'framerate': framerate,
                'image_width': image_width,
                'image_height': image_height,
            }],
            remappings=[
                ('image_raw', image_topic),
            ],
        ),
        Node(
            package='camera_eval_pkg',
            executable=eval_node,
            output='screen',
            parameters=[{
                'image_topic': image_topic,
                'tag_family': tag_family,
                'debug_image_topic': debug_image_topic,
                'show_window': show_window,
                'window_name': window_name,
                'rows': rows,
                'cols': cols,
                'tag_size': tag_size,
                'tag_spacing': tag_spacing,
                'start_id': start_id,
                'id_order': id_order,
                'id_origin': id_origin,
                'tag_corner_rotation': tag_corner_rotation,
                'origin': origin,
                'sample_count': selected_sample_count,
                'min_calibration_samples': min_calibration_samples,
                'min_detected_tags': min_detected_tags,
                'auto_capture': auto_capture,
                'min_sample_interval_sec': min_sample_interval_sec,
                'min_motion_px': min_motion_px,
                'min_area_change_ratio': min_area_change_ratio,
                'save_dir': save_dir,
                'status_topic': status_topic,
                'camera_info_topic': camera_info_topic,
                'horizontal_fov_topic': horizontal_fov_topic,
                'vertical_fov_topic': vertical_fov_topic,
                'detection_backend': detection_backend,
                'pupil_quad_decimate': pupil_quad_decimate,
                'pupil_quad_sigma': pupil_quad_sigma,
                'pupil_refine_edges': pupil_refine_edges,
                'pupil_decode_sharpening': pupil_decode_sharpening,
                'pupil_nthreads': pupil_nthreads,
            }],
        ),
    ])
