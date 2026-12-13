import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _setup_zed2_pipeline(context, *args, **kwargs):
    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    launch_zed = LaunchConfiguration('launch_zed').perform(context).strip().lower() == 'true'
    camera_name = LaunchConfiguration('camera_name').perform(context).strip() or 'zed'
    node_name = LaunchConfiguration('node_name').perform(context).strip() or 'zed_node'
    container_name = (
        LaunchConfiguration('container_name').perform(context).strip() or 'zed_container'
    )
    depth_enabled_str = LaunchConfiguration('depth_enabled').perform(context).strip().lower()
    depth_mode = LaunchConfiguration('depth_mode').perform(context).strip()
    if not depth_mode:
        depth_mode = 'NEURAL_LIGHT' if depth_enabled_str == 'true' else 'NONE'

    zed_override_yaml = os.path.join(
        get_package_share_directory('patrol_vision'),
        'config',
        'zed2_patrol.yaml',
    )

    yolo_component = ComposableNode(
        package='patrol_vision',
        plugin='patrol_vision::YoloDetectorNode',
        name='yolo_detector_node',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'backend': LaunchConfiguration('backend'),
            'input_width': p('input_width', int),
            'input_height': p('input_height', int),
            'imgsz': p('imgsz', int),
            'conf_thresh': p('conf_thresh', float),
            'iou_thresh': p('iou_thresh', float),
            'max_fps': p('max_fps', float),
            'use_direct_camera': False,
            'image_topic': LaunchConfiguration('image_topic'),
            'depth_enabled': p('depth_enabled', bool),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'depth_roi_ratio': p('depth_roi_ratio', float),
            'obstacle_stop_dist_m': p('obstacle_stop_dist_m', float),
            'obstacle_slow_dist_m': p('obstacle_slow_dist_m', float),
            'show_gui': p('show_gui', bool),
        }],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    if not launch_zed:
        return [
            ComposableNodeContainer(
                name=container_name,
                namespace='',
                package='rclcpp_components',
                executable='component_container_mt',
                composable_node_descriptions=[yolo_component],
                output='screen',
            )
        ]

    # Resolve zed_wrapper only when launch_zed:=true so standalone UVC builds stay decoupled.
    zed_launch_file = os.path.join(
        get_package_share_directory('zed_wrapper'),
        'launch',
        'zed_camera.launch.py',
    )

    # Share one container inside ZED namespace for zero-copy intra-process RGB/Depth.
    shared_container = ComposableNodeContainer(
        name=container_name,
        namespace=camera_name,
        package='rclcpp_components',
        executable='component_container_isolated',
        arguments=['--use_multi_threaded_executor', '--ros-args', '--log-level', 'info'],
        composable_node_descriptions=[],
        output='screen',
    )

    zed_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(zed_launch_file),
        launch_arguments={
            'camera_model': LaunchConfiguration('camera_model'),
            'camera_name': camera_name,
            'node_name': node_name,
            'container_name': container_name,
            'enable_ipc': 'true',
            'publish_urdf': 'false',
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            'publish_imu_tf': 'false',
            'ros_params_override_path': zed_override_yaml,
            'param_overrides': f'depth.depth_mode:={depth_mode}',
        }.items(),
    )

    load_yolo = LoadComposableNodes(
        target_container=f'/{camera_name}/{container_name}',
        composable_node_descriptions=[yolo_component],
    )

    return [shared_container, zed_launch, load_yolo]


def generate_launch_description():
    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default, description=desc)

    args = [
        arg('launch_zed', 'true', 'Jalankan zed_wrapper + YOLOv11s satu container (zero-copy)'),
        arg('camera_model', 'zed2i', 'Model kamera Stereolabs (zed2i, zed2, zed)'),
        arg('camera_name', 'zed', 'Namespace kamera ZED'),
        arg('node_name', 'zed_node', 'Nama node komponen ZED'),
        arg('container_name', 'zed_container', 'Nama component container bersama'),
        arg('depth_mode', '', 'Override ZED SDK 5.2 depth_mode (kosong=NEURAL_LIGHT / NONE)'),
        arg('model_path', '', 'Path model (.engine/.onnx); kosong = deteksi otomatis'),
        arg('backend', 'auto', 'Backend inferensi: auto, tensorrt, onnxruntime, atau opencv'),
        arg('input_width', '640', 'Lebar input YOLOv11s (640 cocok dengan ZED 640x360)'),
        arg(
            'input_height', '384',
            'Tinggi input YOLOv11s (384 utk 16:9; otomatis dari model statis)',
        ),
        arg(
            'imgsz', '0',
            'Override persegi legacy (jika > 0, set input_width = input_height = imgsz)',
        ),
        arg('conf_thresh', '0.45', 'Ambang confidence deteksi (0.0..1.0)'),
        arg('iou_thresh', '0.45', 'Ambang IoU untuk NMS (0.0..1.0)'),
        arg('max_fps', '30.0', 'Batas FPS maksimum inferensi (default 30.0 Hz)'),
        arg(
            'image_topic', '/zed/zed_node/rgb/color/rect/image',
            'Topik RGB rectified ZED SDK 5.2 (v5.2.2)',
        ),
        arg('depth_enabled', 'true', 'Aktifkan ekstraksi jarak 3D median center-ROI dari ZED'),
        arg(
            'depth_topic', '/zed/zed_node/depth/depth_registered',
            'Topik depth map terregistrasi ZED',
        ),
        arg(
            'camera_info_topic', '/zed/zed_node/rgb/color/rect/camera_info',
            'Topik CameraInfo RGB ZED SDK 5.2',
        ),
        arg('depth_roi_ratio', '0.30', 'Rasio ROI tengah bbox untuk median depth'),
        arg('obstacle_stop_dist_m', '1.2', 'Ambang jarak STOP obstacle terdeteksi (meter)'),
        arg('obstacle_slow_dist_m', '3.0', 'Ambang jarak mulai melambat / SLOW (meter)'),
        arg('show_gui', 'false', 'Tampilkan jendela OpenCV (otomatis nonaktif jika headless)'),
    ]

    return LaunchDescription([*args, OpaqueFunction(function=_setup_zed2_pipeline)])
