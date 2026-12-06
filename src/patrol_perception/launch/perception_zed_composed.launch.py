from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default, description=desc)

    def param(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    args = [
        arg('container_name', 'perception_container', 'Nama component container zero-copy'),
        arg('model_path', '', 'Path model (.engine/.onnx); kosong = deteksi otomatis'),
        arg('backend', 'auto', 'Backend inferensi: auto, tensorrt, onnxruntime, atau opencv'),
        arg('imgsz', '640', 'Ukuran input inferensi (kelipatan 32, default 640)'),
        arg('conf_thresh', '0.45', 'Ambang confidence deteksi (0.0..1.0)'),
        arg('iou_thresh', '0.45', 'Ambang IoU untuk NMS (0.0..1.0)'),
        arg('max_fps', '15.0', 'Batas FPS maksimum untuk menjaga headroom GPU/CPU'),
        arg('image_topic', '/zed/zed_node/rgb/image_rect_color', 'Topik RGB kamera ZED'),
        arg('depth_enabled', 'true', 'Aktifkan ekstraksi jarak 3D dari depth map ZED'),
        arg('depth_topic', '/zed/zed_node/depth/depth_registered', 'Topik depth map ZED'),
        arg('camera_info_topic', '/zed/zed_node/rgb/camera_info', 'Topik CameraInfo ZED'),
        arg('depth_roi_ratio', '0.30', 'Rasio ROI tengah bounding box untuk median depth'),
        arg('obstacle_stop_dist_m', '1.2', 'Jarak ambang STOP obstacle (meter)'),
        arg('obstacle_slow_dist_m', '3.0', 'Jarak ambang mulai melambat / SLOW (meter)'),
        arg('show_gui', 'false', 'Tampilkan jendela OpenCV (nonaktif otomatis jika headless)'),
        arg('load_zed_component', 'false', 'Muat stereolabs::ZedCamera ke container yang sama'),
        arg('zed_camera_model', 'zed2i', 'Model kamera ZED saat load_zed_component:=true'),
    ]

    yolo_component = ComposableNode(
        package='patrol_perception',
        plugin='patrol_perception::YoloDetectorNode',
        name='yolo_detector_node',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'backend': LaunchConfiguration('backend'),
            'imgsz': param('imgsz', int),
            'conf_thresh': param('conf_thresh', float),
            'iou_thresh': param('iou_thresh', float),
            'max_fps': param('max_fps', float),
            'use_direct_camera': False,
            'image_topic': LaunchConfiguration('image_topic'),
            'depth_enabled': param('depth_enabled', bool),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'depth_roi_ratio': param('depth_roi_ratio', float),
            'obstacle_stop_dist_m': param('obstacle_stop_dist_m', float),
            'obstacle_slow_dist_m': param('obstacle_slow_dist_m', float),
            'show_gui': param('show_gui', bool),
        }],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    container = ComposableNodeContainer(
        name=LaunchConfiguration('container_name'),
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[yolo_component],
        output='screen',
    )

    # Optional: load Stereolabs ZED camera component into the SAME process for true zero-copy.
    load_zed = LoadComposableNodes(
        target_container=LaunchConfiguration('container_name'),
        composable_node_descriptions=[
            ComposableNode(
                package='zed_components',
                plugin='stereolabs::ZedCamera',
                name='zed_node',
                namespace='zed',
                parameters=[{
                    'general.camera_model': LaunchConfiguration('zed_camera_model'),
                    'depth.depth_mode': 'PERFORMANCE',
                }],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        condition=IfCondition(LaunchConfiguration('load_zed_component')),
    )

    return LaunchDescription([*args, container, load_zed])
