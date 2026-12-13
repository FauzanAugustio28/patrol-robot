from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default, description=desc)

    def param(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    args = [
        arg('model_path', '', 'Path model (.engine/.onnx); kosong = deteksi otomatis'),
        arg('backend', 'auto', 'Backend inferensi: auto, tensorrt, onnxruntime, atau opencv'),
        arg(
            'input_width', '640',
            'Lebar input inferensi (kelipatan 32; diabaikan jika model statis)',
        ),
        arg(
            'input_height', '384',
            'Tinggi input inferensi (384 utk 16:9, 640 utk 1:1; otomatis dari model statis)',
        ),
        arg(
            'imgsz', '0',
            'Override persegi legacy (jika > 0, set input_width = input_height = imgsz)',
        ),
        arg('conf_thresh', '0.45', 'Ambang confidence deteksi (0.0..1.0)'),
        arg('iou_thresh', '0.45', 'Ambang IoU untuk NMS (0.0..1.0)'),
        arg('max_fps', '30.0', 'Batas FPS maksimum inferensi (default 30.0 Hz)'),
        arg('use_direct_camera', 'true', 'Kamera USB UVC langsung (true) atau topik ROS (false)'),
        arg('camera_source', '0', 'Sumber kamera: indeks (0), /dev/videoX, RTSP, atau video'),
        arg('camera_width', '640', 'Lebar resolusi capture kamera V4L2/UVC (piksel)'),
        arg('camera_height', '480', 'Tinggi resolusi capture kamera V4L2/UVC (piksel)'),
        arg('camera_fps', '30.0', 'Target FPS capture kamera V4L2/UVC'),
        arg('stereo_left', 'false', 'Potong separuh kiri frame (fallback UVC ZED 2i/2 tanpa SDK)'),
        arg('image_topic', '/camera/image_raw', 'Topik gambar ROS (use_direct_camera:=false)'),
        arg('depth_enabled', 'false', 'Aktifkan ekstraksi jarak 3D dari depth map ZED'),
        arg('depth_topic', '/zed/zed_node/depth/depth_registered', 'Topik depth map ZED'),
        arg('camera_info_topic', '/zed/zed_node/rgb/color/rect/camera_info', 'Topik CameraInfo'),
        arg('show_gui', 'false', 'Tampilkan jendela OpenCV (nonaktif otomatis jika headless)'),
    ]

    detector_node = Node(
        package='patrol_vision',
        executable='yolo_detector_node',
        name='yolo_detector_node',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'backend': LaunchConfiguration('backend'),
            'input_width': param('input_width', int),
            'input_height': param('input_height', int),
            'imgsz': param('imgsz', int),
            'conf_thresh': param('conf_thresh', float),
            'iou_thresh': param('iou_thresh', float),
            'max_fps': param('max_fps', float),
            'use_direct_camera': param('use_direct_camera', bool),
            'camera_source': LaunchConfiguration('camera_source'),
            'camera_width': param('camera_width', int),
            'camera_height': param('camera_height', int),
            'camera_fps': param('camera_fps', float),
            'stereo_left': param('stereo_left', bool),
            'image_topic': LaunchConfiguration('image_topic'),
            'depth_enabled': param('depth_enabled', bool),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'show_gui': param('show_gui', bool),
        }],
    )

    return LaunchDescription([*args, detector_node])
