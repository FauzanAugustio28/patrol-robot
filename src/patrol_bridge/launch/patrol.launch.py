from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default, description=desc)

    def param(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    args = [
        arg('stm_ip', '192.168.0.50', 'IP modul Ethernet W5500 pada STM32'),
        arg('joystick_enabled', 'true', 'Aktifkan integrator joystick langsung (/dev/input/js*)'),
        arg('manual_dev', 'auto', 'Device joystick Linux (auto atau /dev/input/jsN)'),
        arg('manual_x', '0', 'Indeks axis steering joystick'),
        arg('manual_y', '1', 'Indeks axis throttle joystick'),
        arg('btn_deadman', '4', 'Indeks tombol deadman/enable (L1)'),
        arg('btn_manual', '5', 'Indeks tombol mode MANUAL (R1)'),
        arg('btn_turbo', '6', 'Indeks tombol turbo speed (L2)'),
        arg('btn_auto', '7', 'Indeks tombol mode AUTO (R2)'),
        arg('btn_slow', '0', 'Indeks tombol slow speed (Square/A)'),
        arg('btn_estop', '2', 'Indeks tombol latched E-STOP (Circle/B)'),
        arg('btn_estop_reset', '9', 'Indeks tombol reset E-STOP (Options/Start)'),
        arg('require_deadman', 'true', 'Wajib tahan tombol deadman untuk gerak joystick'),
        arg('deadzone', '0.12', 'Deadzone stik joystick (0.0..0.95)'),
        arg('invert_x', 'true', 'Balik arah axis X (kiri=+yaw ROS)'),
        arg('invert_y', 'true', 'Balik arah axis Y (atas=+maju ROS)'),
        arg('wheel_radius', '0.05', 'Radius roda (meter)'),
        arg('track_width', '0.30', 'Jarak antar roda kiri-kanan (meter)'),
        arg('rpm_target', '100.0', 'Target RPM maksimum'),
        arg('robot_id', '1', 'ID robot pada header telemetri (0..15)'),
        arg('telemetry_hz', '10.0', 'Frekuensi publikasi telemetri kompak (Hz)'),
        arg('use_integrator', 'true', 'Jalankan patrol_integrator_node + EKF internal'),
        arg('imu_yaw_offset_deg', '0.0', 'Offset kalibrasi heading / deklinasi magnetik (deg)'),
        arg('max_hdop', '5.0', 'Ambang maksimum HDOP agar data GPS diterima EKF'),
        arg('use_gps_driver', 'false', 'Aktifkan driver serial GPS non-RTK NMEA/UBX bawaan'),
        arg('gps_port', '/dev/ttyACM0', 'Port serial GPS (/dev/ttyACM0 atau /dev/ttyUSB0)'),
        arg('gps_baudrate', '9600', 'Baudrate serial GPS (9600, 38400, 115200, dst.)'),
        arg('gps_min_satellites', '6', 'Minimum satelit agar fix GPS diterbitkan'),
    ]

    kinematics = {
        'wheel_radius': param('wheel_radius', float),
        'track_width': param('track_width', float),
        'rpm_target': param('rpm_target', float),
    }

    # Only bridge or integrator owns odom -> base_link TF to avoid TF tree conflicts.
    bridge_publish_tf = ParameterValue(
        PythonExpression(["'", LaunchConfiguration('use_integrator'), "'.lower() != 'true'"]),
        value_type=bool,
    )

    bridge_node = Node(
        package='patrol_bridge',
        executable='patrol_bridge_node',
        name='patrol_bridge',
        output='screen',
        parameters=[{
            **kinematics,
            'stm_ip': LaunchConfiguration('stm_ip'),
            'use_imu_yaw': False,
            'publish_tf': bridge_publish_tf,
            'imu_yaw_offset_deg': param('imu_yaw_offset_deg', float),
            'joystick_enabled': param('joystick_enabled', bool),
            'manual_dev': LaunchConfiguration('manual_dev'),
            'manual_x': param('manual_x', int),
            'manual_y': param('manual_y', int),
            'btn_deadman': param('btn_deadman', int),
            'btn_manual': param('btn_manual', int),
            'btn_turbo': param('btn_turbo', int),
            'btn_auto': param('btn_auto', int),
            'btn_slow': param('btn_slow', int),
            'btn_estop': param('btn_estop', int),
            'btn_estop_reset': param('btn_estop_reset', int),
            'require_deadman': param('require_deadman', bool),
            'deadzone': param('deadzone', float),
            'invert_x': param('invert_x', bool),
            'invert_y': param('invert_y', bool),
            'robot_id': param('robot_id', int),
            'telemetry_hz': param('telemetry_hz', float),
        }],
    )

    integrator_node = Node(
        package='patrol_bridge',
        executable='patrol_integrator_node',
        name='patrol_integrator',
        output='screen',
        parameters=[{
            'use_internal_ekf': True,
            'publish_tf': True,
            'max_hdop': param('max_hdop', float),
        }],
        condition=IfCondition(LaunchConfiguration('use_integrator')),
    )

    gps_driver_node = Node(
        package='patrol_bridge',
        executable='patrol_gps_driver_node',
        name='patrol_gps_driver',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('gps_port'),
            'baudrate': param('gps_baudrate', int),
            'min_satellites': param('gps_min_satellites', int),
            'max_hdop': param('max_hdop', float),
        }],
        condition=IfCondition(LaunchConfiguration('use_gps_driver')),
    )

    return LaunchDescription([*args, bridge_node, integrator_node, gps_driver_node])
