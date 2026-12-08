from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_integrator_node(context, *args, **kwargs):
    def p(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    params = {
        'wheel_radius': p('wheel_radius', float),
        'track_width': p('track_width', float),
        'rpm_target': p('rpm_target', float),
        'cmd_vel_timeout': p('cmd_vel_timeout', float),
        'use_ekf': p('use_ekf', bool),
        'use_internal_ekf': True,
        'publish_tf': p('use_ekf', bool),
        'max_hdop': p('max_hdop', float),
        'joystick_enabled': p('joystick_enabled', bool),
        'manual_dev': LaunchConfiguration('manual_dev'),
        'manual_x': p('manual_x', int),
        'manual_y': p('manual_y', int),
        'btn_deadman': p('btn_deadman', int),
        'btn_manual': p('btn_manual', int),
        'btn_turbo': p('btn_turbo', int),
        'btn_auto': p('btn_auto', int),
        'btn_slow': p('btn_slow', int),
        'btn_estop': p('btn_estop', int),
        'btn_estop_reset': p('btn_estop_reset', int),
        'require_deadman': p('require_deadman', bool),
        'deadzone': p('deadzone', float),
        'invert_x': p('invert_x', bool),
        'invert_y': p('invert_y', bool),
        'joy_disconnect_hold_sec': p('joy_disconnect_hold_sec', float),
        'protocol_version': p('protocol_version', int),
        'robot_id': p('robot_id', int),
        'telemetry_hz': p('telemetry_hz', float),
        'mcu_timeout_sec': p('mcu_timeout_sec', float),
        'cam_timeout_sec': p('cam_timeout_sec', float),
        'person_cooldown_sec': p('person_cooldown_sec', float),
        'batt_low_v': p('batt_low_v', float),
        'batt_critical_v': p('batt_critical_v', float),
        'geofence_radius_m': p('geofence_radius_m', float),
    }

    # Only emit ref_lat / ref_lon when explicitly provided (avoids YAML .nan quirk on Humble).
    ref_lat_str = LaunchConfiguration('ref_lat').perform(context).strip()
    ref_lon_str = LaunchConfiguration('ref_lon').perform(context).strip()
    if ref_lat_str or ref_lon_str:
        if not (ref_lat_str and ref_lon_str):
            raise ValueError('Parameter ref_lat dan ref_lon harus diisi bersamaan')
        params['ref_lat'] = float(ref_lat_str)
        params['ref_lon'] = float(ref_lon_str)

    return [
        Node(
            package='patrol_bridge',
            executable='patrol_integrator_node',
            name='patrol_integrator',
            output='screen',
            parameters=[params],
            condition=IfCondition(LaunchConfiguration('use_integrator')),
        )
    ]


def generate_launch_description():
    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default, description=desc)

    def param(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    args = [
        # Hardware Bridge (STM32F4 UDP + optional GCS UDP link)
        arg('stm_ip', '192.168.0.50', 'IP modul Ethernet W5500 pada STM32'),
        arg('cmd_vel_timeout', '0.5', 'Timeout watchdog perintah gerak (detik)'),
        arg('wheel_radius', '0.05', 'Radius roda (meter)'),
        arg('track_width', '0.30', 'Jarak antar roda kiri-kanan (meter)'),
        arg('rpm_target', '100.0', 'Target RPM maksimum'),
        arg('imu_yaw_offset_deg', '0.0', 'Offset kalibrasi heading / deklinasi magnetik (deg)'),
        arg('comm_enabled', 'false', 'Aktifkan transport UDP eksternal ke GCS (port 5010/5011)'),
        arg('gcs_ip', '', 'IP tujuan GCS untuk forwarding /comm/telemetry_raw'),
        arg('gcs_telem_port', '5010', 'Port UDP tujuan telemetri GCS'),
        arg('gcs_cmd_port', '5011', 'Port UDP lokal penerima perintah GCS'),
        # Central Integrator Coordinator (EKF, Joystick, Perception, Health/FSM/Telemetry)
        arg('use_integrator', 'true', 'Jalankan patrol_integrator_node koordinator pusat'),
        arg('use_ekf', 'true', 'Aktifkan Dual 2D EKF (false = fallback /odom + /imu/data)'),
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
        arg('joy_disconnect_hold_sec', '1.0', 'Durasi failsafe hold saat joystick terputus (s)'),
        arg('protocol_version', '1', 'Versi protokol telemetri kompak (0..15)'),
        arg('robot_id', '1', 'ID robot pada header telemetri (0..15)'),
        arg('telemetry_hz', '10.0', 'Frekuensi publikasi telemetri kompak (Hz)'),
        arg('mcu_timeout_sec', '0.5', 'Watchdog timeout status low-level MCU (s)'),
        arg('cam_timeout_sec', '3.0', 'Watchdog timeout deteksi kamera untuk CAM_FAULT (s)'),
        arg('person_cooldown_sec', '5.0', 'Cooldown event cnt_person antar deteksi (s)'),
        arg('batt_low_v', '21.6', 'Ambang tegangan baterai BATT_LOW (V)'),
        arg('batt_critical_v', '19.8', 'Ambang tegangan baterai BATT_CRITICAL (V)'),
        arg('geofence_radius_m', '0.0', 'Radius geofence dari titik acuan dalam meter (0=off)'),
        arg('ref_lat', '', 'Latitude acuan opsional untuk dlat & geofence (kosong=auto GPS)'),
        arg('ref_lon', '', 'Longitude acuan opsional untuk dlon & geofence (kosong=auto GPS)'),
        arg('max_hdop', '5.0', 'Ambang maksimum HDOP agar data GPS diterima EKF'),
        # Optional non-RTK GPS serial driver
        arg('use_gps_driver', 'false', 'Aktifkan driver serial GPS non-RTK NMEA/UBX bawaan'),
        arg('gps_port', '/dev/ttyACM0', 'Port serial GPS (/dev/ttyACM0 atau /dev/ttyUSB0)'),
        arg('gps_baudrate', '9600', 'Baudrate serial GPS (9600, 38400, 115200, dst.)'),
        arg('gps_min_satellites', '6', 'Minimum satelit agar fix GPS diterbitkan'),
    ]

    # Avoid TF conflict: bridge owns odom->base_link iff integrator or EKF is disabled.
    bridge_publish_tf = ParameterValue(
        PythonExpression([
            "'", LaunchConfiguration('use_integrator'), "'.lower() != 'true' or '",
            LaunchConfiguration('use_ekf'), "'.lower() != 'true'"
        ]),
        value_type=bool,
    )

    # Avoid /cmd_vel topic loop: bridge reads /low_level/cmd_vel when integrator is active,
    # and falls back to /cmd_vel directly when use_integrator:=false.
    bridge_cmd_vel_topic = PythonExpression([
        "'/low_level/cmd_vel' if '", LaunchConfiguration('use_integrator'),
        "'.lower() == 'true' else '/cmd_vel'"
    ])

    bridge_node = Node(
        package='patrol_bridge',
        executable='patrol_bridge_node',
        name='patrol_bridge',
        output='screen',
        parameters=[{
            'wheel_radius': param('wheel_radius', float),
            'track_width': param('track_width', float),
            'rpm_target': param('rpm_target', float),
            'cmd_vel_timeout': param('cmd_vel_timeout', float),
            'stm_ip': LaunchConfiguration('stm_ip'),
            'cmd_vel_topic': bridge_cmd_vel_topic,
            'use_imu_yaw': False,
            'publish_tf': bridge_publish_tf,
            'imu_yaw_offset_deg': param('imu_yaw_offset_deg', float),
            'comm_enabled': param('comm_enabled', bool),
            'gcs_ip': LaunchConfiguration('gcs_ip'),
            'gcs_telem_port': param('gcs_telem_port', int),
            'gcs_cmd_port': param('gcs_cmd_port', int),
        }],
    )

    integrator_action = OpaqueFunction(function=_build_integrator_node)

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

    return LaunchDescription([*args, bridge_node, integrator_action, gps_driver_node])
