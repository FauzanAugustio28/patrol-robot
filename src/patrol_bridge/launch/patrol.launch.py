from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('stm_ip', default_value='192.168.0.50',
                              description='IP modul Ethernet W5500 pada STM32'),
        DeclareLaunchArgument('manual_dev', default_value='auto',
                              description='Device joystick Linux (auto atau /dev/input/jsN)'),
        DeclareLaunchArgument('manual_x', default_value='0',
                              description='Indeks axis steering joystick'),
        DeclareLaunchArgument('manual_y', default_value='1',
                              description='Indeks axis throttle joystick'),
        DeclareLaunchArgument('btn_manual', default_value='5',
                              description='Indeks tombol mode MANUAL (R1)'),
        DeclareLaunchArgument('btn_auto', default_value='7',
                              description='Indeks tombol mode AUTO (R2)'),
        DeclareLaunchArgument('deadzone', default_value='0.12',
                              description='Deadzone stik joystick (0.0..0.95)'),
        DeclareLaunchArgument('invert_x', default_value='true',
                              description='Balik arah axis X (kiri=+yaw ROS)'),
        DeclareLaunchArgument('invert_y', default_value='true',
                              description='Balik arah axis Y (atas=+maju ROS)'),
        DeclareLaunchArgument('wheel_radius', default_value='0.05',
                              description='Radius roda (meter), sama untuk bridge dan teleop'),
        DeclareLaunchArgument('track_width', default_value='0.30',
                              description='Jarak antar roda kiri-kanan (meter)'),
        DeclareLaunchArgument('rpm_target', default_value='100.0',
                              description='Target RPM maksimum'),
        DeclareLaunchArgument('use_integrator', default_value='true',
                              description='Jalankan patrol_integrator_node bersama bridge/teleop'),
    ]

    kinematics = {
        'wheel_radius': ParameterValue(LaunchConfiguration('wheel_radius'), value_type=float),
        'track_width': ParameterValue(LaunchConfiguration('track_width'), value_type=float),
        'rpm_target': ParameterValue(LaunchConfiguration('rpm_target'), value_type=float),
    }

    bridge_node = Node(
        package='patrol_bridge',
        executable='patrol_bridge_node',
        name='patrol_bridge',
        output='screen',
        parameters=[{**kinematics, 'stm_ip': LaunchConfiguration('stm_ip')}],
    )

    teleop_node = Node(
        package='patrol_teleop',
        executable='patrol_teleop_node',
        name='patrol_teleop',
        output='screen',
        parameters=[{
            **kinematics,
            'manual_dev': LaunchConfiguration('manual_dev'),
            'manual_x': ParameterValue(LaunchConfiguration('manual_x'), value_type=int),
            'manual_y': ParameterValue(LaunchConfiguration('manual_y'), value_type=int),
            'btn_manual': ParameterValue(LaunchConfiguration('btn_manual'), value_type=int),
            'btn_auto': ParameterValue(LaunchConfiguration('btn_auto'), value_type=int),
            'deadzone': ParameterValue(LaunchConfiguration('deadzone'), value_type=float),
            'invert_x': ParameterValue(LaunchConfiguration('invert_x'), value_type=bool),
            'invert_y': ParameterValue(LaunchConfiguration('invert_y'), value_type=bool),
        }],
    )

    integrator_node = Node(
        package='patrol_bridge',
        executable='patrol_integrator_node',
        name='patrol_integrator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_integrator')),
    )

    return LaunchDescription([*args, bridge_node, teleop_node, integrator_node])
