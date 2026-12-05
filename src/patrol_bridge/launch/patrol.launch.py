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
        DeclareLaunchArgument('manual_dev', default_value='/dev/input/js0',
                              description='Device kontroler manual Linux'),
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
        parameters=[{**kinematics, 'manual_dev': LaunchConfiguration('manual_dev')}],
    )

    integrator_node = Node(
        package='patrol_bridge',
        executable='patrol_integrator_node',
        name='patrol_integrator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_integrator')),
    )

    return LaunchDescription([*args, bridge_node, teleop_node, integrator_node])
