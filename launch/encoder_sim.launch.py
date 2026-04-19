"""
Launch file para el nodo SIMULADO del AS5047P.

Uso:
  ros2 launch as5047p_encoder encoder_sim.launch.py
  ros2 launch as5047p_encoder encoder_sim.launch.py sim_speed:=90.0
  ros2 launch as5047p_encoder encoder_sim.launch.py target_angle:=180.0 angle_tol:=1.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('publish_rate', default_value='50.0',  description='Hz de publicacion'),
        DeclareLaunchArgument('sim_speed',    default_value='45.0',  description='Velocidad simulada deg/s'),
        DeclareLaunchArgument('target_angle', default_value='-1.0',  description='Angulo objetivo (-1=off)'),
        DeclareLaunchArgument('angle_tol',    default_value='1.0',   description='Tolerancia en grados'),
    ]

    node = Node(
        package='as5047p_encoder',
        executable='encoder_sim_node',
        name='as5047p_sim_node',
        output='screen',
        parameters=[{
            'publish_rate': LaunchConfiguration('publish_rate'),
            'sim_speed':    LaunchConfiguration('sim_speed'),
            'target_angle': LaunchConfiguration('target_angle'),
            'angle_tol':    LaunchConfiguration('angle_tol'),
        }],
    )

    return LaunchDescription(args + [node])
