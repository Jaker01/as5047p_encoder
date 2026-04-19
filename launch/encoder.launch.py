from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('spi_bus',      default_value='0',       description='Bus SPI'),
        DeclareLaunchArgument('spi_device',   default_value='0',       description='Chip Select'),
        DeclareLaunchArgument('spi_speed_hz', default_value='1000000', description='Frecuencia SPI Hz'),
        DeclareLaunchArgument('publish_rate', default_value='50.0',    description='Hz de publicacion'),
        DeclareLaunchArgument('target_angle', default_value='-1.0',    description='Angulo objetivo (-1=off)'),
        DeclareLaunchArgument('angle_tol',    default_value='1.0',     description='Tolerancia en grados'),
    ]

    node = Node(
        package='as5047p_encoder',
        executable='encoder_node',
        name='as5047p_encoder_node',
        output='screen',
        parameters=[{
            'spi_bus':      LaunchConfiguration('spi_bus'),
            'spi_device':   LaunchConfiguration('spi_device'),
            'spi_speed_hz': LaunchConfiguration('spi_speed_hz'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'target_angle': LaunchConfiguration('target_angle'),
            'angle_tol':    LaunchConfiguration('angle_tol'),
        }],
    )

    return LaunchDescription(args + [node])
