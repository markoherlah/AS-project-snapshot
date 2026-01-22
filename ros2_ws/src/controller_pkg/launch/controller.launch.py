from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Path to your YAML config file using FindPackageShare
    default_config = PathJoinSubstitution([
        FindPackageShare('controller_pkg'),
        'config',
        'controller_params.yaml'
    ])

    # Optionally allow user to override config path
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to controller configuration YAML file'
    )

    controller_node = Node(
        package='controller_pkg',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
        # emulate "clear_params='true'" by forcing parameter override behavior
        emulate_tty=True,
        remappings=[('/current_state', '/current_state_est')]
    )

    return LaunchDescription([
        config_arg,
        controller_node
    ])
