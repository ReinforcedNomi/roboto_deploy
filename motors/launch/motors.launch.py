from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取配置文件路径
    config_file = os.path.join(
        get_package_share_directory('motors'),
        'config',
        'motors.yaml'
    )
    
    return LaunchDescription([
        # Launch arguments
        DeclareLaunchArgument(
            'config_file',
            default_value=config_file,
            description='Full path to motors config file'
        ),
        
        # Motors Node
        Node(
            package='motors',
            executable='motors_node',
            name='motors_node',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
            # 设置进程优先级
            prefix='nice -n -10',
        ),
    ])
