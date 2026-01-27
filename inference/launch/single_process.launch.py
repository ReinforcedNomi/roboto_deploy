"""
单进程模式（Single Process Mode）
所有功能在一个进程中运行，直接访问硬件
- 性能最优，延迟最低
- 适用于生产部署
- inference_node 直接调用硬件接口
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取配置文件路径
    # 注意：IMU 和 Motors 配置从各自的包中加载（统一配置源）
    inference_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'inference.yaml'
    )
    
    robot_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'robot.yaml'
    )
    
    imu_config = os.path.join(
        get_package_share_directory('imu'),
        'config',
        'imu.yaml'
    )
    
    motors_config = os.path.join(
        get_package_share_directory('motors'),
        'config',
        'motors.yaml'
    )
    
    return LaunchDescription([
        # Inference Node (单进程模式)
        # 加载所有配置文件，因为单进程模式需要直接访问硬件
        # IMU 和 Motors 配置从各自的包中加载，确保与多进程模式配置一致
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=[inference_config, robot_config, imu_config, motors_config],
            # 确保 use_ros_topics 为 false
            remappings=[],
        ),
    ])
