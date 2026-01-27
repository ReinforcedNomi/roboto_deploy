"""
多进程模式（Multi Process Mode）
通过 ROS 话题通信的多个独立进程
- imu_node: 读取 IMU 硬件，发布到 /imu
- motors_node: 读取电机状态，发布到 /joint_states
- inference_node: 订阅传感器数据，发布控制命令
- 完全解耦，易于调试
- 适用于开发和集成测试
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取配置文件路径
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
    
    motor_config = os.path.join(
        get_package_share_directory('motors'),
        'config',
        'motors.yaml'
    )
    
    return LaunchDescription([
        # IMU Node
        Node(
            package='imu',
            executable='imu_node',
            name='imu_node',
            output='screen',
            parameters=[imu_config],
            prefix='nice -n -10',
        ),
        
        # Motors Node
        Node(
            package='motors',
            executable='motors_node',
            name='motors_node',
            output='screen',
            parameters=[motor_config],
            prefix='nice -n -10',
        ),
        
        # Inference Node (多进程模式 - 使用 ROS 接口)
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=[
                inference_config,
                robot_config,
                {'use_ros_topics': True}  # 覆盖配置文件，强制使用 ROS 接口
            ],
        ),
    ])
