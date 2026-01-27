"""
Simulator 模式（Simulator Mode）
灵活组合真实硬件和模拟节点
- 支持全模拟、部分模拟
- 开发安全
- 适用于算法开发和仿真测试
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
    
    # Simulator 模式示例：真实 IMU + 模拟电机
    # 支持任意组合：全真实、全模拟、或部分模拟
    # 取消注释模拟节点即可使用
    return LaunchDescription([
        # 真实 IMU Node（可替换为模拟节点）
        Node(
            package='imu',
            executable='imu_node',
            name='imu_node',
            output='screen',
            parameters=[imu_config],
            prefix='nice -n -10',
        ),
        
        # 模拟电机节点（需要实现 mock_motor_node）
        # 取消注释以使用模拟电机代替真实硬件
        # Node(
        #     package='simulation',
        #     executable='mock_motor_node',
        #     name='mock_motor_node',
        #     output='screen',
        #     parameters=[{'topic': '/joint_states'}],
        # ),
        
        # Inference Node (Simulator 模式必须使用 ROS 接口)
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=[
                inference_config,
                robot_config,
                {'use_ros_topics': True}
            ],
        ),
    ])
