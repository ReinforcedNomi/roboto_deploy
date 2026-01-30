"""
单进程模式（Single Process Mode）
所有功能在一个进程中运行，直接访问硬件
- 性能最优，延迟最低
- 适用于生产部署
- inference_node 直接调用硬件接口
- 可选集成键盘控制（通过 enable_teleop 参数）
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
import os
import sys

# 添加 launch 目录到 Python 路径，以便导入 teleop_component
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

from teleop_component import get_teleop_nodes

def generate_launch_description():
    # Launch 参数：是否启用遥控控制
    enable_teleop_arg = DeclareLaunchArgument(
        'enable_teleop',
        default_value='false',
        description='Enable teleop control (keyboard + twist_mux)'
    )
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
    
    enable_teleop = LaunchConfiguration('enable_teleop')
    
    nodes = [
        # Inference Node (单进程模式)
        # 加载所有配置文件，因为单进程模式需要直接访问硬件
        # IMU 和 Motors 配置从各自的包中加载，确保与多进程模式配置一致
        # 注意：inference_node 始终订阅 /cmd_vel，无论 use_ros_topics 设置如何
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=[inference_config, robot_config, imu_config, motors_config],
            # 确保 use_ros_topics 为 false（直接硬件访问）
            remappings=[],
        ),
    ]
    
    # 可选：遥控控制节点（使用可复用组件）
    # 当 enable_teleop=true 时启动
    # 注意：单进程模式虽然直接访问硬件，但仍可通过 ROS 话题接收 /cmd_vel
    nodes.extend(get_teleop_nodes(enable_teleop))
    
    return LaunchDescription([
        enable_teleop_arg,
        *nodes
    ])
