"""
多进程模式（Multi Process Mode）
通过 ROS 话题通信的多个独立进程
- imu_node: 读取 IMU 硬件，发布到 /imu
- motors_node: 读取电机状态，发布到 /joint_states
- inference_node: 订阅传感器数据，发布控制命令
- 完全解耦，易于调试
- 适用于开发和集成测试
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
    
    enable_teleop = LaunchConfiguration('enable_teleop')
    
    nodes = [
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
                motor_config,  # 加载 motors.yaml 获取 kp, kd 等参数
                {'use_ros_topics': True}  # 覆盖配置文件，强制使用 ROS 接口
            ],
        ),
    ]
    
    # 可选：遥控控制节点（使用可复用组件）
    # 当 enable_teleop=true 时启动
    nodes.extend(get_teleop_nodes(enable_teleop))
    
    return LaunchDescription([
        enable_teleop_arg,
        *nodes
    ])
