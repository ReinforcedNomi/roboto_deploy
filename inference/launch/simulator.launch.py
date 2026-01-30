"""
Simulator 模式（Simulator Mode）
灵活组合真实硬件和模拟节点
- 支持全模拟、部分模拟
- 开发安全
- 适用于算法开发和仿真测试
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
    
    # 获取 motors 配置文件路径（包含 kp, kd, motor_sign 等参数）
    motor_config = os.path.join(
        get_package_share_directory('motors'),
        'config',
        'motors.yaml'
    )
    
    # 获取 sim_mujoco 配置文件路径
    sim_mujoco_config = os.path.join(
        get_package_share_directory('sim_mujoco'),
        'cfg',
        'sim_x1.yaml'
    )
    
    # Simulator 模式示例：MuJoCo 仿真器 + Inference
    # sim_mujoco 提供完整的仿真环境（IMU + 电机）
    # 支持任意组合：全真实、全模拟、或部分模拟
    #
    # 配置修改无需重新编译：使用 colcon build --symlink-install 构建后，
    # 修改 simulator/sim_mujoco/cfg/sim_x1.yaml 后只需重启节点即可生效
    
    enable_teleop = LaunchConfiguration('enable_teleop')
    
    nodes = [
        # MuJoCo 仿真节点（提供 IMU 和电机仿真）
        # 发布 /imu 和 /joint_states，订阅 /joint_command
        Node(
            package='sim_mujoco',
            executable='sim_mujoco_node',
            name='sim_mujoco_node',
            output='screen',
            parameters=[
                sim_mujoco_config,  # 加载 yaml 内容作为参数（model_file, dt, topics 等）
                motor_config,  # 加载 motors.yaml 获取 kp, kd, motor_sign 等参数
                robot_config,  # 加载 robot.yaml 获取 joint_default_angle（初始站立姿态）
            ],
        ),        
        # Inference Node (Simulator 模式必须使用 ROS 接口)
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=[
                inference_config,
                robot_config,
                motor_config,  # 加载 motors.yaml 获取 kp, kd, motor_sign 等参数
                {'use_ros_topics': True, 'simulator_mode': True}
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
