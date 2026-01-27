"""
遥控模式 Launch 文件
启动 twist_mux 和键盘控制节点
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取配置文件路径
    twist_mux_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'twist_mux.yaml'
    )
    
    return LaunchDescription([
        # Twist Mux 节点 - 多源指令仲裁
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[twist_mux_config],
            remappings=[
                ('cmd_vel_out', '/cmd_vel_mux'),
            ],
        ),
        
        # 键盘控制节点
        # 使用 teleop_twist_keyboard 包
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_keyboard',
            output='screen',
            prefix='xterm -e',  # 在新终端中运行，便于键盘输入
            remappings=[
                ('cmd_vel', '/cmd_vel_keyboard'),
            ],
            parameters=[{
                'speed': 0.5,        # 线速度 m/s
                'turn': 1.0,         # 角速度 rad/s
                'speed_limit': 1.0,
                'turn_limit': 2.0,
                'repeat_rate': 10.0, # Hz
            }],
        ),
        
        # 可选：手柄控制节点
        # 如果有手柄，取消注释以下代码
        # Node(
        #     package='joy',
        #     executable='joy_node',
        #     name='joy_node',
        #     output='screen',
        #     parameters=[{
        #         'device_id': 0,
        #         'deadzone': 0.05,
        #         'autorepeat_rate': 20.0,
        #     }],
        # ),
        # 
        # Node(
        #     package='teleop_twist_joy',
        #     executable='teleop_node',
        #     name='teleop_joy',
        #     output='screen',
        #     remappings=[
        #         ('cmd_vel', '/cmd_vel_joy'),
        #     ],
        #     parameters=[{
        #         'axis_linear.x': 1,
        #         'axis_linear.y': 0,
        #         'axis_angular.yaw': 2,
        #         'scale_linear.x': 0.5,
        #         'scale_linear.y': 0.5,
        #         'scale_angular.yaw': 1.0,
        #         'enable_button': 4,  # L1/LB 按钮
        #         'enable_turbo_button': 5,  # R1/RB 按钮
        #     }],
        # ),
    ])
