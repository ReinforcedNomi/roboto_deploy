"""
Simulator 模式（Simulator Mode）
灵活组合真实硬件和模拟节点
- 支持全模拟、部分模拟
- 开发安全
- 适用于算法开发和仿真测试
- 可选集成键盘控制（通过 enable_teleop 参数；桌面/VNC 下键盘在 xterm 中）
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
import os
import sys

# 添加 launch 目录到 Python 路径，以便导入 teleop_component
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

from teleop_component import get_teleop_nodes


def generate_launch_description():
    enable_teleop_arg = DeclareLaunchArgument(
        'enable_teleop',
        default_value='false',
        description='Enable teleop (twist_mux + teleop_keyboard in xterm when true)',
    )
    use_inference_xterm_arg = DeclareLaunchArgument(
        'use_inference_xterm',
        default_value='true',
        description='Run inference_node in xterm for A/B/X/Y/Q (default on; set false if stdin is a real TTY)',
    )

    inference_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'inference.yaml',
    )

    robot_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'robot.yaml',
    )

    motor_config = os.path.join(
        get_package_share_directory('motors'),
        'config',
        'motors.yaml',
    )

    sim_mujoco_config = os.path.join(
        get_package_share_directory('sim_mujoco'),
        'cfg',
        'sim_x1.yaml',
    )

    enable_teleop = LaunchConfiguration('enable_teleop')
    use_inference_xterm = LaunchConfiguration('use_inference_xterm')

    inference_params = [
        inference_config,
        robot_config,
        motor_config,
        {'use_ros_topics': True, 'simulator_mode': True},
    ]

    nodes = [
        Node(
            package='sim_mujoco',
            executable='sim_mujoco_node',
            name='sim_mujoco_node',
            output='screen',
            parameters=[
                sim_mujoco_config,
                motor_config,
                robot_config,
            ],
        ),
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=inference_params,
            # 1920x1080 下将 inference xterm 放到右侧下方（适度放大，与 teleop 上下排列）
            prefix='xterm -geometry 60x20+1440+540 -hold -e',
            condition=IfCondition(use_inference_xterm),
        ),
        Node(
            package='inference',
            executable='inference_node',
            name='inference_node',
            output='screen',
            parameters=inference_params,
            condition=UnlessCondition(use_inference_xterm),
        ),
    ]

    nodes.extend(get_teleop_nodes(enable_teleop))

    return LaunchDescription(
        [
            enable_teleop_arg,
            use_inference_xterm_arg,
            *nodes,
        ]
    )
