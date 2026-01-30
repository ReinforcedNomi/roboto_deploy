"""
可复用的 Teleop 组件
用于在其他 launch 文件中包含遥控控制功能

优势：
- 代码复用：所有 launch 文件共享同一套 teleop 配置
- 易于扩展：添加新的控制源（如远程控制、手柄等）只需修改此文件
- 统一维护：修改 teleop 配置时，所有 launch 文件自动更新

使用示例：
    from inference.launch.teleop_component import get_teleop_nodes
    
    enable_teleop = LaunchConfiguration('enable_teleop')
    nodes.extend(get_teleop_nodes(enable_teleop))  # 条件启动
    # 或
    nodes.extend(get_teleop_nodes())  # 总是启动
"""

from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def get_teleop_nodes(enable_teleop_arg=None):
    """
    返回 teleop 相关的节点列表
    
    Args:
        enable_teleop_arg: LaunchConfiguration 对象，如果为 None 则总是启动
    
    Returns:
        list: 包含 twist_mux 和 teleop_keyboard 节点的列表
    
    扩展说明：
        要添加新的控制源（如远程控制、手柄等），只需在此函数中添加新的节点即可。
        例如，添加远程控制节点：
        
        nodes.append(
            Node(
                package='your_remote_control_package',
                executable='remote_control_node',
                name='remote_control',
                remappings=[
                    ('cmd_vel', '/cmd_vel_remote'),
                ],
                condition=condition,
            )
        )
        
        然后在 twist_mux.yaml 中添加对应的输入源配置。
    """
    # 获取 twist_mux 配置文件路径
    twist_mux_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'twist_mux.yaml'
    )
    
    nodes = []
    
    # 如果提供了 enable_teleop_arg，使用条件启动；否则总是启动
    condition = IfCondition(enable_teleop_arg) if enable_teleop_arg is not None else None
    
    # Twist Mux 节点
    nodes.append(
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[twist_mux_config],
            condition=condition,
        )
    )
    
    # 键盘控制节点
    nodes.append(
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_keyboard',
            output='screen',
            prefix='xterm -e',
            remappings=[
                ('cmd_vel', '/cmd_vel_keyboard'),
            ],
            parameters=[{
                'speed': 0.5,
                'turn': 1.0,
                'speed_limit': 1.0,
                'turn_limit': 2.0,
                'repeat_rate': 10.0,
            }],
            condition=condition,
        )
    )
    
    return nodes
