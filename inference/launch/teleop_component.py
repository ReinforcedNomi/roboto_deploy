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
    nodes.extend(get_teleop_nodes(enable_teleop))  # 条件启动；键盘始终在 xterm 内
    # 独立 teleop.launch：
    nodes.extend(get_teleop_nodes(enable_teleop_arg=None, use_teleop_xterm_arg=...))
"""

from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory
import os


def get_teleop_nodes(enable_teleop_arg=None, use_teleop_xterm_arg=None):
    """
    返回 teleop 相关的节点列表

    Args:
        enable_teleop_arg: LaunchConfiguration；非 None 时 twist_mux 与键盘均仅在 enable_teleop==true 时启动，
            且键盘固定包在 xterm 中（适用于桌面/VNC 与 simulator、single、multi 集成）。
        use_teleop_xterm_arg: 仅当 enable_teleop_arg 为 None（独立 teleop.launch）时生效：
            true 用 xterm 跑键盘；false 在本终端跑键盘（需在运行 launch 的同一终端按键）。

    Returns:
        list: twist_mux 与 teleop_twist_keyboard 节点
    """
    twist_mux_config = os.path.join(
        get_package_share_directory('inference'),
        'config',
        'twist_mux.yaml',
    )

    nodes = []

    condition = IfCondition(enable_teleop_arg) if enable_teleop_arg is not None else None

    nodes.append(
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[twist_mux_config],
            remappings=[('/cmd_vel_out', '/cmd_vel')],
            condition=condition,
        )
    )

    if enable_teleop_arg is not None:
        # 与 simulator / single_process / multi_process 集成：避免「只起 mux 无键盘」导致 /cmd_vel 恒为 0
        keyboard_condition = IfCondition(enable_teleop_arg)
        # 1920x1080 下将 xterm 放到右侧上方（适度放大）
        prefix = 'xterm -geometry 60x20+1440+0 -hold -e'
    else:
        # teleop.launch.py：twist_mux 常驻；键盘由 use_teleop_xterm 决定是否在 xterm
        keyboard_condition = None
        if use_teleop_xterm_arg is None:
            prefix = 'xterm -hold -e'
        else:
            prefix = PythonExpression(
                ["'xterm -hold -e' if '", use_teleop_xterm_arg, "' == 'true' else ''"]
            )

    nodes.append(
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_keyboard',
            output='screen',
            prefix=prefix,
            remappings=[
                ('cmd_vel', '/cmd_vel_keyboard'),
            ],
            parameters=[
                {
                    'speed': 0.2,
                    'turn': 0.1,
                    'speed_limit': 1.0,
                    'turn_limit': 2.0,
                    'repeat_rate': 10.0,
                }
            ],
            condition=keyboard_condition,
        )
    )

    return nodes
