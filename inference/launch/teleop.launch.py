"""
独立遥控控制 Launch 文件
启动 twist_mux 和键盘控制节点

用途：
- 独立启动 teleop 功能（配合其他已运行的节点，如 simulator enable_teleop:=false）
- 单独测试 teleop 功能
- 与 simulator.launch.py / multi_process.launch.py / single_process.launch.py 配合使用

注意：
- 默认 use_teleop_xterm:=true：键盘在 xterm 中（桌面或 VNC 下可见）；设为 false 时键盘占用运行本 launch 的终端
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
import sys

# 添加 launch 目录到 Python 路径，以便导入 teleop_component
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

from teleop_component import get_teleop_nodes

def generate_launch_description():
    use_teleop_xterm_arg = DeclareLaunchArgument(
        'use_teleop_xterm',
        default_value='true',
        description='Run keyboard in xterm (desktop/VNC); false = same terminal as this launch'
    )
    use_teleop_xterm = LaunchConfiguration('use_teleop_xterm')
    teleop_nodes = get_teleop_nodes(enable_teleop_arg=None, use_teleop_xterm_arg=use_teleop_xterm)

    return LaunchDescription([
        use_teleop_xterm_arg,
        *teleop_nodes
    ])
