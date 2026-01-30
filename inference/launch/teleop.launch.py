"""
独立遥控控制 Launch 文件
启动 twist_mux 和键盘控制节点

用途：
- 独立启动 teleop 功能（配合其他已运行的节点）
- 单独测试 teleop 功能
- 与 simulator.launch.py / multi_process.launch.py / single_process.launch.py 配合使用

注意：
- 现在主要的 launch 文件都支持 enable_teleop 参数，通常不需要单独启动此文件
- 但如果需要独立控制 teleop 的生命周期，仍可使用此文件
"""

from launch import LaunchDescription
import os
import sys

# 添加 launch 目录到 Python 路径，以便导入 teleop_component
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

from teleop_component import get_teleop_nodes

def generate_launch_description():
    # 使用可复用组件，不传入条件参数（总是启动）
    teleop_nodes = get_teleop_nodes(enable_teleop_arg=None)
    
    return LaunchDescription(teleop_nodes)
