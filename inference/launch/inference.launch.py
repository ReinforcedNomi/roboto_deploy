"""
Inference Node Launch 文件（ROS 模式）
单独启动 inference_node，使用 ROS 话题接口

用途：
- 配合其他已运行的节点（imu_node, motors_node）使用
- 多进程硬件模式下的独立启动
- 测试和调试 inference_node

注意：
- 此 launch 文件强制使用 ROS 话题接口（use_ros_topics: True）
- 需要确保 imu_node 和 motors_node 已启动并发布相应话题
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取配置文件路径
    inference_config = os.path.join(
        get_package_share_directory("inference"),
        "config",
        "inference.yaml",
    )
    
    robot_config = os.path.join(
        get_package_share_directory("inference"),
        "config",
        "robot.yaml",
    )
    
    motor_config = os.path.join(
        get_package_share_directory("motors"),
        "config",
        "motors.yaml",
    )
    
    return LaunchDescription([
        Node(
            package="inference",
            executable="inference_node",
            name="inference_node",
            output="screen",
            parameters=[
                inference_config,
                robot_config,
                motor_config,  # 加载 motors.yaml 获取 kp, kd 等参数
                {'use_ros_topics': True}  # 强制使用 ROS 话题接口
            ],
            # prefix=["xterm -e gdb -ex run --args"],  # 调试时取消注释
        ),
    ])
