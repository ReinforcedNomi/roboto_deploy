#!/bin/bash
# 启动 simulator 模式并初始化 motors（自动启动推理）

echo "=========================================="
echo "启动 Simulator 模式"
echo "=========================================="

# 检查节点是否运行
if ! ros2 node list 2>/dev/null | grep -q "inference_node"; then
    echo "错误: inference_node 未运行"
    echo ""
    echo "请先运行 launch 文件："
    echo "  ros2 launch inference simulator.launch.py"
    echo ""
    echo "或者使用 screen/tmux 保持会话："
    echo "  screen -S simulator"
    echo "  ros2 launch inference simulator.launch.py"
    echo "  # 按 Ctrl+A 然后 D 分离会话"
    exit 1
fi

# 检查 sim_mujoco_node 是否运行
if ! ros2 node list 2>/dev/null | grep -q "sim_mujoco_node"; then
    echo "警告: sim_mujoco_node 未运行"
    echo "请确保 launch 文件已正确启动所有节点"
fi

echo ""
echo "初始化 motors (在 simulator 模式下会自动启动推理)..."
RESPONSE=$(ros2 service call /init_motors std_srvs/srv/Trigger 2>&1)

if [ $? -ne 0 ]; then
    echo "错误: 初始化 motors 失败"
    echo "$RESPONSE"
    exit 1
fi

# 检查响应消息
if echo "$RESPONSE" | grep -q "automatically\|started automatically"; then
    echo "✓ Motors 已初始化，推理已自动启动（simulator 模式）"
else
    echo "✓ Motors 已初始化"
    echo "提示: 如果推理未自动启动，请手动调用："
    echo "  ros2 service call /start_inference std_srvs/srv/Trigger"
fi

echo ""
echo "等待 1 秒让系统稳定..."
sleep 1

echo ""
echo "=========================================="
echo "Simulator 模式已启动！"
echo "=========================================="
echo ""
echo "检查数据循环状态:"
echo "  ros2 topic hz /joint_command"
echo "  ros2 topic hz /imu"
echo "  ros2 topic hz /joint_states"
echo ""
echo "查看数据流:"
echo "  ros2 topic echo /joint_command"
echo "  ros2 topic echo /imu"
echo "  ros2 topic echo /joint_states"
echo ""
echo "控制命令:"
echo "  停止推理:    ros2 service call /stop_inference std_srvs/srv/Trigger"
echo "  启动推理:    ros2 service call /start_inference std_srvs/srv/Trigger"
echo "  反初始化:    ros2 service call /deinit_motors std_srvs/srv/Trigger"
echo ""
echo "停止所有节点:"
echo "  ./stop_simulator.sh"
echo "  或按 Ctrl+C（如果在运行 launch 的终端中）"
echo "=========================================="
