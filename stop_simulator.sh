#!/bin/bash
# 停止 simulator 模式

echo "=========================================="
echo "停止 Simulator 模式"
echo "=========================================="

# 方法 1: 先尝试优雅停止（通过服务）
echo "1. 尝试优雅停止..."
if ros2 service list 2>/dev/null | grep -q "/stop_inference"; then
    echo "   停止推理..."
    ros2 service call /stop_inference std_srvs/srv/Trigger 2>/dev/null
    sleep 0.5
fi

if ros2 service list 2>/dev/null | grep -q "/deinit_motors"; then
    echo "   反初始化 motors..."
    ros2 service call /deinit_motors std_srvs/srv/Trigger 2>/dev/null
    sleep 0.5
fi

# 方法 2: 停止进程
echo ""
echo "2. 停止进程..."

# 停止 inference_node
INFERENCE_PIDS=$(pgrep -f "inference_node" | grep -v grep)
if [ -n "$INFERENCE_PIDS" ]; then
    echo "   停止 inference_node (PID: $INFERENCE_PIDS)..."
    kill -TERM $INFERENCE_PIDS 2>/dev/null
    sleep 1
    # 如果还在运行，强制停止
    if pgrep -f "inference_node" > /dev/null; then
        echo "   强制停止 inference_node..."
        pkill -9 -f inference_node
    fi
else
    echo "   inference_node 未运行"
fi

# 停止 sim_mujoco_node
MUJOCO_PIDS=$(pgrep -f "sim_mujoco_node" | grep -v grep)
if [ -n "$MUJOCO_PIDS" ]; then
    echo "   停止 sim_mujoco_node (PID: $MUJOCO_PIDS)..."
    kill -TERM $MUJOCO_PIDS 2>/dev/null
    sleep 1
    # 如果还在运行，强制停止
    if pgrep -f "sim_mujoco_node" > /dev/null; then
        echo "   强制停止 sim_mujoco_node..."
        pkill -9 -f sim_mujoco_node
    fi
else
    echo "   sim_mujoco_node 未运行"
fi

# 验证
echo ""
echo "3. 验证停止状态..."
REMAINING=$(pgrep -f "sim_mujoco_node|inference_node" | wc -l)
if [ "$REMAINING" -eq 0 ]; then
    echo "   ✓ 所有节点已停止"
else
    echo "   ✗ 仍有 $REMAINING 个进程在运行:"
    pgrep -f "sim_mujoco_node|inference_node"
fi

echo ""
echo "检查 ROS2 节点:"
NODES=$(ros2 node list 2>&1 | grep -E "sim_mujoco|inference" || echo "")
if [ -z "$NODES" ]; then
    echo "   ✓ 没有相关节点"
else
    echo "   仍在运行的节点:"
    echo "$NODES" | sed 's/^/     /'
fi

echo ""
echo "=========================================="
echo "停止完成"
echo "=========================================="
