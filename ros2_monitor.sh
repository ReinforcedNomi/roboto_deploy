#!/bin/bash
# 监控 inference_node 和相关节点之间的数据循环
# 支持多种运行模式：simulator 模式、多进程模式、单进程模式
# 用于诊断和调试数据流

echo "=========================================="
echo "ROS2 数据流监控工具"
echo "=========================================="
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 检查 ROS2 环境
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}错误: ROS2 未安装或未 source${NC}"
    echo "请运行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# 1. 检查节点状态
echo "1. 检查节点状态:"
echo "----------------------------------------"
NODES=$(ros2 node list 2>/dev/null)

# 检查关键节点
if echo "$NODES" | grep -q "inference_node"; then
    echo -e "   ${GREEN}✓ inference_node${NC} - 运行中"
    # 检查 inference_node 的状态
    INFERENCE_RUNNING=$(ros2 service list 2>/dev/null | grep -q "/start_inference\|/stop_inference" && echo "yes" || echo "no")
else
    echo -e "   ${RED}✗ inference_node${NC} - 未运行"
fi

# 检查可能的传感器/执行器节点（根据运行模式不同）
if echo "$NODES" | grep -q "sim_mujoco_node"; then
    echo -e "   ${GREEN}✓ sim_mujoco_node${NC} - 运行中 (Simulator 模式)"
elif echo "$NODES" | grep -q "imu_node"; then
    echo -e "   ${GREEN}✓ imu_node${NC} - 运行中 (多进程模式)"
fi

if echo "$NODES" | grep -q "motors_node"; then
    echo -e "   ${GREEN}✓ motors_node${NC} - 运行中 (多进程模式)"
elif echo "$NODES" | grep -q "sim_mujoco_node"; then
    echo "      (Simulator 模式：sim_mujoco_node 提供执行器仿真)"
fi
echo ""

# 2. 检查服务状态
echo "2. 检查服务状态:"
echo "----------------------------------------"
SERVICES=$(ros2 service list 2>/dev/null | grep -E "init_motors|start_inference|stop_inference|reset_sim" || echo "")
if [ -n "$SERVICES" ]; then
    echo "$SERVICES" | while read service; do
        echo -e "   ${GREEN}✓${NC} $service"
    done
else
    echo -e "   ${YELLOW}⚠${NC} 未找到相关服务（节点可能未完全启动）"
fi
echo ""

# 3. 检查话题连接
echo "3. 检查话题连接:"
echo "----------------------------------------"

# /joint_command (inference -> 执行器节点)
echo "   /joint_command (inference_node -> 执行器节点):"
JOINT_CMD_INFO=$(ros2 topic info /joint_command --verbose 2>&1)
if echo "$JOINT_CMD_INFO" | grep -q "Publisher count"; then
    PUBLISHER_COUNT=$(echo "$JOINT_CMD_INFO" | grep -oP "Publisher count: \K\d+")
    PUBLISHER_NODES=$(echo "$JOINT_CMD_INFO" | sed -n '/Publisher count/,/Endpoint type: PUBLISHER/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$PUBLISHER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}发布者数量:${NC} $PUBLISHER_COUNT"
    else
        echo -e "      ${GREEN}发布者数量:${NC} $PUBLISHER_COUNT"
    fi
    if [ -n "$PUBLISHER_NODES" ]; then
        echo "$PUBLISHER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无发布者${NC}"
fi
if echo "$JOINT_CMD_INFO" | grep -q "Subscription count"; then
    SUBSCRIBER_COUNT=$(echo "$JOINT_CMD_INFO" | grep -oP "Subscription count: \K\d+")
    SUBSCRIBER_NODES=$(echo "$JOINT_CMD_INFO" | sed -n '/Subscription count/,/Endpoint type: SUBSCRIPTION/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$SUBSCRIBER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    else
        echo -e "      ${GREEN}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    fi
    if [ -n "$SUBSCRIBER_NODES" ]; then
        echo "$SUBSCRIBER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无订阅者${NC}"
fi
echo ""

# /imu (传感器节点 -> inference)
echo "   /imu (传感器节点 -> inference_node):"
IMU_INFO=$(ros2 topic info /imu --verbose 2>&1)
if echo "$IMU_INFO" | grep -q "Publisher count"; then
    PUBLISHER_COUNT=$(echo "$IMU_INFO" | grep -oP "Publisher count: \K\d+")
    # 提取发布者节点名称（在 "Publisher count" 和 "Endpoint type: PUBLISHER" 之间）
    PUBLISHER_NODES=$(echo "$IMU_INFO" | sed -n '/Publisher count/,/Endpoint type: PUBLISHER/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$PUBLISHER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}发布者数量:${NC} $PUBLISHER_COUNT"
    else
        echo -e "      ${GREEN}发布者数量:${NC} $PUBLISHER_COUNT"
    fi
    if [ -n "$PUBLISHER_NODES" ]; then
        echo "$PUBLISHER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无发布者${NC}"
fi
if echo "$IMU_INFO" | grep -q "Subscription count"; then
    SUBSCRIBER_COUNT=$(echo "$IMU_INFO" | grep -oP "Subscription count: \K\d+")
    # 提取订阅者节点名称（在 "Subscription count" 和 "Endpoint type: SUBSCRIPTION" 之间）
    SUBSCRIBER_NODES=$(echo "$IMU_INFO" | sed -n '/Subscription count/,/Endpoint type: SUBSCRIPTION/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$SUBSCRIBER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    else
        echo -e "      ${GREEN}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    fi
    if [ -n "$SUBSCRIBER_NODES" ]; then
        echo "$SUBSCRIBER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无订阅者${NC}"
fi
echo ""

# /joint_states (执行器节点 -> inference)
echo "   /joint_states (执行器节点 -> inference_node):"
JOINT_STATE_INFO=$(ros2 topic info /joint_states --verbose 2>&1)
if echo "$JOINT_STATE_INFO" | grep -q "Publisher count"; then
    PUBLISHER_COUNT=$(echo "$JOINT_STATE_INFO" | grep -oP "Publisher count: \K\d+")
    # 提取发布者节点名称（在 "Publisher count" 和 "Endpoint type: PUBLISHER" 之间）
    PUBLISHER_NODES=$(echo "$JOINT_STATE_INFO" | sed -n '/Publisher count/,/Endpoint type: PUBLISHER/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$PUBLISHER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}发布者数量:${NC} $PUBLISHER_COUNT"
    else
        echo -e "      ${GREEN}发布者数量:${NC} $PUBLISHER_COUNT"
    fi
    if [ -n "$PUBLISHER_NODES" ]; then
        echo "$PUBLISHER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无发布者${NC}"
fi
if echo "$JOINT_STATE_INFO" | grep -q "Subscription count"; then
    SUBSCRIBER_COUNT=$(echo "$JOINT_STATE_INFO" | grep -oP "Subscription count: \K\d+")
    # 提取订阅者节点名称（在 "Subscription count" 和 "Endpoint type: SUBSCRIPTION" 之间）
    SUBSCRIBER_NODES=$(echo "$JOINT_STATE_INFO" | sed -n '/Subscription count/,/Endpoint type: SUBSCRIPTION/p' | grep "Node name:" | sed 's/Node name: //')
    if [ "$SUBSCRIBER_COUNT" -gt 1 ]; then
        echo -e "      ${YELLOW}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    else
        echo -e "      ${GREEN}订阅者数量:${NC} $SUBSCRIBER_COUNT"
    fi
    if [ -n "$SUBSCRIBER_NODES" ]; then
        echo "$SUBSCRIBER_NODES" | while read node; do
            echo -e "        - ${GREEN}$node${NC}"
        done
    fi
else
    echo -e "      ${RED}✗ 无订阅者${NC}"
fi
echo ""

# 4. 监控数据频率（快速检查）
echo "4. 数据发布频率 (5秒采样):"
echo "----------------------------------------"
echo -e "${YELLOW}   开始监控，按 Ctrl+C 可提前停止...${NC}"
echo ""

# 串行监控，每个话题单独显示（避免输出混乱）
echo -e "${GREEN}   [/joint_command]${NC} (inference_node -> 执行器节点):"
timeout 5 ros2 topic hz /joint_command 2>&1 | grep -v "WARNING" | head -10 | sed 's/^/      /' || echo -e "      ${RED}✗ 无数据或超时${NC}"
echo ""

echo -e "${GREEN}   [/imu]${NC} (传感器节点 -> inference_node):"
timeout 5 ros2 topic hz /imu 2>&1 | grep -v "WARNING" | head -10 | sed 's/^/      /' || echo -e "      ${RED}✗ 无数据或超时${NC}"
echo ""

echo -e "${GREEN}   [/joint_states]${NC} (执行器节点 -> inference_node):"
timeout 5 ros2 topic hz /joint_states 2>&1 | grep -v "WARNING" | head -10 | sed 's/^/      /' || echo -e "      ${RED}✗ 无数据或超时${NC}"
echo ""

# 5. 显示最近的数据样本
echo "5. 最近的数据样本:"
echo "----------------------------------------"

echo "   /joint_command (最新命令):"
JOINT_CMD_SAMPLE=$(timeout 2 ros2 topic echo /joint_command --once 2>&1 | head -20)
if echo "$JOINT_CMD_SAMPLE" | grep -q "position:"; then
    echo "$JOINT_CMD_SAMPLE" | sed 's/^/      /'
    # 提取位置数量
    POS_COUNT=$(echo "$JOINT_CMD_SAMPLE" | grep -c "position:" || echo "0")
    if [ "$POS_COUNT" -gt 0 ]; then
        echo -e "      ${GREEN}✓ 包含 $POS_COUNT 个关节位置${NC}"
    fi
else
    echo -e "      ${RED}✗ 无数据或超时${NC}"
fi
echo ""

echo "   /imu (最新 IMU 数据):"
IMU_SAMPLE=$(timeout 2 ros2 topic echo /imu --once 2>&1 | head -20)
if echo "$IMU_SAMPLE" | grep -q "orientation:"; then
    echo "$IMU_SAMPLE" | sed 's/^/      /'
    echo -e "      ${GREEN}✓ IMU 数据有效${NC}"
else
    echo -e "      ${RED}✗ 无数据或超时${NC}"
fi
echo ""

echo "   /joint_states (最新关节状态):"
JOINT_STATE_SAMPLE=$(timeout 2 ros2 topic echo /joint_states --once 2>&1 | head -20)
if echo "$JOINT_STATE_SAMPLE" | grep -q "position:"; then
    echo "$JOINT_STATE_SAMPLE" | sed 's/^/      /'
    # 提取位置数量
    POS_COUNT=$(echo "$JOINT_STATE_SAMPLE" | grep -c "position:" || echo "0")
    if [ "$POS_COUNT" -gt 0 ]; then
        echo -e "      ${GREEN}✓ 包含 $POS_COUNT 个关节状态${NC}"
    fi
else
    echo -e "      ${RED}✗ 无数据或超时${NC}"
fi
echo ""

# 6. 诊断建议
echo "6. 诊断建议:"
echo "----------------------------------------"
ISSUES=0

if ! echo "$NODES" | grep -q "inference_node"; then
    echo -e "   ${RED}⚠ inference_node 未运行${NC}"
    echo "      解决方案: ros2 launch inference simulator.launch.py (Simulator 模式)"
    echo "                或 ros2 launch inference multi_process.launch.py (多进程模式)"
    echo "                或 ros2 launch inference single_process.launch.py (单进程模式)"
    ISSUES=$((ISSUES + 1))
fi

if ! echo "$JOINT_CMD_INFO" | grep -q "Publisher"; then
    echo -e "   ${RED}⚠ /joint_command 无发布者${NC}"
    echo "      可能原因: inference_node 未启动推理循环"
    echo "      解决方案: ros2 service call /start_inference std_srvs/srv/Trigger"
    ISSUES=$((ISSUES + 1))
fi

if ! echo "$IMU_INFO" | grep -q "Publisher"; then
    echo -e "   ${RED}⚠ /imu 无发布者${NC}"
    if echo "$NODES" | grep -q "sim_mujoco_node"; then
        echo "      可能原因: sim_mujoco_node 未正常运行 (Simulator 模式)"
    else
        echo "      可能原因: imu_node 未正常运行 (多进程模式)"
    fi
    ISSUES=$((ISSUES + 1))
fi

if ! echo "$JOINT_STATE_INFO" | grep -q "Publisher"; then
    echo -e "   ${RED}⚠ /joint_states 无发布者${NC}"
    if echo "$NODES" | grep -q "sim_mujoco_node"; then
        echo "      可能原因: sim_mujoco_node 未正常运行 (Simulator 模式)"
    else
        echo "      可能原因: motors_node 未正常运行 (多进程模式)"
    fi
    ISSUES=$((ISSUES + 1))
fi

if [ $ISSUES -eq 0 ]; then
    echo -e "   ${GREEN}✓ 所有检查通过，数据循环正常${NC}"
fi
echo ""

# 7. 有用的命令提示
echo "=========================================="
echo "有用的命令:"
echo "=========================================="
echo "  持续监控话题:"
echo "    ros2 topic echo /joint_command"
echo "    ros2 topic echo /imu"
echo "    ros2 topic echo /joint_states"
echo ""
echo "  查看发布频率:"
echo "    ros2 topic hz /joint_command"
echo "    ros2 topic hz /imu"
echo "    ros2 topic hz /joint_states"
echo ""
echo "  可视化节点图:"
echo "    rqt_graph"
echo ""
echo "  控制命令:"
echo "    启动推理: ros2 service call /start_inference std_srvs/srv/Trigger"
echo "    停止推理: ros2 service call /stop_inference std_srvs/srv/Trigger"
echo "    初始化:   ros2 service call /init_motors std_srvs/srv/Trigger"
echo "    重置仿真: ros2 topic pub /reset_sim std_msgs/msg/Empty --once"
echo ""
echo "  启动/停止:"
echo "    启动: ros2 launch inference simulator.launch.py"
echo "    停止: ./stop_simulator.sh 或 Ctrl+C"
echo "=========================================="
