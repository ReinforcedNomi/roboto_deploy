#!/bin/bash
#
# 机器人系统启动脚本
# 支持三种运行模式：单进程、多进程、Simulator
# 使用 tmux 管理多个窗口，inference_node 支持键盘输入
#

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# 工作区路径
WORKSPACE_DIR="/home/jetson/roboto_deploy"
SESSION_NAME="robot_system"

# 显示帮助信息
show_help() {
    echo -e "${BLUE}================================${NC}"
    echo -e "${BLUE}  机器人系统启动脚本${NC}"
    echo -e "${BLUE}================================${NC}\n"
    
    echo -e "${GREEN}用法:${NC}"
    echo -e "  $0 <mode>\n"
    
    echo -e "${GREEN}可用模式:${NC}"
    echo -e "  ${YELLOW}single${NC}      - 单进程模式（直接硬件访问）"
    echo -e "  ${YELLOW}multi${NC}       - 多进程模式（ROS 接口）"
    echo -e "  ${YELLOW}simulator${NC}   - Simulator 模式（模拟输入）"
    echo -e "  ${YELLOW}stop${NC}        - 停止当前会话\n"
    
    echo -e "${GREEN}说明:${NC}"
    echo -e "  • 使用 tmux 管理多个窗口"
    echo -e "  • inference_node 窗口支持键盘输入 (A/B/X/Y/Q)"
    echo -e "  • Ctrl+b 数字键切换窗口\n"
    
    echo -e "${GREEN}示例:${NC}"
    echo -e "  $0 single     # 启动单进程模式"
    echo -e "  $0 multi      # 启动多进程模式"
    echo -e "  $0 stop       # 停止系统\n"
}

# 检查 tmux 是否安装
check_tmux() {
    if ! command -v tmux &> /dev/null; then
        echo -e "${RED}错误: 未安装 tmux${NC}"
        echo -e "${YELLOW}请安装 tmux:${NC}"
        echo -e "  sudo apt install tmux\n"
        exit 1
    fi
}

# 停止现有会话
stop_session() {
    if tmux has-session -t $SESSION_NAME 2>/dev/null; then
        echo -e "${YELLOW}停止现有会话 '$SESSION_NAME'...${NC}"
        tmux kill-session -t $SESSION_NAME
        echo -e "${GREEN}✓ 会话已停止${NC}\n"
    else
        echo -e "${YELLOW}没有运行中的会话${NC}\n"
    fi
}

# 启动单进程模式
start_single_process() {
    echo -e "${CYAN}启动单进程模式...${NC}\n"
    
    # 创建新会话并启动 inference_node
    tmux new-session -d -s $SESSION_NAME -n "inference"
    
    # 在 inference 窗口运行 inference_node
    tmux send-keys -t $SESSION_NAME:inference "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:inference "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '=== Inference Node (单进程模式) ==='" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '按 A/B/X/Y/Q 键控制系统'" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo ''" C-m
    tmux send-keys -t $SESSION_NAME:inference "ros2 run inference inference_node --ros-args --params-file install/inference/share/inference/config/inference.yaml --params-file install/inference/share/inference/config/robot.yaml --params-file install/imu/share/imu/config/imu.yaml --params-file install/motors/share/motors/config/motors.yaml" C-m
    
    # 创建监控窗口
    tmux new-window -t $SESSION_NAME -n "monitor"
    tmux send-keys -t $SESSION_NAME:monitor "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:monitor "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:monitor "sleep 3" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '=== 系统监控 ==='" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看话题: ros2 topic list'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看节点: ros2 node list'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo ''" C-m
    
    # 选择 inference 窗口
    tmux select-window -t $SESSION_NAME:inference
}

# 启动多进程模式
start_multi_process() {
    echo -e "${CYAN}启动多进程模式...${NC}\n"
    
    # 创建新会话并启动 imu_node
    tmux new-session -d -s $SESSION_NAME -n "imu"
    tmux send-keys -t $SESSION_NAME:imu "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:imu "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:imu "echo '=== IMU Node ==='" C-m
    tmux send-keys -t $SESSION_NAME:imu "sleep 1" C-m
    tmux send-keys -t $SESSION_NAME:imu "ros2 run imu imu_node --ros-args --params-file install/imu/share/imu/config/imu.yaml" C-m
    
    # 创建 motors 窗口
    tmux new-window -t $SESSION_NAME -n "motors"
    tmux send-keys -t $SESSION_NAME:motors "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:motors "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:motors "echo '=== Motors Node ==='" C-m
    tmux send-keys -t $SESSION_NAME:motors "sleep 2" C-m
    tmux send-keys -t $SESSION_NAME:motors "ros2 run motors motors_node --ros-args --params-file install/motors/share/motors/config/motors.yaml" C-m
    
    # 创建 inference 窗口
    tmux new-window -t $SESSION_NAME -n "inference"
    tmux send-keys -t $SESSION_NAME:inference "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:inference "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '=== Inference Node (多进程模式) ==='" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '按 A/B/X/Y/Q 键控制系统'" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo ''" C-m
    tmux send-keys -t $SESSION_NAME:inference "sleep 3" C-m
    tmux send-keys -t $SESSION_NAME:inference "ros2 run inference inference_node --ros-args --params-file install/inference/share/inference/config/inference.yaml --params-file install/inference/share/inference/config/robot.yaml -p use_ros_topics:=true" C-m
    
    # 创建监控窗口
    tmux new-window -t $SESSION_NAME -n "monitor"
    tmux send-keys -t $SESSION_NAME:monitor "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:monitor "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:monitor "sleep 5" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '=== 系统监控 ==='" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看话题: ros2 topic list'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看节点: ros2 node list'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo ''" C-m
    
    # 选择 inference 窗口
    tmux select-window -t $SESSION_NAME:inference
}

# 启动 Simulator 模式
start_simulator() {
    echo -e "${CYAN}启动 Simulator 模式...${NC}\n"
    
    # 创建新会话并启动 imu_node
    tmux new-session -d -s $SESSION_NAME -n "imu"
    tmux send-keys -t $SESSION_NAME:imu "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:imu "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:imu "echo '=== IMU Node (Simulator) ==='" C-m
    tmux send-keys -t $SESSION_NAME:imu "sleep 1" C-m
    tmux send-keys -t $SESSION_NAME:imu "ros2 run imu imu_node --ros-args --params-file install/imu/share/imu/config/imu.yaml" C-m
    
    # 创建 inference 窗口
    tmux new-window -t $SESSION_NAME -n "inference"
    tmux send-keys -t $SESSION_NAME:inference "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:inference "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '=== Inference Node (Simulator 模式) ==='" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '按 A/B/X/Y/Q 键控制系统'" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo '注意：电机输出将发布到 /joint_command 话题'" C-m
    tmux send-keys -t $SESSION_NAME:inference "echo ''" C-m
    tmux send-keys -t $SESSION_NAME:inference "sleep 2" C-m
    tmux send-keys -t $SESSION_NAME:inference "ros2 run inference inference_node --ros-args --params-file install/inference/share/inference/config/inference.yaml --params-file install/inference/share/inference/config/robot.yaml -p use_ros_topics:=true" C-m
    
    # 创建监控窗口
    tmux new-window -t $SESSION_NAME -n "monitor"
    tmux send-keys -t $SESSION_NAME:monitor "cd $WORKSPACE_DIR" C-m
    tmux send-keys -t $SESSION_NAME:monitor "source install/setup.bash" C-m
    tmux send-keys -t $SESSION_NAME:monitor "sleep 3" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '=== 系统监控 ==='" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看 IMU 数据: ros2 topic echo /imu'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo '查看关节命令: ros2 topic echo /joint_command'" C-m
    tmux send-keys -t $SESSION_NAME:monitor "echo ''" C-m
    
    # 选择 inference 窗口
    tmux select-window -t $SESSION_NAME:inference
}

# 显示连接说明
show_connection_info() {
    echo -e "${BLUE}================================${NC}"
    echo -e "${BLUE}  系统已启动${NC}"
    echo -e "${BLUE}================================${NC}\n"
    
    echo -e "${GREEN}Tmux 快捷键:${NC}"
    echo -e "  ${YELLOW}Ctrl+b 1${NC}  - 切换到第一个窗口"
    echo -e "  ${YELLOW}Ctrl+b 2${NC}  - 切换到第二个窗口"
    echo -e "  ${YELLOW}Ctrl+b 3${NC}  - 切换到第三个窗口"
    echo -e "  ${YELLOW}Ctrl+b 4${NC}  - 切换到监控窗口"
    echo -e "  ${YELLOW}Ctrl+b n${NC}  - 下一个窗口"
    echo -e "  ${YELLOW}Ctrl+b p${NC}  - 上一个窗口"
    echo -e "  ${YELLOW}Ctrl+b d${NC}  - 分离会话（后台运行）"
    echo -e "  ${YELLOW}Ctrl+b [${NC}  - 滚动查看历史输出（q 退出）\n"
    
    echo -e "${GREEN}inference_node 控制键:${NC}"
    echo -e "  ${YELLOW}A${NC}  - 初始化/去初始化电机"
    echo -e "  ${YELLOW}X${NC}  - 重置电机"
    echo -e "  ${YELLOW}B${NC}  - 开始/暂停推理"
    echo -e "  ${YELLOW}Y${NC}  - 切换控制模式"
    echo -e "  ${YELLOW}Q${NC}  - 退出 inference_node\n"
    
    echo -e "${GREEN}管理命令:${NC}"
    echo -e "  ${YELLOW}tmux attach -t $SESSION_NAME${NC}  - 重新连接会话"
    echo -e "  ${YELLOW}$0 stop${NC}                        - 停止系统\n"
    
    echo -e "${BLUE}================================${NC}\n"
    echo -e "${GREEN}正在连接到 tmux 会话...${NC}\n"
}

# 主逻辑
main() {
    check_tmux
    
    case "$1" in
        single)
            # 停止现有会话
            if tmux has-session -t $SESSION_NAME 2>/dev/null; then
                stop_session
            fi
            
            start_single_process
            show_connection_info
            tmux attach-session -t $SESSION_NAME
            ;;
            
        multi)
            # 停止现有会话
            if tmux has-session -t $SESSION_NAME 2>/dev/null; then
                stop_session
            fi
            
            start_multi_process
            show_connection_info
            tmux attach-session -t $SESSION_NAME
            ;;
            
        simulator|sim)
            # 停止现有会话
            if tmux has-session -t $SESSION_NAME 2>/dev/null; then
                stop_session
            fi
            
            start_simulator
            show_connection_info
            tmux attach-session -t $SESSION_NAME
            ;;
            
        stop)
            stop_session
            ;;
            
        help|--help|-h|"")
            show_help
            ;;
            
        *)
            echo -e "${RED}错误: 未知模式 '$1'${NC}\n"
            show_help
            exit 1
            ;;
    esac
}

main "$@"
