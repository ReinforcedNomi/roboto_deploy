# 遥控系统使用指南

## 📋 概述

本系统使用 `twist_mux` 实现多源速度命令仲裁，支持：
- 🎮 键盘控制（最高优先级）
- 🕹️ 手柄控制（中优先级）
- 🤖 自主控制（低优先级）

## 🔧 安装依赖

**重要说明**：以下包是**独立的**，需要分别安装。`twist_mux` 只是仲裁器，不包含遥控节点。

### 1. 安装 twist_mux（仲裁器）

```bash
sudo apt update
sudo apt install ros-humble-twist-mux
```

### 2. 安装键盘控制（必需）

```bash
# twist_mux 不包含键盘控制，必须单独安装
sudo apt install ros-humble-teleop-twist-keyboard
```

### 3. 安装 xterm（键盘控制窗口）

```bash
# 用于在新终端中显示键盘控制界面
sudo apt install xterm
```

### 4. （可选）安装手柄支持

```bash
# 手柄硬件驱动
sudo apt install ros-humble-joy

# Joy 消息到 Twist 消息转换
sudo apt install ros-humble-teleop-twist-joy
```

## 🚀 使用方法

### ⚠️ SSH 远程连接环境

如果你通过 **SSH 远程连接**到机器人（无图形界面），请使用以下方法：

#### 快速启动脚本（推荐）

```bash
# 运行 SSH 环境专用启动脚本
cd /home/jetson/roboto_deploy
./start_teleop_ssh.sh
```

该脚本会：
1. ✓ 检查依赖
2. ✓ 编译工作区
3. ✓ 启动 twist_mux
4. ✓ 显示键盘控制启动说明

#### 手动启动（SSH 环境）

**步骤 1：在第一个 SSH 终端启动 twist_mux**

```bash
source /home/jetson/roboto_deploy/install/setup.bash
ros2 launch inference teleop_no_xterm.launch.py
```

**步骤 2：在第二个 SSH 终端启动键盘控制**

```bash
# 新开一个 SSH 连接
source /home/jetson/roboto_deploy/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -r cmd_vel:=/cmd_vel_keyboard
```

**步骤 3：使用键盘控制**

在第二个终端（键盘控制）中按键即可控制机器人。

---

### 💻 本地图形界面环境

如果你在机器人本地操作（有图形界面），可以使用以下方法：

### 方式 1：单独启动遥控系统

```bash
# 终端 1：启动 twist_mux 和键盘控制（自动弹出 xterm 窗口）
ros2 launch inference teleop.launch.py

# 终端 2：启动机器人主程序
ros2 launch inference single_process.launch.py
# 或
ros2 launch inference multi_process.launch.py
```

### 方式 2：修改现有 launch 文件集成

在 `single_process.launch.py` 或 `multi_process.launch.py` 中添加遥控节点。

## ⌨️ 键盘控制说明

### 运动控制
```
Moving around:
   u    i    o
   j    k    l
   m    ,    .
```

- **i/,** : 前进/后退
- **j/l** : 左平移/右平移
- **u/o** : 前进+左转/前进+右转
- **m/.** : 后退+左转/后退+右转
- **k** : 停止

### 速度调整
- **q/z** : 增加/减少所有速度 10%
- **w/x** : 仅增加/减少线速度 10%
- **e/c** : 仅增加/减少角速度 10%

### 紧急停止
- **Space** : 紧急停止
- **Ctrl+C** : 退出

## 🎮 手柄控制说明（如启用）

- **Left Stick** : 前后左右移动
- **Right Stick** : 旋转
- **L1/LB** : 使能按钮（按住才能控制）
- **R1/RB** : Turbo 模式（更快速度）

## 📊 指令优先级

系统会自动选择优先级最高的活跃输入源：

| 输入源 | 话题 | 优先级 | 超时 |
|--------|------|--------|------|
| 键盘 | `/cmd_vel_keyboard` | 100 | 0.5s |
| 手柄 | `/cmd_vel_joy` | 90 | 0.5s |
| 自主 | `/cmd_vel_auto` | 10 | 1.0s |

**注意**：当高优先级输入源失效（超时）时，系统会自动切换到下一个优先级的输入源。

## 🔍 调试命令

### 查看当前活跃的输入源

```bash
ros2 topic echo /twist_mux/selected
```

### 查看所有可用输入源

```bash
ros2 topic list | grep cmd_vel
```

### 监控输出速度命令

```bash
ros2 topic echo /cmd_vel_mux
```

### 测试键盘输入

```bash
# 手动发布速度命令到键盘话题
ros2 topic pub /cmd_vel_keyboard geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

## ⚙️ 配置说明

配置文件位置：`inference/config/twist_mux.yaml`

### 修改优先级

```yaml
topics:
  keyboard:
    priority: 100  # 数字越大优先级越高
```

### 修改超时时间

```yaml
topics:
  keyboard:
    timeout: 0.5  # 秒，0表示永不超时
```

### 修改输出话题

```yaml
twist_mux:
  ros__parameters:
    cmd_vel_out: "/cmd_vel_mux"  # 修改为你需要的话题名
```

## 🚨 紧急停止

### 软件紧急停止

```bash
ros2 topic pub /emergency_stop std_msgs/msg/Bool "{data: true}" -1
```

### 解除紧急停止

```bash
ros2 topic pub /emergency_stop std_msgs/msg/Bool "{data: false}" -1
```

## 🔧 故障排查

### 问题 1：键盘没有响应

**解决方案**：
1. 确保 `teleop_twist_keyboard` 窗口处于焦点状态
2. 检查终端是否使用了 `xterm`（如果没有，安装：`sudo apt install xterm`）
3. **确认 `inference_node` 处于 `/cmd_vel` 控制模式**：
   - 查看启动日志，应显示 `Default control mode: /cmd_vel`
   - 或者在运行时按 'Y' 键切换到 `/cmd_vel` 模式
   - 如果默认是手柄模式，修改 `inference.yaml` 中的 `default_control_mode: "cmd_vel"`

### 问题 2：twist_mux 未找到

**解决方案**：
```bash
# 检查是否安装
ros2 pkg list | grep twist_mux

# 如果没有，安装
sudo apt install ros-humble-twist-mux
```

### 问题 3：多个输入源冲突

**解决方案**：
- 系统会自动选择优先级最高的活跃源
- 检查各输入源的超时设置是否合理
- 使用 `ros2 topic echo /twist_mux/selected` 查看当前选中的源

## ⚙️ 配置选项

### 设置默认控制模式

在 `inference/config/inference.yaml` 中配置：

```yaml
inference_node:
    ros__parameters:
        # 默认控制模式
        # "joy": 使用手柄控制（需要手柄硬件 /dev/input/js0）
        # "cmd_vel": 使用 /cmd_vel 话题控制（支持 twist_mux，推荐用于遥控）
        default_control_mode: "cmd_vel"
```

**说明**：
- **`"cmd_vel"`**（推荐）：启动时自动启用 `/cmd_vel` 控制，无需按 'Y' 切换
- **`"joy"`**：启动时默认使用手柄控制，需要手柄硬件

**适用场景**：
- 如果没有手柄，设置为 `"cmd_vel"`
- 如果有手柄且优先使用，设置为 `"joy"`
- 运行时可以随时按 'Y' 键切换模式

## 📝 修改 inference_node 订阅

为了使用 `twist_mux` 的输出，需要修改 `inference_node` 订阅 `/cmd_vel_mux` 而不是 `/cmd_vel`。

### 选项 1：修改代码（推荐）

在 `inference_node.hpp` 中修改订阅话题：

```cpp
cmd_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_mux",  // 改为 twist_mux 的输出
    sensor_data_qos,
    std::bind(&InferenceNode::subs_cmd_callback, this, std::placeholders::_1)
);
```

### 选项 2：使用 topic remap

在 launch 文件中添加重映射：

```python
Node(
    package='inference',
    executable='inference_node',
    remappings=[
        ('/cmd_vel', '/cmd_vel_mux'),
    ],
)
```

## 🎯 最佳实践

1. **开发阶段**：使用键盘控制，方便快速测试
2. **测试阶段**：使用手柄控制，更直观的操作体验
3. **部署阶段**：启用自主控制，必要时可手动接管

## 📚 相关文档

- [twist_mux 官方文档](https://github.com/ros-teleop/twist_mux)
- [teleop_twist_keyboard 文档](https://github.com/ros2/teleop_twist_keyboard)
- [teleop_twist_joy 文档](https://github.com/ros2/teleop_twist_joy)
