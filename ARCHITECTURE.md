# 系统架构文档

> 完整的系统架构设计、模式说明和使用指南

---

## 📑 目录

- [1. 架构概述](#1-架构概述)
- [2. 三种运行模式](#2-三种运行模式)
  - [2.1 单进程模式](#21-单进程模式)
  - [2.2 多进程模式](#22-多进程模式)
  - [2.3 Simulator 模式](#23-simulator-模式)
- [3. 话题架构设计](#3-话题架构设计)
  - [3.1 话题统一设计](#31-话题统一设计)
  - [3.2 话题配置说明](#32-话题配置说明)
  - [3.3 两种模式话题对比](#33-两种模式话题对比)
- [4. 数据流设计](#4-数据流设计)
- [5. 电机控制模式](#5-电机控制模式)
- [6. 快速开始](#6-快速开始)
- [7. 性能优化建议](#7-性能优化建议)

---

## 1. 架构概述

### 1.1 系统组成

```
┌─────────────────────────────────────────────────────┐
│                   Roboto 控制系统                     │
├─────────────────────────────────────────────────────┤
│                                                     │
│  ┌──────────┐   ┌──────────────┐   ┌──────────┐   │
│  │ IMU      │   │ Inference    │   │ Motors   │   │
│  │ 传感器    │──>│ 推理节点      │──>│ 执行器    │   │
│  │          │   │              │   │          │   │
│  │ • 角速度  │   │ • 神经网络   │   │ • 23 DOF │   │
│  │ • 姿态    │   │ • 状态估计   │   │ • MIT 模式│   │
│  └──────────┘   │ • 策略输出   │   └──────────┘   │
│                 └──────────────┘                   │
│                                                     │
│  数据频率：                                          │
│  • IMU: 1000 Hz                                    │
│  • Inference: 200 Hz (5ms)                         │
│  • Motors: 1000 Hz                                 │
└─────────────────────────────────────────────────────┘
```

### 1.2 核心特性

- **高频实时控制**：推理 200Hz，电机控制 1000Hz
- **灵活架构**：支持单进程、多进程、仿真三种模式
- **可扩展性**：模块化设计，易于添加新功能
- **ROS2 原生**：完整的 ROS2 接口支持

---

## 2. 三种运行模式

系统支持三种架构模式，适用于不同的开发和部署场景。

### 2.1 单进程模式（Single Process Mode）

#### 架构图

```
┌────────────────────────────────────────────┐
│         inference_node (单进程)             │
│                                            │
│  真实 IMU 硬件 ──> 推理 ──> 真实电机硬件    │
│    (直接调用)            (直接调用)         │
│                                            │
│  发布话题（供外部监控）：                   │
│  • /imu                                    │
│  • /joint_states                           │
│  • /action                                 │
└────────────────────────────────────────────┘
```

#### 配置

```yaml
# inference.yaml
inference_node:
    ros__parameters:
        use_ros_topics: false  # 单进程模式
```

#### 启动

```bash
ros2 launch inference single_process.launch.py
```

#### 特点

| 特性 | 描述 |
|-----|------|
| **进程数** | 1 个（`inference_node`） |
| **通信方式** | 直接函数调用 |
| **性能** | ⭐⭐⭐⭐⭐ 最优（无进程间通信开销） |
| **延迟** | ⭐⭐⭐⭐⭐ 最低（~微秒级） |
| **灵活性** | ⭐ 最低（硬件耦合） |
| **调试难度** | ⭐⭐⭐⭐ 较难（所有逻辑在一起） |

#### 数据流

```cpp
// 直接调用硬件接口
ang_vel_ = imu_->get_ang_vel();              // ← 直接读 IMU
motor->motor_mit_cmd(pos, vel, kp, kd, t);   // → 直接控制电机
```

#### 优势

- ✅ **性能最优**：无 ROS 通信开销
- ✅ **延迟最低**：直接函数调用
- ✅ **部署简单**：只需启动一个节点
- ✅ **资源占用少**：单进程，内存和 CPU 占用最小

#### 劣势

- ❌ **硬件耦合**：所有硬件必须可用
- ❌ **调试困难**：无法单独测试模块
- ❌ **不支持仿真**：必须有真实硬件
- ❌ **不支持分布式**：所有硬件必须本地连接

#### 适用场景

- ✅ **生产部署**：性能要求高的实际运行
- ✅ **嵌入式系统**：资源受限的环境
- ✅ **硬件齐全**：所有硬件可用且稳定
- ✅ **实时控制**：对延迟要求极高的场景

---

### 2.2 多进程模式（Multi Process Mode）

#### 架构图

```
┌─────────────┐  /imu      ┌──────────────┐  /joint_command  ┌─────────────┐
│  imu_node   │ ─────────> │inference_node│ ──────────────> │ motors_node │
│ (真实硬件)   │            │   (推理)     │                 │ (真实硬件)   │
└─────────────┘            └──────────────┘                 └─────────────┘
  独立进程                    独立进程                         独立进程
  1000Hz                     200Hz                           1000Hz
                                  ↑                               │
             /joint_states        │                               │
                  └───────────────┴───────────────────────────────┘
```

#### 配置

```yaml
# inference.yaml
inference_node:
    ros__parameters:
        use_ros_topics: true  # 多进程模式
        sensor_imu_topic: "/imu"
        sensor_joint_state_topic: "/joint_states"
        joint_command_topic: "/joint_command"
```

#### 启动

```bash
ros2 launch inference multi_process.launch.py
```

#### 特点

| 特性 | 描述 |
|-----|------|
| **进程数** | 3 个（`imu_node` + `inference_node` + `motors_node`） |
| **通信方式** | ROS2 话题（发布/订阅） |
| **性能** | ⭐⭐⭐⭐ 良好（有序列化开销） |
| **延迟** | ⭐⭐⭐⭐ 较低（~毫秒级） |
| **灵活性** | ⭐⭐⭐⭐⭐ 最高（完全解耦） |
| **调试难度** | ⭐⭐ 最易（模块独立） |

#### 数据流

```cpp
// 通过 ROS 话题通信
imu_node     ──publish──> /imu           ──subscribe──> inference_node
motors_node  ──publish──> /joint_states  ──subscribe──> inference_node
inference_node ──publish──> /joint_command ──subscribe──> motors_node
```

#### 优势

- ✅ **完全解耦**：各模块独立运行
- ✅ **易于调试**：可以单独测试/替换任意模块
- ✅ **支持分布式**：节点可以运行在不同机器
- ✅ **数据录制**：可以用 `ros2 bag` 录制回放
- ✅ **监控友好**：可以实时查看所有话题数据
- ✅ **容错性好**：单个节点崩溃不影响其他节点

#### 劣势

- ⚠️ **性能开销**：ROS 序列化和通信有开销
- ⚠️ **延迟增加**：跨进程通信比直接调用慢
- ⚠️ **资源占用**：多进程占用更多内存和 CPU
- ⚠️ **配置复杂**：需要管理多个节点和话题

#### 适用场景

- ✅ **开发阶段**：需要频繁调试和修改
- ✅ **测试验证**：需要录制数据和回放
- ✅ **分布式系统**：硬件分布在多台机器
- ✅ **模块化开发**：团队协作，各自开发模块
- ✅ **系统集成**：需要与其他 ROS 系统对接

---

### 2.3 Simulator 模式（Simulator Mode）

#### 架构图

```
┌──────────────┐  /imu      ┌──────────────┐  /joint_command  ┌──────────────┐
│ imu_node     │ ─────────> │inference_node│ ──────────────> │ motors_node  │
│ (真实/模拟)   │            │   (推理)     │                 │ (真实/模拟)   │
└──────────────┘            └──────────────┘                 └──────────────┘
   可选真实硬件                  真实算法                        可选真实硬件
   或模拟节点                                                  或模拟节点
                                  ↑                               │
             /joint_states        │                               │
                  └───────────────┴───────────────────────────────┘
```

#### 灵活组合

| 组合 | IMU | Motor | 用途 |
|-----|-----|-------|------|
| **组合 1** | ✅ 真实 | ❌ 模拟 | 测试 IMU 数据处理，电机安全 |
| **组合 2** | ❌ 模拟 | ✅ 真实 | 测试控制算法，无需 IMU |
| **组合 3** | ❌ 模拟 | ❌ 模拟 | 纯软件仿真，无需硬件 |
| **组合 4** | ✅ 真实 | ✅ 真实 | 等同于多进程模式 |
| **组合 5** | 📼 回放 | ❌ 模拟 | 数据回放测试 |
| **组合 6** | 📼 回放 | ✅ 真实 | 用历史数据测试电机 |

#### 配置

```yaml
# inference.yaml
inference_node:
    ros__parameters:
        use_ros_topics: true  # 必须使用 ROS 接口
        sensor_imu_topic: "/imu"
        sensor_joint_state_topic: "/joint_states"
        joint_command_topic: "/joint_command"
```

#### 启动

```bash
# 示例：真实 IMU + 模拟电机
ros2 launch inference simulator.launch.py
```

#### 特点

| 特性 | 描述 |
|-----|------|
| **进程数** | 2-3 个（取决于组合） |
| **通信方式** | ROS2 话题 |
| **性能** | ⭐⭐⭐⭐ 良好 |
| **延迟** | ⭐⭐⭐⭐ 较低 |
| **灵活性** | ⭐⭐⭐⭐⭐ 最高 |
| **安全性** | ⭐⭐⭐⭐⭐ 最高（模拟不损坏硬件） |

#### 优势

- ✅ **极高灵活性**：任意组合真实/模拟组件
- ✅ **开发安全**：测试算法不损坏硬件
- ✅ **硬件容错**：部分硬件故障也能开发
- ✅ **快速迭代**：无需等待硬件准备
- ✅ **数据回放**：可以用历史数据反复测试
- ✅ **CI/CD 友好**：自动化测试无需硬件

#### 劣势

- ⚠️ **需要实现模拟器**：需要额外开发模拟节点
- ⚠️ **仿真精度**：模拟可能与真实硬件有差异
- ⚠️ **配置复杂**：需要管理多种组合

#### 适用场景

- ✅ **算法开发**：专注算法，不关心硬件细节
- ✅ **安全测试**：测试新算法避免损坏硬件
- ✅ **硬件维修期**：硬件不可用时继续开发
- ✅ **教学演示**：无需真实硬件的演示
- ✅ **CI/CD**：自动化测试和持续集成
- ✅ **多团队协作**：算法团队和硬件团队并行开发

#### Simulator 数据流与频率匹配

推理侧：推理周期 dt*decimation（50Hz），apply_action 周期 dt（200Hz）发布 joint_command；推理读 IMU/joint_states 回调缓存。仿真侧：sim_mujoco 每收到 joint_command 执行 CmdCallback，写目标、多次 mj_step、发布一次 /imu 和 /joint_states，故 IMU 与 joint_states 发布频率等于 joint_command 频率（200Hz）。结论：IMU 与 state 以 200Hz 更新、推理以 50Hz 采样，每次推理使用最新观测；仿真每命令推进 dt 秒与 5ms 动作一致；sim 的 dt_ 与 inference 的 dt 一致则频率匹配。

---

### 2.4 三种模式对比

#### 性能对比

| 指标 | 单进程模式 | 多进程模式 | Simulator 模式 |
|-----|-----------|-----------|---------------|
| **延迟** | < 10 μs | ~1-2 ms | ~1-2 ms |
| **吞吐量** | 最高 | 高 | 高 |
| **CPU 占用** | 低 | 中 | 中 |
| **内存占用** | 低 | 高 | 高 |

#### 功能对比

| 功能 | 单进程模式 | 多进程模式 | Simulator 模式 |
|-----|-----------|-----------|---------------|
| **模块解耦** | ❌ | ✅ | ✅ |
| **独立调试** | ❌ | ✅ | ✅ |
| **数据录制** | ⚠️ 部分 | ✅ | ✅ |
| **分布式** | ❌ | ✅ | ✅ |
| **仿真支持** | ❌ | ⚠️ 困难 | ✅ |
| **硬件容错** | ❌ | ❌ | ✅ |

#### 开发阶段推荐

| 阶段 | 推荐模式 | 理由 |
|-----|---------|------|
| **算法开发** | Simulator 模式 | 无需硬件，快速迭代 |
| **集成测试** | 多进程模式 | 模块化测试，易于调试 |
| **系统验证** | 多进程模式 | 完整功能验证 |
| **性能优化** | 单进程模式 | 测试最终性能 |
| **生产部署** | 单进程模式 | 最优性能和稳定性 |

---

## 3. 话题架构设计

### 3.1 话题统一设计

#### 设计原则

系统采用**统一的话题命名**，两种模式使用相同的话题名称：

```yaml
# 统一话题配置（两种模式都使用）
sensor_imu_topic: "/imu"
sensor_joint_state_topic: "/joint_states"
action_topic: "/action"
joint_command_topic: "/joint_command"  # 仅多进程/Simulator 模式
```

#### 话题列表

| 话题名称 | 消息类型 | 频率 | 用途 |
|---------|---------|------|------|
| `/imu` | `sensor_msgs/Imu` | 1000Hz | IMU 数据（角速度、姿态） |
| `/joint_states` | `sensor_msgs/JointState` | 1000Hz | 关节状态（位置、速度、力矩） |
| `/action` | `sensor_msgs/JointState` | 200Hz | 神经网络输出的原始动作 |
| `/joint_command` | `sensor_msgs/JointState` | 200Hz | 关节命令（仅多进程模式） |

---

### 3.2 话题配置说明

#### 配置参数

```yaml
# inference.yaml
inference_node:
    ros__parameters:
        # 模式开关
        use_ros_topics: false  # false=单进程, true=多进程/Simulator
        
        # 话题配置（两种模式都生效）
        sensor_imu_topic: "/imu"
        sensor_joint_state_topic: "/joint_states"
        action_topic: "/action"
        joint_command_topic: "/joint_command"
```

#### 话题使用

| 参数 | 单进程模式 | 多进程/Simulator 模式 |
|-----|-----------|---------------------|
| `sensor_imu_topic` | **发布**（供外部监控） | **订阅**（从 imu_node） |
| `sensor_joint_state_topic` | **发布**（供外部监控） | **订阅**（从 motors_node） |
| `action_topic` | **发布** | **发布** |
| `joint_command_topic` | ❌ 不使用 | **发布**（到 motors_node） |

---

### 3.3 两种模式话题对比

#### 单进程模式

```
inference_node (单进程):
    IMU 硬件 ──直接读取──> 推理 ──直接控制──> 电机硬件
                         │
                         ├─ 发布 /imu
                         ├─ 发布 /joint_states
                         └─ 发布 /action
                               ↓
                         外部订阅者（监控、录制）
```

**发布者**：
- `/imu`: `inference_node` ✅
- `/joint_states`: `inference_node` ✅
- `/action`: `inference_node` ✅

**订阅者**：
- 外部工具（rviz, rqt, rosbag 等）

---

#### 多进程/Simulator 模式

```
imu_node ────/imu───────> inference_node ────/joint_command───> motors_node
                              │                                      │
                              ├─── /action ──────> 外部订阅者          │
                              │                                      │
                              └────────/joint_states ────────────────┘
```

**发布者**：
- `/imu`: `imu_node` ✅
- `/joint_states`: `motors_node` ✅ (1000Hz 高频)
- `/action`: `inference_node` ✅
- `/joint_command`: `inference_node` ✅

**订阅者**：
- `/imu`: `inference_node` ✅
- `/joint_states`: `inference_node` ✅
- `/joint_command`: `motors_node` ✅

---

## 4. 数据流设计

### 4.1 单进程模式数据流

```cpp
// 推理循环 (200Hz)
void InferenceNode::inference() {
    // 1. 读取 IMU 数据（直接调用）
    ang_vel_ = imu_->get_ang_vel();
    quat_ = imu_->get_quat();
    publish_imu();  // 发布供外部监控
    
    // 2. 读取关节状态（在 apply_action 中直接读取）
    // joint_obs_ 由 exec_motors_parallel 更新
    
    // 3. 神经网络推理
    run_inference(obs_, actions_);
    publish_action();
    
    // 4. 应用动作（直接控制电机）
    apply_action(actions_);
    // ├─ 读取当前状态: exec_motors_parallel(读)
    // ├─ 发布 /joint_states
    // └─ 发送命令: exec_motors_parallel(写)
}
```

**关键点**：
- ✅ `/joint_states` 在 `apply_action()` 中发布
- ✅ 数据读取后立即发布（最新数据）
- ✅ 所有硬件访问都是直接调用

---

### 4.2 多进程模式数据流

```cpp
// IMU 节点 (1000Hz)
imu_node:
    read_hardware() → publish(/imu)

// 电机节点 (1000Hz)
motors_node:
    read_motors() → publish(/joint_states)
    subscribe(/joint_command) → write_motors()

// 推理节点 (200Hz)
inference_node:
    subscribe(/imu) → callback更新 ang_vel_, quat_
    subscribe(/joint_states) → callback更新 joint_obs_
    inference() {
        // IMU 数据已在回调中更新
        // 关节数据已在回调中更新
        run_inference(obs_, actions_)
        publish(/action)
        publish(/joint_command)  // 发送给 motors_node
    }
```

**关键点**：
- ✅ `/joint_states` 由 `motors_node` 发布（1000Hz 高频）
- ✅ `inference_node` 不发布 `/joint_states`（避免冲突）
- ✅ 所有通信通过 ROS 话题

---

### 4.3 /joint_states 发布策略

#### 为什么在不同模式下由不同节点发布？

```
单进程模式:
    inference_node 读电机 → 立即发布 /joint_states
    原因: 无其他节点，必须自己发布

多进程模式:
    motors_node 读电机 → 发布 /joint_states (1000Hz)
    inference_node 不发布 /joint_states
    原因: 
        1. motors_node 已经高频发布
        2. 避免两个节点发布同一话题造成冲突
        3. 外部工具需要高频数据（1000Hz > 200Hz）
```

#### 发布位置优化

**单进程模式**：
```cpp
void InferenceNode::apply_action() {
    // 1. 读取电机状态
    exec_motors_parallel(/* 读取 */);
    
    // 2. 立即发布（数据最新）
    publish_joint_states();
    
    // 3. 发送控制命令
    exec_motors_parallel(/* 写入 */);
}
```

**优势**：
- ✅ 数据读取后立即发布，延迟最低
- ✅ 外部订阅者获得最新数据

---

## 5. 电机控制模式

系统支持三种电机控制模式，通过配置文件切换。

### 5.1 支持的控制模式

| 模式 | 名称 | 适用场景 | 特点 |
|-----|------|---------|------|
| **MIT** | 阻抗控制 | 灵活机器人、腿式机器人 | 可调刚度和阻尼，顺应性好 |
| **POS** | 位置控制 | 固定轨迹、精确定位 | 精确但刚性，适合重复任务 |
| **SPD** | 速度控制 | 轮式移动、风扇 | 恒速运动 |

### 5.2 配置方法

```yaml
# inference.yaml
inference_node:
    ros__parameters:
        # 电机控制模式配置
        motor_control_mode: "MIT"  # 可选: "MIT", "POS", "SPD"
        motor_max_speed: 10.0      # POS 模式下的最大速度 (rad/s)
        
        # MIT 模式的 PD 参数
        kp: [100.0, 100.0, ...]
        kd: [2.0, 2.0, ...]
```

### 5.3 三种模式详解

#### MIT 模式（阻抗控制）- 默认推荐

```cpp
motor->motor_mit_cmd(
    target_pos,  // 目标位置 (rad)
    target_vel,  // 目标速度 (rad/s)，通常为 0
    kp,          // 比例增益（刚度）
    kd,          // 微分增益（阻尼）
    feedforward  // 前馈力矩 (Nm)
);
```

**特点**：
- ✅ 可调刚度：通过 kp 调节
- ✅ 可调阻尼：通过 kd 调节
- ✅ 柔顺性好：适合接触环境
- ✅ 力矩控制：可直接控制输出力矩

**适用场景**：
- 腿式机器人（需要接触地面）
- 灵巧操作（需要力反馈）
- 强化学习控制

---

#### POS 模式（位置控制）

```cpp
motor->motor_pos_cmd(
    target_pos,   // 目标位置 (rad)
    max_speed,    // 最大速度 (rad/s)
    ignore_limit  // 是否忽略限位
);
```

**特点**：
- ✅ 精确定位：内部 PID 控制
- ✅ 速度限制：可设定最大速度
- ❌ 刚性大：不适合接触环境
- ❌ 无力控制：无法直接控制力矩

**适用场景**：
- 工业机械臂（固定轨迹）
- 搬运机器人（精确定位）
- 服务机器人（重复任务）

---

#### SPD 模式（速度控制）

```cpp
motor->motor_spd_cmd(
    target_speed  // 目标速度 (rad/s)
);
```

**特点**：
- ✅ 恒速运动
- ❌ 无位置控制
- ❌ 不适合腿式机器人

**适用场景**：
- 轮式移动底盘
- 风扇、泵
- 传送带

---

### 5.4 控制模式切换

#### 方法：修改配置文件

```yaml
# 切换到 POS 模式
motor_control_mode: "POS"
motor_max_speed: 10.0

# 切换到 SPD 模式
motor_control_mode: "SPD"

# 保持 MIT 模式（默认）
motor_control_mode: "MIT"
kp: [100.0, 100.0, ...]
kd: [2.0, 2.0, ...]
```

#### 代码实现

```cpp
// inference_node.cpp - apply_action()
if (motor_control_mode_ == "MIT") {
    motor->motor_mit_cmd(target_pos, 0.0f, kp, kd, 0.0f);
} else if (motor_control_mode_ == "POS") {
    motor->motor_pos_cmd(target_pos, motor_max_speed_, false);
} else if (motor_control_mode_ == "SPD") {
    motor->motor_spd_cmd(target_speed);
}
```

---

## 6. 快速开始

### 6.1 选择运行模式

```
需要什么？
│
├─ 最高性能？         ──> 单进程模式
├─ 易于调试？         ──> 多进程模式
├─ 支持仿真？         ──> Simulator 模式
├─ 硬件不全？         ──> Simulator 模式
└─ 生产部署？         ──> 单进程模式
```

### 6.2 快速启动

#### 单进程模式

```bash
# 1. 确保配置正确
# inference.yaml: use_ros_topics: false

# 2. 启动
ros2 launch inference single_process.launch.py

# 3. 监控（可选）
ros2 topic echo /imu
ros2 topic echo /joint_states
ros2 topic echo /action
```

---

#### 多进程模式

```bash
# 1. 确保配置正确
# inference.yaml: use_ros_topics: true

# 2. 启动所有节点
ros2 launch inference multi_process.launch.py

# 3. 监控
ros2 topic list
ros2 topic echo /imu
ros2 topic echo /joint_states
ros2 topic echo /joint_command
```

---

#### Simulator 模式

```bash
# 1. 修改 simulator.launch.py
# 注释/取消注释相应节点

# 2. 启动
ros2 launch inference simulator.launch.py

# 3. 或启动模拟节点（如果已实现）
ros2 run simulation mock_imu_node
ros2 run simulation mock_motor_node
```

---

### 6.3 数据录制与回放

```bash
# 录制数据
ros2 bag record /imu /joint_states /action /joint_command

# 回放数据
ros2 bag play recorded_data.db3

# 配合 Simulator 模式测试
# 1. 启动推理和模拟电机
ros2 launch inference simulator.launch.py
# 2. 回放 IMU 数据
ros2 bag play --topics /imu recorded_data.db3
```

---

## 7. 性能优化建议

### 7.1 实时性优化

#### QoS 设置

```cpp
// 传感器数据：最佳努力 + 易失性
rclcpp::QoS sensor_data_qos = rclcpp::QoS(10)
    .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
    .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

// 控制命令：可靠 + 易失性
rclcpp::QoS control_command_qos = rclcpp::QoS(10)
    .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE)
    .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
```

#### 线程优先级

```cpp
// 设置实时优先级
struct sched_param param;
param.sched_priority = 80;
pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
```

---

### 7.2 通信优化

#### Zero-Copy（进程内通信）

```bash
# 启用 ROS2 进程内通信优化
export ROS_DISABLE_LOANED_MESSAGES=0
```

#### DDS 配置

使用 FastDDS 共享内存传输：

```xml
<!-- rt_fastdds_profile.xml -->
<transport_descriptors>
    <transport_descriptor>
        <transport_id>shm_transport</transport_id>
        <type>SHM</type>
    </transport_descriptor>
</transport_descriptors>
```

---

### 7.3 推理优化

#### TensorRT 加速

```yaml
# inference.yaml
execution_provider: "tensorrt"
trt_fp16_enable: true  # Jetson 推荐
trt_max_workspace_size: 2147483648  # 2GB
```

#### 线程数优化

```yaml
intra_threads: 1  # 单线程推理（避免竞争）
```

---

### 7.4 性能测试

```bash
# 1. 查看话题频率
ros2 topic hz /imu
ros2 topic hz /joint_states
ros2 topic hz /action

# 2. 查看延迟
ros2 topic echo /imu --field header.stamp
ros2 topic echo /joint_states --field header.stamp

# 3. 性能剖析
# 开启 profiling
# inference.yaml: enable_profiling: true
# 查看日志输出的推理时间统计
```

---

## 8. 故障排查

### 8.1 常见问题

#### 问题 1：话题收不到数据

**症状**：
```bash
ros2 topic echo /imu
# 无输出
```

**排查步骤**：
```bash
# 1. 检查节点是否运行
ros2 node list

# 2. 检查话题列表
ros2 topic list

# 3. 检查话题发布者和订阅者
ros2 topic info /imu

# 4. 检查话题频率
ros2 topic hz /imu

# 5. 检查配置
# 确认 use_ros_topics 设置正确
cat inference/config/inference.yaml | grep use_ros_topics
```

**可能原因**：
- 节点未启动或崩溃
- 话题名称配置错误
- QoS 不匹配

---

#### 问题 2：硬件资源冲突 ⚠️

**症状**：
```
[ERROR] Failed to open CAN interface can0
[ERROR] Failed to create IMU driver
```

**根本原因**：
**硬件资源（CAN 接口）只能被一个进程访问**！

**冲突场景**：

| 场景 | 结果 | 说明 |
|-----|------|------|
| `inference_node` (单进程) 运行中 | ✅ 正常 | CAN 被 inference_node 占用 |
| 再启动 `imu_node` | ❌ 失败 | CAN 已被占用 |
| `imu_node` + `motors_node` 运行中 | ✅ 正常 | CAN 被 bridge 节点占用 |
| 再启动 `inference_node` (单进程) | ❌ 失败 | CAN 已被占用 |

**正确使用方式**：

```bash
# 模式 1：单进程模式
# ✅ 正确
ros2 launch inference single_process.launch.py
# 配置：use_ros_topics: false

# ❌ 错误：同时运行 bridge 节点
ros2 launch imu imu.launch.py &  # 占用 can0
ros2 launch inference single_process.launch.py  # 尝试再次打开 can0，失败！
```

```bash
# 模式 2：多进程模式
# ✅ 正确
ros2 launch inference multi_process.launch.py
# 配置：use_ros_topics: true
# 会自动启动 imu_node + motors_node + inference_node

# ❌ 错误：inference_node 配置错误
ros2 launch imu imu.launch.py &
ros2 launch motors motors.launch.py &
ros2 run inference inference_node --ros-args -p use_ros_topics:=false
# inference_node 会尝试直接访问硬件，但硬件已被 bridge 占用！
```

**解决方法**：

```bash
# 方法 1：停止所有节点，重新启动
pkill -9 inference_node
pkill -9 imu_node
pkill -9 motors_node

# 然后选择一种模式启动
ros2 launch inference single_process.launch.py  # 单进程
# 或
ros2 launch inference multi_process.launch.py   # 多进程

# 方法 2：检查运行的节点
ros2 node list

# 如果看到 imu_node 或 motors_node，则必须使用多进程模式
ros2 run inference inference_node --ros-args -p use_ros_topics:=true

# 如果只有 inference_node，可以使用单进程模式
```

**检查命令**：
```bash
# 检查 CAN 接口状态
ip link show can0

# 检查 CAN 接口是否有流量
candump can0

# 查看哪个进程在使用 CAN
lsof | grep can0
```

---

#### 问题 3：inference_node 启动成功但没有数据

**症状**：
```
[INFO] inference_node started
[WARN] No IMU data received
[WARN] No joint state data received
```

**原因**：
- `use_ros_topics: true`，但 bridge 节点没有运行

**排查**：
```bash
# 1. 检查 bridge 节点是否运行
ros2 node list | grep -E 'imu_node|motors_node'

# 2. 检查话题是否有数据
ros2 topic hz /imu
ros2 topic hz /joint_states

# 3. 检查话题连接
ros2 topic info /imu
```

**解决**：
```bash
# 启动缺失的节点
ros2 launch imu imu.launch.py &
ros2 launch motors motors.launch.py &

# 或直接使用多进程模式的 launch 文件
ros2 launch inference multi_process.launch.py
```

---

#### 问题 4：推理延迟过高

**症状**：
```
[WARN] Inference time: 15.2 ms (should be < 5 ms)
```

**排查**：
```yaml
# 1. 检查 execution_provider
execution_provider: "tensorrt"  # 确保使用 TensorRT

# 2. 检查线程数
intra_threads: 1

# 3. 检查 CPU 频率
sudo jetson_clocks  # Jetson 设备
```

**进一步诊断**：
```bash
# 查看推理性能统计
# 确保配置中 enable_profiling: true
# 日志会显示详细的时间分布

# 查看系统资源
htop  # 查看 CPU 使用率
nvidia-smi  # 查看 GPU 使用率（如果使用 TensorRT）

# 查看进程优先级
ps -eLo pid,tid,class,rtprio,ni,pri,psr,comm | grep inference
```

---

#### 问题 5：电机不响应控制命令

**症状**：
- 多进程模式下，发布 `/joint_command` 但电机不动

**排查**：
```bash
# 1. 检查 motors_node 是否运行
ros2 node list | grep motors_node

# 2. 检查 motors_node 是否订阅了命令
ros2 topic info /joint_command

# 3. 监听命令是否发布
ros2 topic echo /joint_command

# 4. 检查电机节点日志
ros2 node info /motors_node
```

**可能原因**：
- `motors_node` 未启动
- 话题名称配置不匹配
- 电机硬件故障或连接问题

---

#### 问题 6：数据频率不符合预期

**症状**：
```bash
ros2 topic hz /imu
# average rate: 500.123  # 应该是 1000 Hz
```

**排查**：
```bash
# 1. 检查节点配置
ros2 param get /imu_node publish_rate

# 2. 检查系统负载
top  # CPU 是否被占满

# 3. 检查实时优先级
ps -eLo pid,tid,class,rtprio,comm | grep imu_node

# 4. 检查 DDS QoS 设置
ros2 topic info /imu -v
```

---

### 8.2 调试工具和命令

#### 查看节点信息

```bash
# 列出所有节点
ros2 node list

# 查看节点详细信息
ros2 node info /inference_node

# 查看节点参数
ros2 param list /inference_node
ros2 param get /inference_node use_ros_topics
```

#### 话题监控

```bash
# 列出所有话题
ros2 topic list

# 查看话题类型
ros2 topic type /imu

# 查看话题详细信息
ros2 topic info /imu -v

# 实时查看话题数据
ros2 topic echo /imu

# 查看发布频率
ros2 topic hz /imu
ros2 topic hz /joint_states
ros2 topic hz /action

# 查看话题带宽
ros2 topic bw /imu
```

#### 实时绘图

```bash
# 绘制 IMU 角速度
rqt_plot /imu/angular_velocity/x:y:z

# 绘制关节位置
rqt_plot /joint_states/position[0]:position[1]:position[2]

# 使用 PlotJuggler（推荐）
ros2 run plotjuggler plotjuggler
```

#### 数据录制与回放

```bash
# 录制所有传感器和控制数据
ros2 bag record /imu /joint_states /action /joint_command

# 录制指定话题
ros2 bag record -o my_data /imu /joint_states

# 查看 bag 信息
ros2 bag info my_data.db3

# 回放数据
ros2 bag play my_data.db3

# 以指定倍速回放
ros2 bag play my_data.db3 -r 0.5  # 0.5x 慢放
ros2 bag play my_data.db3 -r 2.0  # 2x 快放

# 只回放指定话题
ros2 bag play my_data.db3 --topics /imu /joint_states
```

#### 性能分析

```bash
# 查看话题延迟
ros2 topic delay /imu

# 查看进程资源占用
top -p $(pgrep -f inference_node)

# 查看线程信息
ps -eLo pid,tid,class,rtprio,ni,pri,psr,comm | grep inference

# 查看 DDS 性能统计（FastDDS）
export FASTRTPS_DEFAULT_PROFILES_FILE=rt_fastdds_profile.xml
ros2 run rttest rttest  # 需要安装 rttest 包
```

---

### 8.3 硬件资源检查

#### CAN 接口检查

```bash
# 查看 CAN 接口状态
ip link show can0
ip link show can1
ip link show can2
ip link show can3

# 配置 CAN 接口（如果未配置）
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

# 监听 CAN 数据
candump can0

# 发送测试帧
cansend can0 123#DEADBEEF

# 查看 CAN 统计
ip -s -d link show can0
```

#### 串口检查（如果使用串口 IMU）

```bash
# 查看串口设备
ls -l /dev/ttyUSB*
ls -l /dev/ttyACM*

# 查看串口权限
groups  # 确保用户在 dialout 组

# 添加用户到 dialout 组
sudo usermod -a -G dialout $USER

# 测试串口通信
sudo minicom -D /dev/ttyUSB0 -b 921600
```

---

### 8.4 日志和诊断

#### ROS2 日志级别

```bash
# 设置日志级别为 DEBUG
ros2 run inference inference_node --ros-args --log-level DEBUG

# 只显示错误和警告
ros2 run inference inference_node --ros-args --log-level WARN

# 保存日志到文件
ros2 run inference inference_node --ros-args --log-level DEBUG > inference.log 2>&1
```

#### 性能剖析日志

确保配置中启用了性能分析：

```yaml
# inference.yaml
enable_profiling: true
profiling_print_interval: 1000  # 每 1000 次推理打印一次
```

输出示例：
```
[INFO] Profiling Stats (1000 samples):
  inference_run:  mean=2.05ms, std=0.15ms, min=1.85ms, max=3.20ms
```

---

## 9. 开发和调试最佳实践

### 9.1 开发工作流

#### 算法开发阶段

```
1. 使用 Simulator 模式（全模拟）
   └─> 快速迭代，无需硬件

2. 录制真实数据
   └─> ros2 bag record /imu /joint_states

3. 回放测试
   └─> ros2 bag play + Simulator 模式

4. 真实硬件测试
   └─> 多进程模式（易于调试）

5. 性能优化
   └─> 单进程模式（最终部署）
```

#### 调试技巧

```bash
# 1. 分步启动（多进程模式）
# Terminal 1: IMU
ros2 launch imu imu.launch.py

# Terminal 2: Motors
ros2 launch motors motors.launch.py

# Terminal 3: 监控话题
ros2 topic echo /imu
ros2 topic echo /joint_states

# Terminal 4: Inference（确认数据正常后再启动）
ros2 run inference inference_node --ros-args -p use_ros_topics:=true
```

```bash
# 2. 使用日志级别
ros2 run inference inference_node --ros-args \
    --log-level inference_node:=DEBUG \
    --log-level rcl:=INFO

# 3. 保存日志
ros2 launch inference multi_process.launch.py 2>&1 | tee system.log
```

---

### 9.2 性能基准

#### 实测性能数据（Jetson Orin Nano）

| 指标 | 单进程模式 | 多进程模式 |
|-----|-----------|-----------|
| **推理延迟** | ~2.0 ms | ~2.0 ms |
| **IMU 读取** | 阻塞 50μs | 异步（不阻塞） |
| **端到端延迟** | ~2.05 ms | ~3-4 ms |
| **CPU 利用** | 单核高负载 | 多核并行 |
| **内存占用** | ~200 MB | ~500 MB |
| **数据频率** | 200 Hz | 200 Hz |

**结论**：
- ✅ 单进程模式端到端延迟最低（适合部署）
- ✅ 多进程模式 CPU 利用更均衡（适合开发）
- ✅ 推理本身性能相同（瓶颈在神经网络）

---

### 9.3 注意事项清单

#### ⚠️ 硬件资源互斥

- [ ] **单进程模式**：不能同时运行 `imu_node` 或 `motors_node`
- [ ] **多进程模式**：必须运行 `imu_node` + `motors_node`
- [ ] **切换模式前**：确保停止所有相关节点

#### ✅ 配置检查

- [ ] `use_ros_topics` 与启动模式匹配
- [ ] 话题名称配置正确
- [ ] 电机控制模式设置合理（推荐 MIT）
- [ ] TensorRT 已启用（`execution_provider: "tensorrt"`）

#### 🔧 系统配置

- [ ] CAN 接口已配置并 UP
- [ ] 用户在 `dialout` 组（串口访问）
- [ ] 实时优先级权限（`/etc/security/limits.conf`）
- [ ] CPU 频率锁定（`jetson_clocks`）

---

## 10. 总结

### 10.1 模式选择决策树

```
开始
  │
  ├─ 需要仿真？ ──YES──> Simulator 模式
  │        │
  │       NO
  │        │
  ├─ 需要调试？ ──YES──> 多进程模式
  │        │
  │       NO
  │        │
  └─ 追求性能？ ──YES──> 单进程模式
```

### 10.2 架构特点总结

| 特性 | 单进程 | 多进程 | Simulator |
|-----|--------|--------|----------|
| **核心差异** | 直接调用 | ROS 通信 | ROS 通信 + 模拟 |
| **硬件需求** | 必须全部 | 必须全部 | 可选（0-100%） |
| **最佳场景** | 部署 | 开发/测试 | 开发/仿真 |
| **一句话** | 性能最优 | 易于调试 | 开发安全 |

### 10.3 关键设计理念

1. **统一话题命名**：两种模式使用相同话题名称
2. **配置驱动**：通过配置文件切换模式和参数
3. **模块化设计**：各模块独立，易于扩展
4. **性能优先**：单进程模式为生产部署优化
5. **开发友好**：多进程和 Simulator 模式为开发优化

### 10.4 快速命令参考

| 任务 | 命令 |
|-----|------|
| 启动单进程 | `ros2 launch inference single_process.launch.py` |
| 启动多进程 | `ros2 launch inference multi_process.launch.py` |
| 启动 Simulator | `ros2 launch inference simulator.launch.py` |
| 查看话题 | `ros2 topic list` |
| 监控 IMU | `ros2 topic echo /imu` |
| 监控关节 | `ros2 topic echo /joint_states` |
| 录制数据 | `ros2 bag record /imu /joint_states /action` |
| 回放数据 | `ros2 bag play <bag_file>` |
| 查看频率 | `ros2 topic hz /imu` |
| 检查节点 | `ros2 node list` |

---

## 11. 下一步开发

### 11.1 推荐的扩展功能

1. **模拟节点完善**：
   - 实现 `mock_imu_node`（支持IMU模拟）
   - 实现 `mock_motor_node`（动力学仿真）
   - 添加物理引擎集成（Gazebo/Isaac Sim）

2. **可视化工具**：
   - RViz 插件：实时显示机器人状态
   - Web 界面：监控和控制面板
   - 性能仪表板：实时性能监控

3. **数据管理**：
   - 自动数据标注工具
   - 数据集管理系统
   - 回放增强功能（速度控制、断点）

4. **性能优化**：
   - ROS2 零拷贝优化
   - DDS 配置调优
   - 实时调度优化

### 11.2 已知限制

1. **硬件资源互斥**：
   - 单进程和多进程模式不能同时运行
   - 需要用户手动确保模式切换

2. **仿真精度**：
   - 当前 Simulator 模式需要用户实现模拟节点
   - 模拟与真实硬件可能有差异

3. **数据同步**：
   - 多进程模式下传感器数据异步更新
   - 可能存在小幅时间差（~1ms）

### 11.3 贡献指南

欢迎贡献代码和文档！请遵循以下原则：

1. **代码风格**：遵循 ROS2 C++ 风格指南
2. **文档更新**：修改功能时同步更新本文档
3. **测试验证**：提供测试用例和性能数据
4. **向后兼容**：保持与现有系统兼容

---

## 📚 相关文档

- `README.md` - 项目总体说明
- `README_CN.md` - 中文说明
- `DOCUMENTATION.md` - 文档索引
- `imu/README.md` - IMU 节点说明
- `motors/README.md` - 电机节点说明

## 🔗 外部资源

- [ROS2 官方文档](https://docs.ros.org/en/humble/)
- [ROS2 QoS 设置](https://docs.ros.org/en/humble/Concepts/About-Quality-of-Service-Settings.html)
- [ROS2 零拷贝通信](https://docs.ros.org/en/humble/Tutorials/Advanced/Intra-Process-Communication.html)
- [ONNX Runtime 文档](https://onnxruntime.ai/docs/)
- [TensorRT 文档](https://docs.nvidia.com/deeplearning/tensorrt/)

---

**版本**: 1.0  
**最后更新**: 2026-01-27  
**维护者**: Roboto Team

**更新历史**：
- 2026-01-27: 整合所有架构文档，统一命名体系
