# Launch 文件架构与启动方式梳理

## 📋 当前 Launch 文件与节点对应关系

### 1. **simulator.launch.py** - 仿真模式
**用途**: 启动 MuJoCo 仿真环境和推理节点

**启动的节点**:
- `sim_mujoco_node` (sim_mujoco包)
  - 发布: `/imu`, `/joint_states`
  - 订阅: `/joint_command`
- `inference_node` (inference包)
  - 模式: `use_ros_topics=True`, `simulator_mode=True`
  - 订阅: `/imu`, `/joint_states`, `/cmd_vel`
  - 发布: `/joint_command`, `/action`, `/joint_states`(可选)

**特点**:
- ✅ 完整的仿真环境
- ❌ 没有键盘控制（`/cmd_vel` 默认为 `[0,0,0]`）
- ❌ 没有 `twist_mux` 集成

---

### 2. **teleop.launch.py** - 遥控控制
**用途**: 启动键盘控制和指令仲裁

**启动的节点**:
- `twist_mux` (twist_mux包)
  - 订阅: `/cmd_vel_keyboard`, `/cmd_vel_joy`, `/cmd_vel_auto`
  - 发布: `/cmd_vel` (已配置)
- `teleop_twist_keyboard` (teleop_twist_keyboard包)
  - 发布: `/cmd_vel_keyboard`

**特点**:
- ✅ 提供键盘控制
- ✅ 多源指令仲裁
- ❌ 需要配合其他 launch 文件使用（不能单独运行）

---

### 3. **single_process.launch.py** - 单进程模式
**用途**: 所有功能在一个进程中，直接访问硬件

**启动的节点**:
- `inference_node` (inference包)
  - 模式: `use_ros_topics=False` (直接硬件访问)
  - 直接访问: IMU硬件, 电机硬件
  - 发布: `/imu`, `/joint_states`, `/action`(可选)

**特点**:
- ✅ 性能最优，延迟最低
- ✅ 适合生产部署
- ❌ 没有键盘控制集成

---

### 4. **multi_process.launch.py** - 多进程模式
**用途**: 通过 ROS 话题通信的多个独立进程

**启动的节点**:
- `imu_node` (imu包)
  - 发布: `/imu`
- `motors_node` (motors包)
  - 发布: `/joint_states`
  - 订阅: `/joint_command`
- `inference_node` (inference包)
  - 模式: `use_ros_topics=True`
  - 订阅: `/imu`, `/joint_states`, `/cmd_vel`
  - 发布: `/joint_command`, `/action`

**特点**:
- ✅ 完全解耦，易于调试
- ✅ 适合开发和集成测试
- ❌ 没有键盘控制集成

---

### 5. **inference.launch.py** - 推理节点（旧版）
**用途**: 仅启动推理节点（类似 single_process，但配置方式不同）

**启动的节点**:
- `inference_node` (inference包)
  - 模式: 根据配置文件决定（默认可能是直接硬件访问）

**特点**:
- ⚠️ 功能与 `single_process.launch.py` 重复
- ❌ 配置方式不统一

---

### 6. **motors/launch/motors.launch.py** - 电机节点
**用途**: 单独启动电机节点

**启动的节点**:
- `motors_node` (motors包)

---

### 7. **imu/launch/imu.launch.py** - IMU节点
**用途**: 单独启动 IMU 节点

**启动的节点**:
- `imu_node` (imu包)

---

## 🔄 数据流关系图

### 仿真模式（simulator.launch.py）
```
sim_mujoco_node          inference_node
    │                         │
    ├─ /imu ────────────────►│
    ├─ /joint_states ────────►│
    │                         ├─ /joint_command ──►│
    │                         │                    │
    │                         ├─ /action            │
    │                         └─ /cmd_vel ◄───────┘ (默认为 [0,0,0])
```

### 多进程模式（multi_process.launch.py）
```
imu_node    motors_node    inference_node
    │            │              │
    ├─ /imu ────┼──────────────►│
    │            ├─ /joint_states ──►│
    │            │                    │
    │            │◄── /joint_command ─┤
    │            │                    │
    │            │                    ├─ /action
    │            │                    └─ /cmd_vel ◄── (默认为 [0,0,0])
```

### 遥控控制（teleop.launch.py）
```
teleop_keyboard    twist_mux
    │                 │
    ├─ /cmd_vel_keyboard ──►│
    │                      ├─ /cmd_vel ──► (供 inference_node 使用)
    │                      │
    └─ (其他输入源...)     │
```

---

## ⚠️ 当前问题

1. **启动方式分散**: 
   - `simulator.launch.py` 和 `multi_process.launch.py` 都没有集成键盘控制
   - 需要同时启动 `teleop.launch.py` 才能使用键盘控制

2. **功能重复**:
   - `inference.launch.py` 和 `single_process.launch.py` 功能重复

3. **配置不一致**:
   - 不同 launch 文件加载配置的方式不统一

4. **缺少组合启动**:
   - 没有一键启动"仿真+键盘控制"的组合

---

## ✅ 建议的启动方式重构

### 方案1: 增强现有 Launch 文件（推荐）

#### 1.1 增强 `simulator.launch.py`
集成 `twist_mux` 和键盘控制，使其成为完整的仿真启动文件：

```python
# simulator.launch.py (增强版)
- sim_mujoco_node
- inference_node
- twist_mux (可选，通过参数控制)
- teleop_keyboard (可选，通过参数控制)
```

#### 1.2 增强 `multi_process.launch.py`
同样集成遥控控制：

```python
# multi_process.launch.py (增强版)
- imu_node
- motors_node
- inference_node
- twist_mux (可选)
- teleop_keyboard (可选)
```

#### 1.3 保留 `teleop.launch.py`
作为独立的遥控控制启动文件，用于配合其他 launch 文件使用。

#### 1.4 删除或标记 `inference.launch.py`
功能与 `single_process.launch.py` 重复，建议删除或标记为废弃。

---

### 方案2: 创建组合 Launch 文件

创建新的组合 launch 文件：

- `simulator_full.launch.py`: 仿真 + 键盘控制
- `hardware_full.launch.py`: 硬件 + 键盘控制（单进程或多进程）

---

## 🎯 推荐的最终架构

### 核心 Launch 文件（必需）

1. **simulator.launch.py** - 仿真模式（增强版）
   - sim_mujoco_node
   - inference_node
   - twist_mux (可选)
   - teleop_keyboard (可选)

2. **single_process.launch.py** - 单进程硬件模式
   - inference_node (直接硬件访问)

3. **multi_process.launch.py** - 多进程硬件模式（增强版）
   - imu_node
   - motors_node
   - inference_node
   - twist_mux (可选)
   - teleop_keyboard (可选)

### 辅助 Launch 文件（可选）

4. **teleop.launch.py** - 独立遥控控制（已重构）
   - 使用 `teleop_component.py` 组件，避免代码重复
   - twist_mux
   - teleop_keyboard
   - **用途**：独立启动 teleop（配合其他已运行的节点）或单独测试 teleop 功能
   - **注意**：现在主要的 launch 文件都支持 `enable_teleop` 参数，通常不需要单独启动此文件

5. **inference.launch.py** - 单独启动 inference_node（ROS 模式）
   - inference_node（强制使用 ROS 话题接口）
   - **用途**：配合其他已运行的节点（imu_node, motors_node）使用
   - **注意**：需要确保 imu_node 和 motors_node 已启动并发布相应话题

6. **motors/launch/motors.launch.py** - 单独启动电机节点
7. **imu/launch/imu.launch.py** - 单独启动 IMU 节点

---

## 📝 使用建议（已更新）

### 仿真开发
```bash
# 方式1: 完整启动（推荐）- 包含键盘控制
ros2 launch inference simulator.launch.py enable_teleop:=true

# 方式2: 仅仿真，无键盘控制
ros2 launch inference simulator.launch.py enable_teleop:=false
# 或
ros2 launch inference simulator.launch.py

# 方式3: 分步启动（先仿真，再在另一终端单独起 teleop）
ros2 launch inference simulator.launch.py enable_teleop:=false
ros2 launch inference teleop.launch.py  # 桌面/VNC 下默认 xterm 键盘；或 use_teleop_xterm:=false 占用本终端
```

### 硬件测试（多进程）
```bash
# 包含键盘控制
ros2 launch inference multi_process.launch.py enable_teleop:=true

# 无键盘控制
ros2 launch inference multi_process.launch.py enable_teleop:=false
```

### 硬件部署（单进程）
```bash
# 单进程模式（直接硬件访问，性能最优）
ros2 launch inference single_process.launch.py

# 如果需要键盘控制，推荐使用 enable_teleop 参数（更简单）
ros2 launch inference single_process.launch.py enable_teleop:=true

# 或者分步启动（如果需要独立控制 teleop 生命周期）
ros2 launch inference single_process.launch.py enable_teleop:=false
ros2 launch inference teleop.launch.py  # 另一个终端（现在使用 teleop_component.py）
```

### 分步启动（多进程模式）
```bash
# 方式1: 使用 multi_process.launch.py（推荐）
ros2 launch inference multi_process.launch.py enable_teleop:=true

# 方式2: 分步启动（如果需要独立控制各节点生命周期）
# 终端1: 启动 IMU 节点
ros2 launch hipnuc_imu imu_spec_msg.launch.py

# 终端2: 启动电机节点
ros2 launch motors motors_spec_msg.launch.py

# 终端3: 启动推理节点（ROS 模式）
ros2 launch inference inference.launch.py

# 终端4（可选）: 启动遥控控制
ros2 launch inference teleop.launch.py
```

---

## ✅ 已完成的修改

1. ✅ **创建可复用组件**: `teleop_component.py` - 统一的 teleop 节点配置
2. ✅ **simulator.launch.py**: 使用 `get_teleop_nodes()` 组件（通过 `enable_teleop` 参数控制）
3. ✅ **multi_process.launch.py**: 使用 `get_teleop_nodes()` 组件（通过 `enable_teleop` 参数控制）
4. ✅ **single_process.launch.py**: 使用 `get_teleop_nodes()` 组件（通过 `enable_teleop` 参数控制）
5. ✅ **添加 Launch 参数**: `enable_teleop` 用于控制是否启动遥控控制
6. ✅ **twist_mux.yaml**: 已修改输出话题为 `/cmd_vel`，直接供 `inference_node` 使用
7. ✅ **teleop.launch.py**: 已重构为使用 `teleop_component.py`，避免代码重复，保持独立启动能力

### 可复用组件优势

**`teleop_component.py`** 提供了统一的 teleop 节点配置：
- ✅ **代码复用**: 所有 launch 文件共享同一套 teleop 配置
- ✅ **易于扩展**: 添加新的控制源（如远程控制）只需修改一个文件
- ✅ **统一维护**: 修改 teleop 配置时，所有 launch 文件自动更新
- ✅ **灵活使用**: 支持条件启动（通过参数）或总是启动

---

## 🎯 新的启动架构总结

### 核心 Launch 文件

| Launch 文件 | 节点 | 遥控控制 | 使用场景 |
|------------|------|---------|---------|
| **simulator.launch.py** | sim_mujoco_node<br>inference_node<br>twist_mux (可选)<br>teleop_keyboard (可选) | ✅ 可选 | 仿真开发 |
| **multi_process.launch.py** | imu_node<br>motors_node<br>inference_node<br>twist_mux (可选)<br>teleop_keyboard (可选) | ✅ 可选 | 硬件测试 |
| **single_process.launch.py** | inference_node<br>twist_mux (可选)<br>teleop_keyboard (可选) | ✅ 可选 | 硬件部署 |
| **teleop.launch.py** | twist_mux<br>teleop_keyboard | ✅ | 独立遥控控制 |

### 数据流（启用遥控控制时）

```
teleop_keyboard → /cmd_vel_keyboard ┐
                                    ├→ twist_mux → /cmd_vel → inference_node
(其他输入源...)                    ┘
```

### Simulator 模式下键盘/Teleop 无反应时排查

**完整链路（需全部联通）：**

1. **键盘 → /cmd_vel_keyboard**  
   - 与 `simulator.launch.py` / `multi_process` / `single_process` 集成且 `enable_teleop:=true` 时，`teleop_twist_keyboard` **始终在 xterm** 中运行，在 **该 xterm** 内按键（i/j/k/l 等）。  
   - 单独 `teleop.launch.py`：默认 `use_teleop_xterm:=true`（xterm）；`use_teleop_xterm:=false` 时在运行 launch 的**同一终端**按键。  
   - 修改 `teleop_component.py` 里的 `speed`/`turn` 后需**重启 launch** 才会生效。

2. **/cmd_vel_keyboard → twist_mux → /cmd_vel**  
   - twist_mux 将键盘输入（优先级 100）转发到 `/cmd_vel`。  
   - 键盘 0.5s 无输入则该源超时，twist_mux 可能输出零或其它源。

3. **/cmd_vel → inference_node**  
   - inference_node 订阅 `/cmd_vel`，仅在 **非手柄模式** 下写入观测。  
   - 默认应为 `/cmd_vel` 模式；若曾按 **Y** 切到手柄，再按 **Y** 切回 `/cmd_vel`。  
   - 启动日志中应有：`Default control mode: /cmd_vel`。  
   - 按键后若链路正常，inference 会周期性打印：`Teleop cmd_vel received: linear.x=...`（约每 5 秒一次）。

4. **观测 → 策略 → /joint_command → sim_mujoco**  
   - cmd_vel 进入 `obs_`（在 `!is_beyondmimic_` 时），策略输出动作经 `apply_action()` 发布到 `/joint_command`，sim_mujoco 订阅并步进仿真。

**快速验证：**

```bash
# 1. 确认 inference 为 cmd_vel 模式（看启动日志）
#    "Default control mode: /cmd_vel"

# 2. 看 /cmd_vel 是否有数据（在 xterm 里按键时）
ros2 topic echo /cmd_vel

# 3. 若 2 有数据但机器人仍不动，看 inference 是否打印 "Teleop cmd_vel received"
#    有则说明订阅链路正常，问题可能在策略或 sim；无则检查 QoS/节点命名空间
```

### 优势

1. **一键启动**: 通过 `enable_teleop:=true` 参数即可启用键盘控制
2. **灵活配置**: 可以选择是否启用遥控控制
3. **统一接口**: `twist_mux` 输出到 `/cmd_vel`，与 `inference_node` 直接对接
4. **向后兼容**: 默认不启用遥控控制，保持原有行为
