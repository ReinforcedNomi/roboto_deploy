# 替换 sim_mujoco 中的机器人模型

本文档说明如何将 sim_mujoco 中的机器人模型替换为你自己的模型。

## 配置修改无需重新编译

**使用 symlink-install 构建后，修改配置文件无需重新编译**：

```bash
# 使用 symlink-install 构建（与 inference 一致）
colcon build --packages-select sim_mujoco --symlink-install
source install/setup.bash
```

之后修改 `simulator/sim_mujoco/cfg/sim_x1.yaml` 后，只需**重启 sim_mujoco 节点**（或重新 launch），无需重新编译。

**原理**：symlink-install 会在 install 目录创建指向源码的符号链接，节点读取的配置文件实际就是源码文件，修改源码后重启节点即可生效。

---

## 需要修改的文件和配置

### 1. 准备 MuJoCo 模型文件

**模型文件格式**：
- 支持 MuJoCo XML 格式（`.xml`）
- 也可以使用 MuJoCo 二进制格式（`.mjb`，但推荐使用 XML 便于调试）

**模型文件位置**：
- 将你的模型文件放在 `simulator/sim_mujoco/model/mjcf/` 目录下
- 或者放在子目录中，例如 `simulator/sim_mujoco/model/mjcf/your_robot/your_robot.xml`

**模型文件要求**：

1. **关节配置**：
   - 模型必须包含可驱动的关节（actuator）
   - 关节名称需要与 `inference_node` 发送的关节名称匹配
   - 关节名称格式：`inference_node` 发送的格式为 `"joint_1"`, `"joint_2"`, ... `"joint_N"`
   - 如果你的 MuJoCo 模型使用不同的命名，需要修改代码中的映射逻辑

2. **IMU 传感器**：
   - 模型必须包含 IMU 传感器（imu sensor）
   - IMU 数据读取顺序：
     - `sensordata[0-3]`: 四元数 (w, x, y, z)
     - `sensordata[4-6]`: 角速度 (x, y, z)
     - `sensordata[13-15]`: 线性加速度 (x, y, z)
   - 如果传感器顺序不同，需要修改 `ReadSensorData()` 函数

3. **本体（Base）**：
   - 模型应该有一个自由关节（free joint）作为本体
   - 代码中假设前 7 个位置（qpos[0-6]）和 6 个速度（qvel[0-5]）是本体的
   - 关节状态从 `qpos+7` 和 `qvel+6` 开始读取

### 2. 更新配置文件

**文件**: `simulator/sim_mujoco/cfg/sim_x1.yaml`

修改模型文件路径：

```yaml
model_file: mjcf/your_robot/your_robot.xml  # 修改为你的模型文件路径
render_frequecy: 50      # 数据发布频率

sub_reset_sim_topic: /reset_sim
sub_joint_cmd_topic: /joint_command
pub_imu_data_topic: /imu
pub_joint_state_topic: /joint_states
```

**路径说明**：
- 相对路径：相对于 `share/sim_mujoco/` 目录
- 例如：`mjcf/your_robot/your_robot.xml` 对应 `install/sim_mujoco/share/sim_mujoco/mjcf/your_robot/your_robot.xml`

### 3. 检查关节名称匹配

**问题**：`inference_node` 发送的关节名称格式为 `"joint_1"`, `"joint_2"`, ... `"joint_N"`

**当前代码逻辑**：
- `WriteMotorCmd()` 函数通过关节名称匹配来映射命令（第239-248行）
- 如果 MuJoCo 模型中的关节名称与 `inference_node` 发送的名称匹配，命令会被正确应用
- 如果不匹配，该关节会使用默认值（0.0）

**解决方案**：

**方案 A：修改 MuJoCo 模型中的关节名称**（最简单）
- 在 MuJoCo XML 文件中，将关节名称改为 `joint_1`, `joint_2`, ... `joint_N`
- 确保关节顺序与 `inference_node` 的 `joint_num` 配置一致
- 例如：
  ```xml
  <joint name="joint_1" ... />
  <joint name="joint_2" ... />
  ...
  <joint name="joint_23" ... />
  ```

**方案 B：修改 inference_node 的关节名称生成逻辑**
- 修改 `inference/src/inference_node.cpp` 第226行
- 将 `"joint_" + std::to_string(i + 1)` 改为你的模型使用的关节名称
- 需要确保顺序与 MuJoCo 模型中的关节顺序一致

**方案 C：添加关节名称映射配置**（最灵活，但需要修改代码）
- 在 `sim_x1.yaml` 中添加关节名称映射：
  ```yaml
  joint_name_mapping:
    joint_1: "your_model_joint_1"
    joint_2: "your_model_joint_2"
    ...
  ```
- 修改 `sim_module.cc` 读取映射配置并应用

### 4. 验证模型加载

重新编译并运行：

```bash
cd /home/jetson/roboto_deploy
colcon build --packages-select sim_mujoco
source install/setup.bash
ros2 launch inference simulator.launch.py
```

检查日志输出：
- 应该看到：`SimModule started successfully with N joints`（N 是你的关节数量）
- 如果关节数量不匹配，检查模型文件是否正确加载

### 5. 调整 PID 参数（可选）

**默认 PID 参数**：
- 位置：`sim_module.h` 中的 `default_kp_ = 20.0`
- 速度：`sim_module.h` 中的 `default_kd_ = 1.0`

**修改方式**：
- 如果模型需要不同的 PID 参数，可以：
  1. 修改 `sim_module.h` 中的默认值
  2. 或者在配置文件中添加 PID 参数配置（需要修改代码支持）

### 6. 检查 IMU 传感器（如果模型不同）

**当前代码假设**：
- IMU 传感器数据在 `sensordata[0-15]` 中
- 顺序：四元数(0-3), 角速度(4-6), ..., 线性加速度(13-15)

**如果不同**：
- 修改 `sim_module.cc` 中的 `ReadSensorData()` 函数
- 根据你的模型调整传感器数据索引

## 完整替换步骤总结

1. **准备模型文件**
   ```bash
   # 将你的模型文件复制到模型目录
   cp your_robot.xml simulator/sim_mujoco/model/mjcf/
   ```

2. **更新配置文件**
   ```bash
   # 编辑 sim_x1.yaml
   nano simulator/sim_mujoco/cfg/sim_x1.yaml
   # 修改 model_file 路径
   ```

3. **检查关节名称**
   - 确保 MuJoCo 模型中的关节名称与 `inference_node` 发送的匹配
   - 或者修改代码添加映射

4. **重新编译**
   ```bash
   colcon build --packages-select sim_mujoco
   source install/setup.bash
   ```

5. **测试运行**
   ```bash
   ros2 launch inference simulator.launch.py
   ./start_simulator.sh
   ```

6. **验证数据流**
   ```bash
   ./monitor_data_loop.sh
   ```

## 常见问题

### Q: 关节数量不匹配怎么办？
A: 检查模型文件是否正确加载，确保模型中的关节数量与 `inference_node` 配置的 `joint_num` 一致。

### Q: 关节名称不匹配怎么办？
A: 有两种方案：
1. 修改 MuJoCo 模型中的关节名称（推荐）
2. 修改代码添加名称映射（见方案 B）

### Q: IMU 数据不正确怎么办？
A: 检查 MuJoCo 模型中的 IMU 传感器配置，确保传感器数据顺序与代码中的读取顺序一致。

### Q: 机器人姿态不正确怎么办？
A: 检查模型的初始姿态设置，可能需要调整模型的初始位置和方向。

## 代码修改位置参考

如果需要修改代码，主要文件：

1. **`sim_module.cc`**：
   - `ReadSensorData()`: 读取 IMU 和关节状态（第210-237行）
   - `WriteMotorCmd()`: 写入关节命令（第239-280行）
   - `Start()`: 加载模型和提取关节名称（第100-160行）

2. **`sim_module.h`**：
   - `default_kp_`, `default_kd_`: 默认 PID 参数（第131-132行）
   - `joint_names_`: 关节名称列表（第117行）

3. **`sim_x1.yaml`**：
   - `model_file`: 模型文件路径（第1行）
