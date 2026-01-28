# ROBOT ROS2 Deploy

[![ROS2](https://img.shields.io/badge/ROS2-Humble-silver)](https://docs.ros.org/en/humble/index.html)
![C++](https://img.shields.io/badge/C++-17-blue)
[![Linux platform](https://img.shields.io/badge/platform-linux--x86_64-orange.svg)](https://releases.ubuntu.com/22.04/)
[![Linux platform](https://img.shields.io/badge/platform-linux--aarch64-orange.svg)](https://releases.ubuntu.com/22.04/)

[English](README.md) | [中文](README_CN.md)

## 概述

本仓库提供了基于 ROS2 的机器人部署框架，采用模块化架构设计，支持多种运行模式，便于开发、测试和部署。

**主要特性:**

- **易于上手** - 提供完整的源代码和详细文档，便于学习和二次开发
- **模块化设计** - 不同功能由独立包实现（imu、motors、inference、sim_mujoco），支持灵活组合和自定义扩展
- **多种运行模式** - 支持单进程模式（高性能部署）、多进程模式（易于调试）、Simulator 模式（安全仿真测试）
- **仿真支持** - 集成 MuJoCo 物理仿真器，支持无硬件环境下的算法开发和测试
- **长期支持** - 本仓库将随着训练仓库代码的更新而持续维护和更新

## 📋 快速导航

- [环境配置](#环境配置) - 系统依赖和环境准备
- [硬件链接](#硬件链接) - CAN 接口和 IMU 配置
- [编译说明](#编译说明) - ⭐ **完整编译指南**
  - [项目结构和依赖关系](#项目结构和依赖关系)
  - [统一编译（推荐）](#方法-1统一编译推荐)
  - [分步编译](#方法-2分步编译)
- [系统架构和运行模式](#系统架构和运行模式)
- [详细架构文档](ARCHITECTURE.md) - 完整的架构说明

## 环境配置

部署代码在Jetson Orin Nano上运行，系统为ubuntu22.04，内核版本为5.15，我们在Jetson Orin Nano上进行部署的环境配置。

首先安装ROS2 humble，参考[ROS官方](https://docs.ros.org/en/humble/Installation.html)进行安装。

部署还依赖ccache fmt spdlog eigen3等库，以及构建工具（ninja-build、build-essential），在上位机中执行指令进行安装：

```bash
sudo apt update && sudo apt install -y \
    build-essential \
    ninja-build \
    ccache \
    libfmt-dev \
    libspdlog-dev \
    libeigen3-dev \
    libglfw3-dev \
    libdart-external-lodepng-dev
```

安装Jetson Orin Nano对应版本的[Jetson Linux](https://developer.nvidia.com/embedded/jetson-linux-r3643) 和 [JetPack](https://developer.nvidia.com/embedded/jetpack-sdk-62)

如需安装其他软件包，可从 https://pypi.jetson-ai-lab.io/jp6/cu126 下载并安装

```bash
git clone https://github.com/Roboparty/atom01_deploy.git
cd atom01_deploy
sudo apt install ./*.deb
```

**注意**：Jetson Linux提供的系统为可抢占内核（PREEMPT），不是实时内核（PREEMPT_RT）。可抢占内核在多数机器人场景已具备足够的响应性。如需打实时补丁，请参考内核官方 RT Patch 页面：https://www.kernel.org/pub/linux/kernel/projects/rt/

安装完成后，可以通过以下方法检查内核类型：

```bash
# 方法1：检查内核版本信息（仅作参考）
uname -a
# 可抢占内核通常显示 PREEMPT 标识（如：5.15.148-tegra #1 SMP PREEMPT ...）
# 实时内核通常显示 PREEMPT_RT 标识

# 方法2：检查实时内核标志文件（更可靠）
cat /sys/kernel/realtime
# 如果文件存在且内容为 1，则为实时内核（PREEMPT_RT）

# 方法3：检查内核配置
zcat /proc/config.gz | grep CONFIG_PREEMPT
# 可抢占内核：CONFIG_PREEMPT=y
# 实时内核：CONFIG_PREEMPT_RT=y
```

接下来为用户授予实时优先级设置权限：

```bash
sudo nano /etc/security/limits.conf
```

在文件末尾添加以下两行，将 jetson 替换为你的实际用户名：

```bash
# Allow user 'jetson' to set real-time priorities
jetson   -   rtprio   98
jetson   -   memlock  unlimited
```


保存退出后重启Jetson Orin Nano使设置生效。

重启后，可以通过以下方法检查配置是否生效：

```bash
# 方法1：检查实时优先级限制
ulimit -r
# 如果配置生效，应该显示 98（或你设置的值）

# 方法2：检查内存锁定限制
ulimit -l
# 如果配置生效，应该显示 unlimited 或 -1

# 方法3：查看当前进程的所有限制（最全面）
cat /proc/self/limits
# 查看 Max realtime priority 和 Max locked memory 的值
```

如果 `ulimit -r` 显示 98 且 `ulimit -l` 显示 unlimited（或 -1），则说明配置已生效。

## 硬件链接

电机驱动中can0对应左腿，can1对应右腿加腰，can2对应左手，can3对应右手，默认按照usb转can插入上位机顺序编号，先插入的是can0。建议将USB转CAN插在上位机的3.0接口上，如果使用USB扩展坞也请使用3.0接口的USB扩展坞并插在3.0接口上，IMU和手柄插在USB2.0接口即可。

编写udev规则用来将USB口与usb转can绑定，即可不需要再管设备插入上位机顺序，示例在99-auto-up-devs.rules中，需要修改的是KERNELS项，将其修改为该usb转can想要对应绑定的USB接口的KERNELS属性项。在上位机输入指令监视USB事件：

```bash
sudo udevadm monitor
```

在USB上插入设备时就会显示该USB接口的KERNELS属性项，如/devices/pci0000:00/0000:00:14.0/usb3/3-8，我们在匹配KERNELS属性项时使用3-8即可。如果想要绑定在该USB接口上的扩展坞上的USB口则会有3-8.x出现，此时使用3-8.x进行匹配扩展坞上的USB口。

编写完成后在上位机中执行：

```bash
sudo cp 99-auto-up-devs.rules /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger
```

之后拔下所有can设备再插入指定USB接口即可生效。

该udev规则还包括IMU串口配置，也需要修改KERNELS项，方法不再赘述。如果规则正常生效，can应该全部自动配置完毕并使能，可以在上位机中输入ip a指令查看结果。

如果不配置udev规则，则需要按照上文顺序插入usb转can，并手动配置can和IMU串口：

```bash
sudo ip link set canX up type can bitrate 1000000
sudo ip link set canX txqueuelen 1000
# canX 为 can0 can1 can2 can3，需要为每个can都输入一遍上面两个指令

sudo chmod 666 /dev/ttyUSB0
```

## 编译说明

### 项目结构和依赖关系

本项目采用 ROS2 工作空间结构，包含三个独立的功能包：

```
roboto_deploy/
├── imu/              # IMU 传感器驱动包
├── motors/           # 电机驱动包
└── inference/        # 推理控制包（依赖 imu 和 motors）
```

**依赖关系**：

```
imu          ← 独立包，无项目内依赖
  ├─ rclcpp
  └─ sensor_msgs

motors       ← 独立包，无项目内依赖
  ├─ rclcpp
  ├─ sensor_msgs
  └─ std_srvs

inference    ← 依赖 imu 和 motors
  ├─ rclcpp
  ├─ std_msgs
  ├─ sensor_msgs
  ├─ geometry_msgs
  ├─ std_srvs
  ├─ imu          ← 项目内依赖
  └─ motors       ← 项目内依赖
```

**编译顺序要求**：
1. 先编译 `imu` 和 `motors`（可以并行）
2. 再编译 `inference`（必须在前两者之后）

---

### 编译前检查

**故障排除**：如果编译时遇到 `CMake was unable to find a build program corresponding to "Ninja"` 或 `CMAKE_C_COMPILER not set` 错误，请检查构建工具是否正确安装：

```bash
# 检查 ninja 是否安装
ninja --version

# 检查编译器是否安装
gcc --version
g++ --version

# 如果未安装，请运行依赖安装命令
sudo apt update && sudo apt install -y build-essential ninja-build ccache
```

---

### 方法 1：统一编译（推荐）

在项目根目录下一次性编译所有包：

```bash
cd /home/jetson/roboto_deploy

# 方式 A：编译所有包（自动按依赖顺序编译）
colcon build --symlink-install --cmake-args -G Ninja

# 方式 B：指定包编译（推荐，更清晰）
colcon build --packages-select imu motors inference --symlink-install --cmake-args -G Ninja

# 方式 C：并行编译（加快速度）
colcon build --packages-select imu motors inference --symlink-install --cmake-args -G Ninja --parallel-workers $(nproc)

# 加载环境变量
source install/setup.bash
```

**说明**：
- `--symlink-install`：使用符号链接安装，修改配置文件无需重新编译
- `--cmake-args -G Ninja`：使用 Ninja 构建系统（比 make 更快）
- `--packages-select`：指定要编译的包
- `--parallel-workers`：并行编译任务数

**验证编译成功**：

```bash
# 检查可执行文件
ls install/imu/lib/imu/
ls install/motors/lib/motors/
ls install/inference/lib/inference/

# 检查 launch 文件
ls install/imu/share/imu/launch/
ls install/motors/share/motors/launch/
ls install/inference/share/inference/launch/
```

---

### 方法 2：分步编译

如果需要单独编译某个包或调试编译问题，可以按以下顺序分步编译：

#### 步骤 1：编译 IMU 包

```bash
cd /home/jetson/roboto_deploy

# 仅编译 imu 包
colcon build --packages-select imu --symlink-install --cmake-args -G Ninja

# 加载环境变量
source install/setup.bash

# 验证
ros2 pkg list | grep imu
```

**测试 IMU 包**：

```bash
# 启动 IMU 节点（旧的 launch 文件名）
ros2 launch hipnuc_imu imu_spec_msg.launch.py

# 或使用新的 launch 文件名
ros2 launch imu imu.launch.py

# 在另一个终端查看数据
ros2 topic echo /imu
```

如果IMU串口权限正常，使用 plotjuggler 或 `ros2 topic echo` 可以看到 IMU 数据。

---

#### 步骤 2：编译 Motors 包

**重要**：首先修改参数文件 `motors/config/motors.yaml`，保证参数正确！

```bash
cd /home/jetson/roboto_deploy

# 仅编译 motors 包
colcon build --packages-select motors --symlink-install --cmake-args -G Ninja

# 加载环境变量
source install/setup.bash

# 验证
ros2 pkg list | grep motors
```

**测试 Motors 包**：

```bash
# 启动电机节点（旧的 launch 文件名）
ros2 launch motors motors_spec_msg.launch.py

# 或使用新的 launch 文件名
ros2 launch motors motors.launch.py
```

如果 CAN 配置正常，此时所有电机绿灯亮起。

**电机标零流程**（仅首次或零点丢失时执行）：

```bash
# 1. 将标定件插入，把电机摆至零点位置

# 2. 执行标零命令
ros2 service call /set_zeros motors/srv/SetZeros

# 观察电机绿灯一个个灭下，说明正在标零

# 3. 标零完成后，重新启动 motors 节点并验证位置
ros2 launch motors motors.launch.py

# 4. 打开 plotjuggler 订阅电机 state 话题
plotjuggler

# 5. 读取电机位置
ros2 service call /read_motors motors/srv/ReadMotors

# 6. 在 plotjuggler 中查看各电机位置，确认没有反向关节且都在零点附近

# 7. 执行电机归零
ros2 service call /reset_motors motors/srv/ResetMotors
```

**注意**：如果标零过请不要再执行，除非电机显著丢失零点！

---

#### 步骤 3：编译 Inference 包

**重要**：
1. `inference` 包依赖于 `motors` 和 `imu` 包，必须先完成前两步编译
2. 修改参数文件 `inference/config/inference.yaml`，保证参数正确
3. 将训练得到的 ONNX 模型放到 `inference/models/` 文件夹中

**第三方库准备**：

`inference` 包需要以下第三方库：
- **ONNX Runtime**：用于神经网络推理
- **CNPY**：用于加载 NumPy 格式的数据（已包含在 `thirdparty/` 中）

这些库位于 `inference/thirdparty/` 目录中：

```
inference/thirdparty/
├── onnxruntime-linux-aarch64-1.21.0/    # Jetson (ARM64)
├── onnxruntime-linux-x64-1.21.0/        # x86_64（开发用）
├── cnpy-linux-aarch64/                  # CNPY for ARM64
└── cnpy-linux-x64/                      # CNPY for x86_64
```

**ONNX Runtime 库文件准备**：

**推荐方式：从官方 GitHub Releases 下载（C/C++ 库，仅支持 CPU）**：

```bash
# 访问 https://github.com/microsoft/onnxruntime/releases
# 下载 onnxruntime-linux-aarch64-1.21.0.tgz（C/C++ 库版本）

# 解压并放置到 thirdparty 目录
cd inference/thirdparty
tar -xzf onnxruntime-linux-aarch64-1.21.0.tgz

# 验证库文件
ls -lh onnxruntime-linux-aarch64-1.21.0/lib/
# 应该包含：
# - libonnxruntime.so.1.21.0
# - libonnxruntime_providers_shared.so
# 注意：官方预编译版本不包含 GPU 提供者库：
#   - libonnxruntime_providers_cuda.so（CUDA 提供者）
#   - libonnxruntime_providers_tensorrt.so（TensorRT 提供者）
```

**重要说明**：

官方 GitHub Releases 的预编译包**仅支持 CPU 执行提供者**，不包含 CUDA 或 TensorRT 提供者。

**如果需要 GPU 加速（CUDA 或 TensorRT）**：

必须从源码编译 ONNX Runtime，启用相应的提供者。

**前置要求**：

1. **升级 CMake（必需）**：
   ONNX Runtime 需要 CMake 3.28 或更高版本。Ubuntu 22.04 默认仓库只有 CMake 3.22.1，无法满足要求。
   
   ```bash
   # 先检查当前版本
   cmake --version
   
   # Ubuntu 22.04 默认仓库只有 3.22.1，需要添加 Kitware 仓库获取最新版本
   sudo apt-get update
   sudo apt-get install ca-certificates gpg wget
   wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null | gpg --dearmor - | sudo tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null
   echo 'deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ jammy main' | sudo tee /etc/apt/sources.list.d/kitware.list >/dev/null
   sudo apt-get update
   sudo apt-get install cmake
   
   # 验证版本（应该显示 3.28 或更高版本）
   cmake --version
   ```
   
   **注意**：直接执行 `sudo apt-get install cmake` 只能安装 Ubuntu 默认仓库中的 3.22.1 版本，无法满足 ONNX Runtime 的要求。必须添加 Kitware 仓库才能安装 3.28+ 版本。

2. **安装依赖**：
   ```bash
   # 基础构建工具
   sudo apt-get install -y build-essential git python3 python3-pip
   
   # CUDA 和 TensorRT（如果使用 GPU）
   # CUDA Toolkit 通常随 JetPack 安装
   # TensorRT 通常位于 /usr/lib/aarch64-linux-gnu
   ```

**编译步骤**：

1. **克隆 ONNX Runtime 仓库**：
   ```bash
   # 确保完整克隆所有子模块
   git clone --recursive https://github.com/microsoft/onnxruntime.git
   cd onnxruntime
   
   # 如果克隆时子模块未正确初始化，运行：
   git submodule update --init --recursive
   ```

2. **编译支持 CUDA 的版本**：
   ```bash
   ./build.sh --config Release \
              --update --build --parallel $(nproc) \
              --build_shared_lib \
              --use_cuda \
              --cuda_home "$CUDA_HOME" \
              --cudnn_home "$CUDNN_HOME"
   ```

3. **编译支持 TensorRT 的版本（推荐用于 Jetson）**：
   ```bash
   ./build.sh --config Release \
              --update --build --parallel 2 \
              --build_shared_lib \
              --use_cuda \
              --cuda_home "$CUDA_HOME" \
              --cudnn_home "$CUDNN_HOME" \
              --use_tensorrt \
              --tensorrt_home "$TENSORRT_HOME"
   ```
   
   其中：
   - `CUDA_HOME` 通常是 `/usr/local/cuda`
   - `CUDNN_HOME` 通常是 `/usr/lib/aarch64-linux-gnu`
   - `TENSORRT_HOME` 通常是 `/usr/lib/aarch64-linux-gnu`
   ```bash
   export CUDA_HOME=/usr/local/cuda
   export CUDNN_HOME=/usr/lib/aarch64-linux-gnu
   export TENSORRT_HOME=/usr/lib/aarch64-linux-gnu
   export PATH=$CUDA_HOME/bin:$PATH
   export LD_LIBRARY_PATH=$CUDA_HOME/lib64:$TENSORRT_HOME:$LD_LIBRARY_PATH
   ```

4. **复制编译好的库文件**：

   **方法1：使用 install 自动打包（推荐）**：
   ```bash
   cd /home/jetson/onnxruntime
   THIRDPARTY_DIR=/home/jetson/roboto_deploy/inference/thirdparty/onnxruntime-linux-aarch64-1.21.0
   
   # 使用 DESTDIR 安装到临时目录，然后复制到 thirdparty
   cmake --build build/Linux/Release --target install -- DESTDIR=/tmp/onnxruntime_install
   
   # 复制库文件（install 会自动创建符号链接）
   cp -r /tmp/onnxruntime_install/usr/local/lib/*.so* $THIRDPARTY_DIR/lib/
   
   # 复制头文件（如果需要）
   cp -r /tmp/onnxruntime_install/usr/local/include/* $THIRDPARTY_DIR/include/
   
   # 清理临时目录
   rm -rf /tmp/onnxruntime_install
   
   # 验证文件
   ls -lh $THIRDPARTY_DIR/lib/libonnxruntime*.so* $THIRDPARTY_DIR/lib/libonnxruntime_providers*.so
   ```
   
   **方法2：手动复制（如果 install 不包含所有需要的文件）**：
   ```bash
   cd /home/jetson/onnxruntime
   THIRDPARTY_DIR=/home/jetson/roboto_deploy/inference/thirdparty/onnxruntime-linux-aarch64-1.21.0
   
   # 1. 复制主库文件
   cp build/Linux/Release/libonnxruntime.so.1.21.0 $THIRDPARTY_DIR/lib/
   
   # 2. 复制提供者库（必需）
   cp build/Linux/Release/libonnxruntime_providers_shared.so $THIRDPARTY_DIR/lib/
   
   # 3. 复制 CUDA 提供者库（如果使用 CUDA）
   cp build/Linux/Release/libonnxruntime_providers_cuda.so $THIRDPARTY_DIR/lib/
   
   # 4. 复制 TensorRT 提供者库（如果使用 TensorRT，推荐）
   cp build/Linux/Release/libonnxruntime_providers_tensorrt.so $THIRDPARTY_DIR/lib/
   
   # 5. 创建符号链接
   cd $THIRDPARTY_DIR/lib/
   ln -sf libonnxruntime.so.1.21.0 libonnxruntime.so.1
   ln -sf libonnxruntime.so.1 libonnxruntime.so
   
   # 6. 验证文件
   ls -lh libonnxruntime*.so* libonnxruntime_providers*.so
   ```
   
   **注意**：
   - 方法1（install）会自动组织文件结构并创建符号链接，更推荐
   - 如果 install 后缺少某些提供者库，可以结合方法2手动补充
   - 头文件（include/）通常使用官方预编译包中的即可，无需从源码复制

**故障排除**：

如果编译时遇到依赖下载失败（如 `eigen-populate` 下载错误）：

1. **清理并重新配置**：
   ```bash
   # 清理之前的构建
   rm -rf build/
   
   # 确保子模块完整
   git submodule update --init --recursive
   
   # 重新运行编译命令
   ```

2. **网络问题**：
   - 如果在中国大陆，可能需要配置代理或使用镜像
   - 检查网络连接是否正常
   - 可以尝试多次运行编译命令（CMake 会重试失败的下载）

3. **内存不足（OOM）**：
   如果编译时出现 `Killed` 或 `Error 137`，说明内存不足：
   ```bash
   # 检查内存使用情况
   free -h
   
   # 方案1：进一步减少并行编译任务数（推荐）
   # 将 --parallel $(nproc) 改为 --parallel 1 或 --parallel 2
   ./build.sh --config Release \
              --update --build --parallel 1 \
              --build_shared_lib \
              --use_cuda \
              --cuda_home "$CUDA_HOME" \
              --cudnn_home "$CUDNN_HOME" \
              --use_tensorrt \
              --tensorrt_home "$TENSORRT_HOME"
   
   # 方案2：增加 swap 空间（如果方案1仍不够）
   # 检查当前 swap
   swapon --show
   
   # 创建额外的 swap 文件（例如 4GB）
   sudo fallocate -l 4G /swapfile2
   sudo chmod 600 /swapfile2
   sudo mkswap /swapfile2
   sudo swapon /swapfile2
   
   # 永久启用（可选）
   echo '/swapfile2 none swap sw 0 0' | sudo tee -a /etc/fstab
   ```

4. **检查磁盘空间**：
   ```bash
   df -h
   # 确保有足够的磁盘空间（编译需要数 GB）
   ```

5. **检查 Git 配置**：
   ```bash
   # 确保 Git 可以正常访问 GitHub
   git ls-remote https://github.com/microsoft/onnxruntime.git
   ```

**参考文档**：
- CUDA: https://onnxruntime.ai/docs/build/eps.html#cuda
- TensorRT: https://onnxruntime.ai/docs/build/eps.html#tensorrt

**其他方式（仅 Python 版本，不适用于 C++ 项目）**：

以下方式只能得到 Python wheel 包，不包含 C/C++ 库文件，**不适用于本项目**：

1. **Jetson Zoo**：提供的是 Python wheel 包
2. **PyPI Jetson AI Lab**：提供的是 Python wheel 包

**注意**：
- **本项目需要 C/C++ 库文件**，必须使用官方 GitHub Releases 的 `.tgz` 压缩包
- 确保下载的是 `onnxruntime-linux-aarch64-*.tgz`（C/C++ 库），而不是 `.whl`（Python 包）
- 确保库文件目录结构正确：`onnxruntime-linux-aarch64-1.21.0/lib/` 和 `onnxruntime-linux-aarch64-1.21.0/include/`
- **官方预编译版本仅支持 CPU 执行提供者**，不包含 CUDA 或 TensorRT 提供者
- 如果需要 GPU 加速（CUDA 或 TensorRT），必须从源码编译 ONNX Runtime

**ONNX Runtime 库符号链接检查**：

如果编译时遇到 `file format not recognized; treating as linker script` 错误，说明 ONNX Runtime 库的符号链接有问题。需要确保 `libonnxruntime.so` 和 `libonnxruntime.so.1` 是符号链接而不是文本文件：

```bash
cd inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/lib
# 检查文件类型
file libonnxruntime.so libonnxruntime.so.1

# 如果显示 "ASCII text"，需要修复符号链接：
rm -f libonnxruntime.so libonnxruntime.so.1
ln -sf libonnxruntime.so.1.21.0 libonnxruntime.so.1
ln -sf libonnxruntime.so.1 libonnxruntime.so

# 验证符号链接
ls -lh libonnxruntime.so*
# 应该显示：
# libonnxruntime.so -> libonnxruntime.so.1
# libonnxruntime.so.1 -> libonnxruntime.so.1.21.0
# libonnxruntime.so.1.21.0 (ELF 二进制文件)
```

对于 x86_64 平台，同样需要检查 `onnxruntime-linux-x64-1.21.0/lib/` 目录。

---

**编译 Inference 包**：

确保已完成前置步骤：
- [x] 已编译 `imu` 和 `motors` 包
- [x] ONNX Runtime 库文件已准备好
- [x] 修改 `inference/config/inference.yaml` 参数文件
- [x] 将训练得到的 ONNX 模型放到 `inference/models/` 文件夹中

```bash
cd /home/jetson/roboto_deploy

# 编译 inference 包
colcon build --packages-select inference --symlink-install --cmake-args -G Ninja

# 加载环境变量
source install/setup.bash

# 验证
ros2 pkg list | grep inference
```

**常见编译错误**：

1. **找不到 motors 或 imu 包**：
   ```
   Could not find a package configuration file provided by "motors"
   ```
   **解决**：先编译 `imu` 和 `motors` 包

2. **ONNX Runtime 库符号链接错误**：
   ```
   file format not recognized; treating as linker script
   ```
   **解决**：按照上面的"ONNX Runtime 库符号链接检查"部分修复

3. **找不到 ONNX Runtime 头文件**：
   ```
   fatal error: onnxruntime_cxx_api.h: No such file or directory
   ```
   **解决**：确保 `inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/include/` 目录存在且包含头文件

---

### 执行提供者配置

`inference` 包支持三种执行提供者（Execution Provider）：

| 执行提供者 | 性能 | 硬件要求 | 推荐场景 |
|-----------|------|---------|---------|
| **CPU** | 基准 | 无 | 开发调试、兼容性测试 |
| **CUDA** | 中等 | NVIDIA GPU + CUDA | GPU 加速 |
| **TensorRT** | 最高 | NVIDIA GPU + TensorRT | Jetson 设备部署（推荐） |

在 `inference/config/inference.yaml` 中配置：

```yaml
inference_node:
    ros__parameters:
        # 执行提供者: "cpu", "cuda", 或 "tensorrt"
        execution_provider: "tensorrt"  # 对于 Jetson，推荐使用 "tensorrt"
        
        # GPU 设备 ID（仅用于 CUDA/TensorRT）
        gpu_device_id: 0
        
        # TensorRT 特定设置（仅当 execution_provider 为 "tensorrt" 时使用）
        trt_max_workspace_size: 2147483648  # 2GB，单位：字节
        trt_fp16_enable: true  # 启用 FP16 精度（推荐用于 Jetson）
```

**性能建议**：
- **Jetson Orin Nano**：推荐使用 `execution_provider: "tensorrt"` 和 `trt_fp16_enable: true`
- **首次运行**：TensorRT 会优化模型，需要一些时间（约 1-5 分钟），后续运行会加载缓存
- **自动回退**：如果 TensorRT 不可用，会自动回退到 CPU

---

### 测试 Inference 包

**前提条件**：
- IMU 节点已启动并正常发布数据
- Motors 节点已启动且电机已归零

**启动 Inference 节点**：

```bash
# 确保已加载环境变量
source /home/jetson/roboto_deploy/install/setup.bash

# 启动推理节点
ros2 launch inference inference.launch.py
```

**验证运行**：

```bash
# 查看节点状态
ros2 node list | grep inference

# 查看发布的话题
ros2 topic list | grep -E '/imu|/joint_states|/action'

# 查看推理输出
ros2 topic echo /action

# 查看推理频率
ros2 topic hz /action
```

**性能监控**：

```bash
# 查看 CPU 和 GPU 使用情况
htop

# 查看 GPU 使用情况（Jetson）
tegrastats

# 或使用 nvidia-smi（如果可用）
watch -n 1 nvidia-smi
```

---

### 常见问题排查

#### 问题 1：推理速度慢

**症状**：推理频率低于预期（应该是 200Hz）

**排查**：

```bash
# 1. 检查执行提供者配置
grep execution_provider inference/config/inference.yaml

# 2. 查看日志，确认实际使用的执行提供者
ros2 launch inference inference.launch.py
# 查找日志中的 "Using execution provider: ..."

# 3. 检查 GPU 是否正常工作
nvidia-smi  # 或 tegrastats
```

**解决**：
- 确保使用 TensorRT：`execution_provider: "tensorrt"`
- 首次运行会较慢（模型优化），等待完成后性能会提升
- 检查 GPU 驱动和 TensorRT 是否正确安装

#### 问题 2：模型加载失败

**症状**：
```
[ERROR] Failed to load model: models/policy.onnx
```

**解决**：

```bash
# 检查模型文件是否存在
ls -lh inference/models/

# 检查模型文件权限
chmod 644 inference/models/*.onnx

# 验证模型文件完整性
file inference/models/policy.onnx
# 应该显示：ONNX model file
```

#### 问题 3：依赖包未找到

**症状**：
```
ImportError: libonnxruntime.so.1.21.0: cannot open shared object file
```

**解决**：

```bash
# 1. 检查库文件是否存在
ls -lh inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/lib/

# 2. 检查符号链接
ls -lh inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/lib/libonnxruntime.so*

# 3. 如果需要，手动设置库路径
export LD_LIBRARY_PATH=/home/jetson/roboto_deploy/inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/lib:$LD_LIBRARY_PATH
```

---

## 系统架构和运行模式

本系统支持三种运行模式，详细说明请参考 [ARCHITECTURE.md](ARCHITECTURE.md)：

1. **单进程模式**（Single Process）：所有功能在一个进程中，性能最优
2. **多进程模式**（Multi Process）：多个独立进程通过 ROS 话题通信，易于调试
3. **Simulator 模式**：支持真实硬件和模拟节点的灵活组合

**快速启动**：

```bash
# 单进程模式（推荐用于部署）
ros2 launch inference single_process.launch.py

# 多进程模式（推荐用于开发）
ros2 launch inference multi_process.launch.py

# Simulator 模式（仿真测试）
ros2 launch inference simulator.launch.py
```

详细的架构说明、模式对比和使用指南，请查阅 `ARCHITECTURE.md` 文档。

---

### Joy（手柄控制）

### Joy

连接上logitech手柄后，启动：

```bash
ros2 run joy joy_node
```

即可使用手柄，右摇杆控制前后左右，LT RT控制左转右转。
