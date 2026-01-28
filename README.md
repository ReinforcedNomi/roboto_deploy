# ROBOT ROS2 Deploy

[![ROS2](https://img.shields.io/badge/ROS2-Humble-silver)](https://docs.ros.org/en/humble/index.html)
![C++](https://img.shields.io/badge/C++-17-blue)
[![Linux platform](https://img.shields.io/badge/platform-linux--x86_64-orange.svg)](https://releases.ubuntu.com/22.04/)
[![Linux platform](https://img.shields.io/badge/platform-linux--aarch64-orange.svg)](https://releases.ubuntu.com/22.04/)

[English](README.md) | [中文](README_CN.md)

## Overview

This repository provides a ROS2-based robot deployment framework with a modular architecture design, supporting multiple operation modes for development, testing, and deployment.

**Key Features:**

- **Easy to Use** - Provides complete source code and detailed documentation for learning and customization
- **Modular Design** - Different functions are implemented by independent packages (imu, motors, inference, sim_mujoco), supporting flexible combination and custom extensions
- **Multiple Operation Modes** - Supports single-process mode (high-performance deployment), multi-process mode (easy debugging), and Simulator mode (safe simulation testing)
- **Simulation Support** - Integrated MuJoCo physics simulator for algorithm development and testing without hardware
- **Long-term Support** - This repository will be continuously maintained and updated along with the training repository code

## 📋 Quick Navigation

- [Environment Setup](#environment-setup) - System dependencies and environment preparation
- [Hardware Connection](#hardware-connection) - CAN interface and IMU configuration
- [Software Usage](#software-usage) - Package compilation and usage
- [System Architecture and Operation Modes](#system-architecture-and-operation-modes)
- [Detailed Architecture Documentation](ARCHITECTURE.md) - Complete architecture documentation

## Environment Setup

The deployment code runs on Orange Pi 5 Plus with Ubuntu 22.04 system and kernel version 5.10. We perform the environment configuration for deployment on Orange Pi 5 Plus.

First install ROS2 humble, refer to [ROS official](https://docs.ros.org/en/humble/Installation.html) for installation.

The deployment also depends on libraries such as ccache fmt spdlog eigen3. Execute the following command on the host computer for installation:

```bash
sudo apt update && sudo apt install -y ccache libfmt-dev libspdlog-dev libeigen3-dev
```

Then install the 5.10 real-time kernel for Orange Pi 5 Plus:

```bash
git clone https://github.com/Roboparty/atom01_deploy.git
cd atom01_deploy
sudo apt install ./*.deb
```

Next, grant the user permission to set real-time priorities:

```bash
sudo nano /etc/security/limits.conf
```

Add the following two lines at the end of the file, replacing orangepi with your actual username:

```bash
# Allow user 'orangepi' to set real-time priorities
orangepi   -   rtprio   98
orangepi   -   memlock  unlimited
```

Save, exit, and then reboot the Orange Pi for the settings to take effect.

## Hardware Connection

In the motor driver, can0 corresponds to the left leg, can1 corresponds to the right leg and waist, can2 corresponds to the left hand, and can3 corresponds to the right hand. By default, they are numbered according to the order of USB-to-CAN insertion into the host computer, with the first inserted being can0. It is recommended to plug the USB-to-CAN into the 3.0 interface of the host computer. If using a USB hub, please also use a 3.0 interface USB hub and plug it into the 3.0 interface. IMU and gamepad can be plugged into USB2.0 interfaces.

Write udev rules to bind USB ports with USB-to-CAN devices, so you don't need to care about the order of device insertion into the host computer. An example is in 99-auto-up-devs.rules. What needs to be modified is the KERNELS item, changing it to the KERNELS attribute item of the USB interface that the USB-to-CAN device wants to bind to. Input the following command on the host computer to monitor USB events:

```bash
sudo udevadm monitor
```

When inserting a device into the USB port, the KERNELS attribute item of that USB interface will be displayed, such as /devices/pci0000:00/0000:00:14.0/usb3/3-8. When matching the KERNELS attribute item, we can use 3-8. If you want to bind to a USB port on a hub connected to that USB interface, 3-8-x will appear, then use 3-8-x to match the USB port on the hub.

After writing, execute the following on the host computer:

```bash
sudo cp 99-auto-up-devs.rules /etc/udev/rules.d/
sudo udevadm control --reload
sudo udevadm trigger
```

After that, unplug all CAN devices and plug them into the specified USB interfaces to take effect.

The udev rules also include IMU serial port configuration, which also needs to modify the KERNELS item. The method is not repeated here. If the rules take effect normally, all CAN should be automatically configured and enabled. You can input the `ip a` command on the host computer to check the results.

If you don't configure udev rules, you need to insert USB-to-CAN devices in the order mentioned above and manually configure CAN and IMU serial ports:

```bash
sudo ip link set canX up type can bitrate 1000000
sudo ip link set canX txqueuelen 1000
# canX is can0 can1 can2 can3, you need to input the above two commands for each CAN

sudo chmod 666 /dev/ttyUSB0
```

## Software Usage

### IMU

Compile:

```bash
cd imu
colcon build --symlink-install --cmake-args -G Ninja
```

Launch:

```bash
source install/setup.bash
ros2 launch hipnuc_imu imu_spec_msg.launch.py
```

If IMU serial port permissions are normal, you can see IMU data using plotjunggler or ros2 topic echo.

### MOTORS

First modify the parameter file to ensure parameters are correct!!!

Compile:

```bash
cd motors
colcon build --symlink-install --cmake-args -G Ninja
```

Launch:

```bash
source install/setup.bash
ros2 launch motors motors_spec_msg.launch.py
```

If CAN configuration is normal, all motors' green lights should turn on at this time. If motor zero points haven't been configured yet, insert the calibration tool and position the motor to zero point, then input:

```bash
# If already zeroed, please don't execute this command again unless the motor significantly loses zero point!!!
ros2 service call /set_zeros motors/srv/SetZeros
```

Observe that the motor green lights turn off one by one, indicating zeroing is in progress.

After zeroing is complete, restart motors and open plotjunggler, subscribe to motor state topics and input:

```bash
ros2 service call /read_motors motors/srv/ReadMotors
```

At this time, you can see the current position of each motor in plotjunggler. Ensure there are no reversed joints and all are near zero point, then input:

```bash
ros2 service call /reset_motors motors/srv/ResetMotors
```

To perform motor reset.

### INFERENCE

First modify the parameter file to ensure parameters are correct!!! Put the trained ONNX model into the models folder.

**Third-party Libraries**:

The `inference` package requires ONNX Runtime and CNPY libraries. These libraries are located in the `inference/thirdparty/` directory.

**Download ONNX Runtime Library Files**:

**Recommended: Download from Official GitHub Releases (C/C++ libraries, CPU-only)**:

```bash
# Visit https://github.com/microsoft/onnxruntime/releases
# Download onnxruntime-linux-aarch64-1.21.0.tgz (C/C++ library version)

# Extract and place in thirdparty directory
cd inference/thirdparty
tar -xzf onnxruntime-linux-aarch64-1.21.0.tgz

# Verify library files
ls -lh onnxruntime-linux-aarch64-1.21.0/lib/
# Should include:
# - libonnxruntime.so.1.21.0
# - libonnxruntime_providers_shared.so
# Note: Official pre-built versions do not include GPU provider libraries:
#   - libonnxruntime_providers_cuda.so (CUDA provider)
#   - libonnxruntime_providers_tensorrt.so (TensorRT provider)
```

**Important Note**:

Official GitHub Releases pre-built packages **only support CPU execution provider**, and do not include CUDA or TensorRT providers.

**If GPU Acceleration (CUDA or TensorRT) is Needed**:

Must build ONNX Runtime from source with the corresponding provider enabled.

**Prerequisites**:

1. **Upgrade CMake (Required)**:
   ONNX Runtime requires CMake 3.28 or higher. Ubuntu 22.04 default repository only provides CMake 3.22.1, which is insufficient.
   
   ```bash
   # First check current version
   cmake --version
   
   # Ubuntu 22.04 default repository only has 3.22.1, need to add Kitware repository for latest version
   sudo apt-get update
   sudo apt-get install ca-certificates gpg wget
   wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null | gpg --dearmor - | sudo tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null
   echo 'deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ jammy main' | sudo tee /etc/apt/sources.list.d/kitware.list >/dev/null
   sudo apt-get update
   sudo apt-get install cmake
   
   # Verify version (should show 3.28 or higher)
   cmake --version
   ```
   
   **Note**: Running `sudo apt-get install cmake` directly will only install version 3.22.1 from Ubuntu's default repository, which does not meet ONNX Runtime's requirements. You must add the Kitware repository to install version 3.28+.

2. **Install Dependencies**:
   ```bash
   # Basic build tools
   sudo apt-get install -y build-essential git python3 python3-pip
   
   # CUDA and TensorRT (if using GPU)
   # CUDA Toolkit usually comes with JetPack
   # TensorRT usually located at /usr/lib/aarch64-linux-gnu
   ```

**Build Steps**:

1. **Clone ONNX Runtime repository**:
   ```bash
   # Ensure all submodules are cloned correctly
   git clone --recursive https://github.com/microsoft/onnxruntime.git
   cd onnxruntime
   
   # If submodules were not initialized correctly during clone, run:
   git submodule update --init --recursive
   ```

2. **Build with CUDA support**:
   ```bash
   ./build.sh --config Release \
              --update --build --parallel 2 \
              --build_shared_lib \
              --use_cuda \
              --cuda_home "$CUDA_HOME" \
              --cudnn_home "$CUDNN_HOME"
   ```

3. **Build with TensorRT support (Recommended for Jetson)**:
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
   
   Where:
   - `CUDA_HOME` is usually `/usr/local/cuda`
   - `CUDNN_HOME` is usually `/usr/lib/aarch64-linux-gnu`
   - `TENSORRT_HOME` is usually `/usr/lib/aarch64-linux-gnu`

4. **Copy built library files**:

   **Method 1: Use install for automatic packaging (recommended)**:
   ```bash
   cd /home/jetson/onnxruntime
   THIRDPARTY_DIR=/home/jetson/roboto_deploy/inference/thirdparty/onnxruntime-linux-aarch64-1.21.0
   
   # Use DESTDIR to install to a temporary directory, then copy to thirdparty
   cmake --build build/Linux/Release --target install -- DESTDIR=/tmp/onnxruntime_install
   
   # Copy library files (install automatically creates symbolic links)
   cp -r /tmp/onnxruntime_install/usr/local/lib/*.so* $THIRDPARTY_DIR/lib/
   
   # Copy header files (if needed)
   cp -r /tmp/onnxruntime_install/usr/local/include/* $THIRDPARTY_DIR/include/
   
   # Clean up temporary directory
   rm -rf /tmp/onnxruntime_install
   
   # Verify files
   ls -lh $THIRDPARTY_DIR/lib/libonnxruntime*.so* $THIRDPARTY_DIR/lib/libonnxruntime_providers*.so
   ```
   
   **Method 2: Manual copy (if install doesn't include all needed files)**:
   ```bash
   cd /home/jetson/onnxruntime
   THIRDPARTY_DIR=/home/jetson/roboto_deploy/inference/thirdparty/onnxruntime-linux-aarch64-1.21.0
   
   # 1. Copy main library file
   cp build/Linux/Release/libonnxruntime.so.1.21.0 $THIRDPARTY_DIR/lib/
   
   # 2. Copy providers shared library (required)
   cp build/Linux/Release/libonnxruntime_providers_shared.so $THIRDPARTY_DIR/lib/
   
   # 3. Copy CUDA provider library (if using CUDA)
   cp build/Linux/Release/libonnxruntime_providers_cuda.so $THIRDPARTY_DIR/lib/
   
   # 4. Copy TensorRT provider library (if using TensorRT, recommended)
   cp build/Linux/Release/libonnxruntime_providers_tensorrt.so $THIRDPARTY_DIR/lib/
   
   # 5. Create symbolic links
   cd $THIRDPARTY_DIR/lib/
   ln -sf libonnxruntime.so.1.21.0 libonnxruntime.so.1
   ln -sf libonnxruntime.so.1 libonnxruntime.so
   
   # 6. Verify files
   ls -lh libonnxruntime*.so* libonnxruntime_providers*.so
   ```
   
   **Note**:
   - Method 1 (install) automatically organizes file structure and creates symbolic links, recommended
   - If install is missing some provider libraries, you can manually supplement with Method 2
   - Header files (include/) can usually be used from official pre-built package

**Troubleshooting**:

If you encounter dependency download failures during build (e.g., `eigen-populate` download error):

1. **Clean and reconfigure**:
   ```bash
   # Clean previous build
   rm -rf build/
   
   # Ensure submodules are complete
   git submodule update --init --recursive
   
   # Re-run build command
   ```

2. **Network issues**:
   - If in mainland China, may need proxy or mirror configuration
   - Check network connectivity
   - Can try running build command multiple times (CMake will retry failed downloads)

3. **Out of Memory (OOM)**:
   If compilation fails with `Killed` or `Error 137`, it indicates insufficient memory:
   ```bash
   # Check memory usage
   free -h
   
   # Method 1: Further reduce parallel compilation jobs (recommended)
   # Change --parallel $(nproc) to --parallel 1 or --parallel 2
   ./build.sh --config Release \
              --update --build --parallel 1 \
              --build_shared_lib \
              --use_cuda \
              --cuda_home "$CUDA_HOME" \
              --cudnn_home "$CUDNN_HOME" \
              --use_tensorrt \
              --tensorrt_home "$TENSORRT_HOME"
   
   # Method 2: Increase swap space (if Method 1 is still insufficient)
   # Check current swap
   swapon --show
   
   # Create additional swap file (e.g., 4GB)
   sudo fallocate -l 4G /swapfile2
   sudo chmod 600 /swapfile2
   sudo mkswap /swapfile2
   sudo swapon /swapfile2
   
   # Enable permanently (optional)
   echo '/swapfile2 none swap sw 0 0' | sudo tee -a /etc/fstab
   ```

4. **Check disk space**:
   ```bash
   df -h
   # Ensure sufficient disk space (build requires several GB)
   ```

4. **Check Git configuration**:
   ```bash
   # Ensure Git can access GitHub normally
   git ls-remote https://github.com/microsoft/onnxruntime.git
   ```

**Reference Documentation**:
- CUDA: https://onnxruntime.ai/docs/build/eps.html#cuda
- TensorRT: https://onnxruntime.ai/docs/build/eps.html#tensorrt

**Other Methods (Python-only, not suitable for C++ projects)**:

The following methods only provide Python wheel packages, which do not include C/C++ library files and are **not suitable for this project**:

1. **Jetson Zoo**: Provides Python wheel packages only
2. **PyPI Jetson AI Lab**: Provides Python wheel packages only

**Note**:
- **This project requires C/C++ library files**, must use the `.tgz` archive from Official GitHub Releases
- Ensure you download `onnxruntime-linux-aarch64-*.tgz` (C/C++ libraries), not `.whl` (Python packages)
- Ensure correct directory structure: `onnxruntime-linux-aarch64-1.21.0/lib/` and `onnxruntime-linux-aarch64-1.21.0/include/`
- **Official pre-built versions only support CPU execution provider**, do not include CUDA or TensorRT providers
- If GPU acceleration (CUDA or TensorRT) is needed, must build ONNX Runtime from source

**ONNX Runtime Library Symbolic Links Check**:

If you encounter the error `file format not recognized; treating as linker script` during compilation, it means the ONNX Runtime library symbolic links are incorrect. Ensure that `libonnxruntime.so` and `libonnxruntime.so.1` are symbolic links, not text files:

```bash
cd inference/thirdparty/onnxruntime-linux-aarch64-1.21.0/lib
# Check file types
file libonnxruntime.so libonnxruntime.so.1

# If they show "ASCII text", fix the symbolic links:
rm -f libonnxruntime.so libonnxruntime.so.1
ln -sf libonnxruntime.so.1.21.0 libonnxruntime.so.1
ln -sf libonnxruntime.so.1 libonnxruntime.so

# Verify symbolic links
ls -lh libonnxruntime.so*
# Should show:
# libonnxruntime.so -> libonnxruntime.so.1
# libonnxruntime.so.1 -> libonnxruntime.so.1.21.0
# libonnxruntime.so.1.21.0 (ELF binary file)
```

For x86_64 platform, also check the `onnxruntime-linux-x64-1.21.0/lib/` directory.

**Execution Provider Configuration**:

The `inference` package supports three execution providers:
- **CPU**: Default option, works on all platforms
- **CUDA**: Uses NVIDIA GPU acceleration (requires CUDA-enabled ONNX Runtime)
- **TensorRT**: Uses TensorRT optimized inference (recommended for Jetson devices, best performance)

Configure in `config/inference.yaml`:

```yaml
inference_node:
    ros__parameters:
        # Execution provider: "cpu", "cuda", or "tensorrt"
        execution_provider: "cpu"  # For Jetson, recommended to use "tensorrt"
        
        # GPU device ID (only used for CUDA/TensorRT)
        gpu_device_id: 0
        
        # TensorRT specific settings (only used when execution_provider is "tensorrt")
        trt_max_workspace_size: 2147483648  # 2GB in bytes
        trt_fp16_enable: true  # Enable FP16 precision (recommended for Jetson)
```

**Performance Recommendations**:
- Jetson Orin Nano: Recommended to use `execution_provider: "tensorrt"` with `trt_fp16_enable: true` for best performance
- If TensorRT is unavailable, it will automatically fall back to CPU
- First-time TensorRT usage will optimize the model, which may take some time

Compile:

```bash
cd inference
colcon build --symlink-install --cmake-args -G Ninja
```

After ensuring IMU is started, motors are started and properly reset, launch:

```bash
source install/setup.bash
ros2 launch inference inference.launch.py
```

---

## System Architecture and Operation Modes

This system supports three operation modes. For detailed information, please refer to [ARCHITECTURE.md](ARCHITECTURE.md):

1. **Single Process Mode**: All functions run in one process for optimal performance
2. **Multi Process Mode**: Multiple independent processes communicate via ROS topics for easy debugging
3. **Simulator Mode**: Supports flexible combination of real hardware and simulated nodes

**Quick Start**:

```bash
# Single Process Mode (Recommended for deployment)
ros2 launch inference single_process.launch.py

# Multi Process Mode (Recommended for development)
ros2 launch inference multi_process.launch.py

# Simulator Mode (Simulation testing)
ros2 launch inference simulator.launch.py
```

For detailed architecture documentation, mode comparison, and usage guidelines, please refer to the `ARCHITECTURE.md` document.

---

### Joy

After connecting the Logitech gamepad, launch:

```bash
ros2 run joy joy_node
```

Then you can use the gamepad. Right joystick controls forward/backward/left/right, LT RT controls left/right turn.
