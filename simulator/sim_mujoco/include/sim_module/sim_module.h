#pragma once
#include <chrono>
#include <cstdio>
#include <cstring>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <mutex>
#include <thread>
#include <vector>

#include "sim_module/simulate.h"
#include "sim_module/glfw_adapter.h"
#include "sim_module/array_safety.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

extern "C" {
#include <sys/errno.h>
#include <unistd.h>
}

using array_t = Eigen::Array<double, Eigen::Dynamic, 1>;
using namespace std::chrono;
namespace mj = ::mujoco;
namespace mju = ::mujoco::sample_util;

namespace sim_mujoco::sim_module {

/**
 * @brief SimModule - MuJoCo 仿真模块
 * 
 * 职责：
 * - 管理 MuJoCo 仿真环境（模型加载、物理仿真）
 * - 通过 ROS2 节点进行通信（订阅关节命令，发布 IMU 和关节状态）
 * - 管理渲染线程和仿真循环
 * 
 * 设计原则：
 * - SimModule 不继承 Node，使用组合模式
 * - 职责分离：SimModule 专注于仿真，ROS2 通信由外部 Node 提供
 * - 易于测试：可以独立测试 SimModule，不需要 ROS2 环境
 * 
 * 使用方式：
 *   1. 创建 ROS2 节点：auto node = std::make_shared<rclcpp::Node>("sim_mujoco_node");
 *   2. 创建 SimModule：auto sim = std::make_unique<SimModule>(node.get());
 *   3. 初始化：sim->Initialize(config_file_path);
 *   4. 启动：sim->Start();
 *   5. 运行：rclcpp::spin(node);
 *   6. 清理：sim->Shutdown();
 */
class SimModule {
 public:
  /**
   * @brief 构造函数
   * 职责：接收 ROS2 节点引用，用于后续的 ROS2 通信
   * 
   * @param node ROS2 节点指针（由 main 函数创建）
   */
  explicit SimModule(rclcpp::Node* node);
  
  /**
   * @brief 析构函数
   * 自动调用 Shutdown() 清理资源
   */
  ~SimModule();

  /**
   * @brief 初始化模块
   * 职责：
   *   - 读取 YAML 配置文件
   *   - 加载 MuJoCo 模型文件
   *   - 创建 ROS2 发布器和订阅器
   *   - 初始化 PID 控制器参数
   * 
   * @param config_file 配置文件路径（YAML 格式）
   * @return true 成功，false 失败
   */
  bool Initialize(const std::string& config_file);
  
  /**
   * @brief 启动仿真循环
   * 职责：
   *   - 启动渲染线程
   *   - 加载 MuJoCo 模型到渲染线程
   *   - 初始化仿真数据
   * 
   * @return true 成功，false 失败
   */
  bool Start();
  
  /**
   * @brief 关闭模块
   * 职责：
   *   - 停止渲染线程
   *   - 清理 MuJoCo 资源（模型、数据）
   *   - 清理 ROS2 资源
   */
  void Shutdown();

 private:
  void CmdCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void ReadSensorData(sensor_msgs::msg::Imu& imu_data, sensor_msgs::msg::JointState& joint_state);
  void WriteMotorCmd(const sensor_msgs::msg::JointState& cmd);
  /** 根据当前 q/dq 与已有 target_* 计算 PD 力矩并写入 d_->ctrl（供 WriteMotorCmd 与多步时复用） */
  void ComputeCtrlFromState();

 private:
  // ROS2 节点引用（由外部创建和管理）
  rclcpp::Node* node_;
  
  // ROS2 发布器和订阅器
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_data_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  
  std::vector<std::string> joint_names_;
  std::thread render_thread_;
  std::atomic<bool> is_render_thread_running_ = false;

  // IMU 传感器索引（通过名称查找，避免硬编码索引）
  int imu_quat_id_ = -1;        // 四元数传感器索引起始位置
  int imu_gyro_id_ = -1;        // 角速度传感器索引起始位置
  int imu_accel_id_ = -1;       // 线性加速度传感器索引起始位置
  int imu_site_id_ = -1;        // IMU site ID（用于获取旋转矩阵）

  // pid
  array_t target_q_;
  array_t target_dq_;
  array_t target_tq_;
  array_t kp_;
  array_t kd_;
  array_t motor_torque_;
  /** 关节力矩上限 (Nm)，与 sim2sim tau_limit 一致，写入 ctrl 前裁剪 */
  array_t tau_limit_;

  // 默认 PID 参数（当 JointState 消息中没有 stiffness/damping 时使用，或 motors.yaml 未提供时）
  double default_kp_ = 20.0;
  double default_kd_ = 1.0;

  double dt_ = 0.001;

  // model and data
  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;
  mjtNum* ctrl_noise_ = nullptr;
  std::shared_ptr<mj::Simulate> sim_;
  std::string filename_;
  mjvCamera cam_;
  mjvOption opt_;
  mjvPerturb pert_;

  time_point<high_resolution_clock> start_time_;
};

}  // namespace sim_mujoco::sim_module
