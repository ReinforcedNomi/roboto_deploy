
#include "sim_module/sim_module.h"
#include <yaml-cpp/yaml.h>

namespace sim_mujoco::sim_module {

SimModule::SimModule(rclcpp::Node* node)
    : node_(node) {
  if (!node_) {
    throw std::invalid_argument("SimModule: node pointer cannot be null");
  }
  start_time_ = high_resolution_clock::now();
  filename_.clear();  // 初始化为空，在 Initialize() 中设置
}

SimModule::~SimModule() {
  Shutdown();
}

bool SimModule::Initialize(const std::string& config_file) {
  try {
    // 设置配置文件路径
    filename_ = config_file;
    
    // 检查配置文件是否存在
    if (filename_.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "Config file path is empty");
      return false;
    }
    
    // 读取配置文件
    YAML::Node cfg_node = YAML::LoadFile(filename_);
    
    // 获取模型文件路径（相对于配置文件）
    std::string model_file = cfg_node["model_file"].as<std::string>();
    if (model_file[0] != '/') {
      // 相对路径，需要相对于配置文件所在目录
      // 配置文件路径格式: .../install/sim_mujoco/share/sim_mujoco/sim_x1.yaml
      // 模型文件路径格式: cfg/sim_module/model/mjcf/xyber_x1_flat.xml
      // 需要找到配置文件所在目录（share/sim_mujoco）
      std::string config_path = filename_;
      size_t share_pos = config_path.find("/share/");
      if (share_pos != std::string::npos) {
        // 找到 share 目录，构建完整路径
        std::string share_dir = config_path.substr(0, share_pos + 7);  // +7 for "/share/"
        size_t pkg_pos = config_path.find("/", share_pos + 7);
        if (pkg_pos != std::string::npos) {
          std::string pkg_name = config_path.substr(share_pos + 7, pkg_pos - share_pos - 7);
          // 模型文件路径相对于 share/sim_mujoco 目录
          model_file = share_dir + pkg_name + "/" + model_file;
        } else {
          // 配置文件直接在 share/sim_mujoco/ 目录下
          size_t last_slash = filename_.find_last_of("/");
          if (last_slash != std::string::npos) {
            model_file = filename_.substr(0, last_slash + 1) + model_file;
          }
        }
      } else {
        // 如果找不到 share 目录，尝试相对于配置文件目录
        size_t last_slash = filename_.find_last_of("/");
        if (last_slash != std::string::npos) {
          model_file = filename_.substr(0, last_slash + 1) + model_file;
        }
      }
    }
    filename_ = model_file;

    // 获取话题名称
    std::string joint_cmd_topic = cfg_node["sub_joint_cmd_topic"].as<std::string>();
    std::string imu_topic = cfg_node["pub_imu_data_topic"].as<std::string>();
    std::string joint_state_topic = cfg_node["pub_joint_state_topic"].as<std::string>();

    // 创建 QoS 配置（与 motors_node 保持一致）
    rclcpp::QoS sensor_qos(10);
    sensor_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
    sensor_qos.durability(rclcpp::DurabilityPolicy::Volatile);

    // 创建订阅器（使用 node_ 而不是 this）
    joint_cmd_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        joint_cmd_topic, sensor_qos,
        std::bind(&SimModule::CmdCallback, this, std::placeholders::_1));

    // 创建发布器（使用 node_ 而不是 this）
    imu_data_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(imu_topic, sensor_qos);
    joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(joint_state_topic, sensor_qos);

    RCLCPP_INFO(node_->get_logger(), "SimModule initialized");
    RCLCPP_INFO(node_->get_logger(), "  Model file: %s", filename_.c_str());
    RCLCPP_INFO(node_->get_logger(), "  Subscribing to: %s", joint_cmd_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "  Publishing IMU to: %s", imu_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "  Publishing joint states to: %s", joint_state_topic.c_str());

    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to initialize SimModule: %s", e.what());
    return false;
  }
}

bool SimModule::Start() {
  mjv_defaultCamera(&cam_);
  mjv_defaultOption(&opt_);
  mjv_defaultPerturb(&pert_);

  // Render thread
  render_thread_ = std::thread([this]() {
    sim_ = std::make_shared<mj::Simulate>(std::make_unique<mj::GlfwAdapter>(), &cam_, &opt_, &pert_, false);
    sim_->LoadMessage(filename_.data());
    const int kErrorLength = 1024;
    char loadError[kErrorLength] = "";
    m_ = mj_loadXML(filename_.data(), nullptr, loadError, kErrorLength);
    mju::strcpy_arr(sim_->load_error, loadError);
    if (m_) {
      const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
      d_ = mj_makeData(m_);
    }
    is_render_thread_running_ = true;
    sim_->RenderLoop();
  });

  while (!is_render_thread_running_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (d_) {
    sim_->Load(m_, d_, filename_.data());
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    mj_forward(m_, d_);
    free(ctrl_noise_);
    ctrl_noise_ = static_cast<mjtNum*>(malloc(sizeof(mjtNum)*m_->nu));
    mju_zero(ctrl_noise_, m_->nu);
  } else {
    sim_->LoadMessageClear();
    RCLCPP_ERROR(node_->get_logger(), "Failed to load MuJoCo model");
    return false;
  }

  joint_names_.clear();
  for (int i = 0; i < m_->njnt; ++i) {
    if (m_->jnt_type[i] == mjJNT_FREE) {
      continue;
    }
    const char* joint_name = mj_id2name(m_, mjOBJ_JOINT, i);
    joint_names_.push_back(std::string(joint_name));
  }

  // init pid
  target_q_.resize(joint_names_.size());
  target_dq_.resize(joint_names_.size());
  target_tq_.resize(joint_names_.size());
  kp_.resize(joint_names_.size());
  kd_.resize(joint_names_.size());
  motor_torque_.resize(joint_names_.size());

  // 初始化默认 PID 参数
  kp_.setConstant(default_kp_);
  kd_.setConstant(default_kd_);

  RCLCPP_INFO(node_->get_logger(), "SimModule started successfully with %zu joints", joint_names_.size());
  return true;
}

void SimModule::Shutdown() {
  if (render_thread_.joinable()) {
    // 停止渲染循环
    if (sim_) {
      sim_->exitrequest.store(1);
    }
    render_thread_.join();
  }
  
  free(ctrl_noise_);
  ctrl_noise_ = nullptr;
  
  if (d_) {
    mj_deleteData(d_);
    d_ = nullptr;
  }
  
  if (m_) {
    mj_deleteModel(m_);
    m_ = nullptr;
  }
  
  RCLCPP_INFO(node_->get_logger(), "SimModule shutdown completed");
}

void SimModule::CmdCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  sensor_msgs::msg::Imu imu_data_msg;
  sensor_msgs::msg::JointState joint_states_msg;

  auto elapsed = high_resolution_clock::now() - start_time_;
  if (elapsed <= milliseconds(3000)) {
    return;
  }

  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  WriteMotorCmd(*msg);
  mj_step(m_, d_);
  ReadSensorData(imu_data_msg, joint_states_msg);

  // 设置时间戳
  auto now = node_->now();
  imu_data_msg.header.stamp = now;
  joint_states_msg.header.stamp = now;

  imu_data_pub_->publish(imu_data_msg);
  joint_state_pub_->publish(joint_states_msg);
}

void SimModule::ReadSensorData(sensor_msgs::msg::Imu& imu_data, sensor_msgs::msg::JointState& joint_state) {
  auto duration = high_resolution_clock::now().time_since_epoch();
  auto sec = duration_cast<seconds>(duration);
  auto nanosec = duration_cast<nanoseconds>(duration - sec);

  imu_data.orientation.w = d_->sensordata[0];
  imu_data.orientation.x = d_->sensordata[1];
  imu_data.orientation.y = d_->sensordata[2];
  imu_data.orientation.z = d_->sensordata[3];
  imu_data.angular_velocity.x = d_->sensordata[4];
  imu_data.angular_velocity.y = d_->sensordata[5];
  imu_data.angular_velocity.z = d_->sensordata[6];
  imu_data.linear_acceleration.x = d_->sensordata[13];
  imu_data.linear_acceleration.y = d_->sensordata[14];
  imu_data.linear_acceleration.z = d_->sensordata[15];
  imu_data.header.stamp.sec = sec.count();
  imu_data.header.stamp.nanosec = nanosec.count();

  joint_state.name = joint_names_;
  joint_state.position.resize(joint_names_.size(), 0.0);
  joint_state.velocity.resize(joint_names_.size(), 0.0);
  joint_state.effort.resize(joint_names_.size(), 0.0);
  memcpy((void*)joint_state.position.data(), d_->qpos+7, joint_names_.size() * sizeof(double));
  memcpy((void*)joint_state.velocity.data(), d_->qvel+6, joint_names_.size() * sizeof(double));
  memcpy((void*)joint_state.effort.data(), d_->qfrc_actuator+6, joint_names_.size() * sizeof(double));
  joint_state.header.stamp.sec = sec.count();
  joint_state.header.stamp.nanosec = nanosec.count();
}

void SimModule::WriteMotorCmd(const sensor_msgs::msg::JointState& cmd) {
  // 更新关节名称到索引的映射
  for (size_t ii = 0; ii < cmd.name.size(); ii++) {
    joint_state_index_map_[cmd.name[ii]] = ii;
  }

  // 处理每个关节
  for (size_t ii = 0; ii < joint_names_.size(); ++ii) {
    auto it = joint_state_index_map_.find(joint_names_[ii]);
    if (it != joint_state_index_map_.end()) {
      int index = it->second;
      
      // 位置命令（必需）
      if (index < static_cast<int>(cmd.position.size())) {
        target_q_(ii) = cmd.position[index];
      } else {
        target_q_(ii) = 0.0;
      }
      
      // 速度命令（可选）
      if (index < static_cast<int>(cmd.velocity.size()) && !cmd.velocity.empty()) {
        target_dq_(ii) = cmd.velocity[index];
      } else {
        target_dq_(ii) = 0.0;
      }
      
      // 力矩命令（可选）
      if (index < static_cast<int>(cmd.effort.size()) && !cmd.effort.empty()) {
        target_tq_(ii) = cmd.effort[index];
      } else {
        target_tq_(ii) = 0.0;
      }
      
      // PID 参数（如果消息中没有，使用默认值）
      // 注意：sensor_msgs::msg::JointState 没有 stiffness/damping 字段
      // 如果需要，可以从其他来源获取或使用默认值
      kp_(ii) = default_kp_;
      kd_(ii) = default_kd_;
    } else {
      // 如果找不到对应的关节，使用默认值
      target_q_(ii) = 0.0;
      target_dq_(ii) = 0.0;
      target_tq_(ii) = 0.0;
      kp_(ii) = default_kp_;
      kd_(ii) = default_kd_;
    }
  }
  
  // 计算 PID 控制力矩
  array_t q = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
  array_t dq = Eigen::Map<array_t>(d_->qvel + 6, joint_names_.size());
  motor_torque_ = target_tq_ + (target_q_ - q) * kp_ + (target_dq_ - dq) * kd_;
  d_->ctrl = motor_torque_.data();

  // 添加控制噪声
  if (sim_->ctrl_noise_std) {
    mjtNum rate = mju_exp(-m_->opt.timestep / mju_max(sim_->ctrl_noise_rate, mjMINVAL));
    mjtNum scale = sim_->ctrl_noise_std * mju_sqrt(1-rate*rate);
    for (int i=0; i<m_->nu; i++) {
      ctrl_noise_[i] = rate * ctrl_noise_[i] + scale * mju_standardNormal(nullptr);
      d_->ctrl[i] += ctrl_noise_[i];
    }
  }
}

}  // namespace sim_mujoco::sim_module
