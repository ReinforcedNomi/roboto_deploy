
#include "sim_module/sim_module.h"
#include <yaml-cpp/yaml.h>
#include <cmath>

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

    // 控制周期 dt (s)：仅从本包配置读取，与 inference 解耦；未配置时默认 0.005
    if (cfg_node["dt"]) {
      dt_ = cfg_node["dt"].as<double>();
    }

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
    RCLCPP_INFO(node_->get_logger(), "  dt (control period): %.4f s", dt_);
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
    const mjtNum mj_dt = m_->opt.timestep;
    int steps_per_cmd = static_cast<int>(std::round(dt_ / mj_dt));
    if (steps_per_cmd < 1) steps_per_cmd = 1;
    RCLCPP_INFO(node_->get_logger(), "  Steps per joint_command: %d (dt=%.4f s, mj timestep=%.4f s)",
                steps_per_cmd, dt_, mj_dt);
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

  // 读取 motors.yaml 参数（如果可用）
  // 注意：motors.yaml 使用 /** 命名空间，参数应该在全局命名空间下
  try {
    if (!node_->has_parameter("kp")) {
      node_->declare_parameter<std::vector<double>>("kp", std::vector<double>{});
    }
    if (!node_->has_parameter("kd")) {
      node_->declare_parameter<std::vector<double>>("kd", std::vector<double>{});
    }
    // 读取 kp, kd（PID 参数）
    std::vector<double> kp_vec;
    node_->get_parameter("kp", kp_vec);
    if (!kp_vec.empty()) {
      for (size_t i = 0; i < std::min(kp_vec.size(), joint_names_.size()); ++i) {
        kp_(i) = kp_vec[i];
      }
      RCLCPP_INFO(node_->get_logger(), "Loaded kp from motors.yaml (%zu values)", kp_vec.size());
    } else {
      kp_.setConstant(default_kp_);
      RCLCPP_INFO(node_->get_logger(), "kp not found, using default (%.1f)", default_kp_);
    }
    
    std::vector<double> kd_vec;
    node_->get_parameter("kd", kd_vec);
    if (!kd_vec.empty()) {
      for (size_t i = 0; i < std::min(kd_vec.size(), joint_names_.size()); ++i) {
        kd_(i) = kd_vec[i];
      }
      RCLCPP_INFO(node_->get_logger(), "Loaded kd from motors.yaml (%zu values)", kd_vec.size());
    } else {
      kd_.setConstant(default_kd_);
      RCLCPP_INFO(node_->get_logger(), "kd not found, using default (%.1f)", default_kd_);
    }
  } catch (const std::exception& e) {
    RCLCPP_WARN(node_->get_logger(), "Failed to read motors.yaml parameters: %s, using defaults", e.what());
    kp_.setConstant(default_kp_);
    kd_.setConstant(default_kd_);
  }

  // 查找 IMU 传感器索引（通过名称，避免硬编码索引）
  imu_quat_id_ = mj_name2id(m_, mjOBJ_SENSOR, "orientation");
  imu_gyro_id_ = mj_name2id(m_, mjOBJ_SENSOR, "angular-velocity");
  imu_accel_id_ = mj_name2id(m_, mjOBJ_SENSOR, "linear-acceleration");
  
  // 查找 IMU site 的 ID（用于获取旋转矩阵）
  imu_site_id_ = mj_name2id(m_, mjOBJ_SITE, "imu");

  if (imu_quat_id_ < 0 || imu_gyro_id_ < 0 || imu_accel_id_ < 0) {
    RCLCPP_WARN(node_->get_logger(), 
                "Some IMU sensors not found: quat_id=%d, gyro_id=%d, accel_id=%d. "
                "Will use fallback indices.", 
                imu_quat_id_, imu_gyro_id_, imu_accel_id_);
    // 如果找不到，使用默认值（向后兼容）
    if (imu_quat_id_ < 0) imu_quat_id_ = 0;
    if (imu_gyro_id_ < 0) imu_gyro_id_ = 4;
    if (imu_accel_id_ < 0) imu_accel_id_ = 13;
  } else {
    RCLCPP_INFO(node_->get_logger(), 
                "IMU sensors found: quat_id=%d (4 values: w,x,y,z), "
                "gyro_id=%d (3 values: x,y,z), accel_id=%d (3 values: x,y,z), "
                "site_id=%d", 
                imu_quat_id_, imu_gyro_id_, imu_accel_id_, imu_site_id_);
    
    // 验证传感器数据索引范围
    if (imu_quat_id_ + 3 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(), 
                   "IMU quat sensor index out of range: %d+3=%d (max: %d)", 
                   imu_quat_id_, imu_quat_id_ + 3, m_->nsensordata - 1);
    }
    if (imu_gyro_id_ + 2 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(), 
                   "IMU gyro sensor index out of range: %d+2=%d (max: %d)", 
                   imu_gyro_id_, imu_gyro_id_ + 2, m_->nsensordata - 1);
    }
    if (imu_accel_id_ + 2 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(), 
                   "IMU accel sensor index out of range: %d+2=%d (max: %d)", 
                   imu_accel_id_, imu_accel_id_ + 2, m_->nsensordata - 1);
    }
    if (imu_site_id_ < 0) {
      RCLCPP_WARN(node_->get_logger(), 
                  "IMU site not found, will use quaternion for gravity rotation");
    }
  }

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

  // 拒绝含 NaN 的命令，避免注入仿真导致整链 NaN
  for (size_t i = 0; i < msg->position.size(); ++i) {
    if (std::isnan(msg->position[i])) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "CmdCallback: joint_command position[%zu] is NaN, skipping", i);
      return;
    }
  }

  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  WriteMotorCmd(*msg);
  // 每条 joint_command 持续 dt_ 秒，按 mj timestep 推进对应步数
  const mjtNum mj_dt = m_->opt.timestep;
  int steps = static_cast<int>(std::round(dt_ / mj_dt));
  if (steps < 1) steps = 1;
  for (int i = 0; i < steps; ++i) {
    if (i > 0) ComputeCtrlFromState();
    mj_step(m_, d_);
  }

  // 若多步后状态出现 NaN（发散/奇异），重置仿真并跳过本次发布，避免向 inference 传播 NaN
  const size_t nj = joint_names_.size();
  bool state_nan = false;
  for (size_t i = 0; i < nj; ++i) {
    if (std::isnan(d_->qpos[7 + i]) || std::isnan(d_->qvel[6 + i])) {
      state_nan = true;
      break;
    }
  }
  if (state_nan) {
    mj_resetData(m_, d_);
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                         "CmdCallback: state NaN after %d steps, reset sim and skip publish", steps);
    return;
  }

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

  // 使用动态查找的传感器索引（支持不同模型配置）
  // framequat 传感器输出4个值 (w, x, y, z)
  if (imu_quat_id_ >= 0 && imu_quat_id_ + 3 < m_->nsensordata) {
    imu_data.orientation.w = d_->sensordata[imu_quat_id_];
    imu_data.orientation.x = d_->sensordata[imu_quat_id_ + 1];
    imu_data.orientation.y = d_->sensordata[imu_quat_id_ + 2];
    imu_data.orientation.z = d_->sensordata[imu_quat_id_ + 3];
  } else {
    // 回退到默认值（向后兼容）
    imu_data.orientation.w = d_->sensordata[0];
    imu_data.orientation.x = d_->sensordata[1];
    imu_data.orientation.y = d_->sensordata[2];
    imu_data.orientation.z = d_->sensordata[3];
  }

  // gyro 传感器输出3个值 (x, y, z)
  if (imu_gyro_id_ >= 0 && imu_gyro_id_ + 2 < m_->nsensordata) {
    imu_data.angular_velocity.x = d_->sensordata[imu_gyro_id_];
    imu_data.angular_velocity.y = d_->sensordata[imu_gyro_id_ + 1];
    imu_data.angular_velocity.z = d_->sensordata[imu_gyro_id_ + 2];
  } else {
    // 回退到默认值（向后兼容）
    imu_data.angular_velocity.x = d_->sensordata[4];
    imu_data.angular_velocity.y = d_->sensordata[5];
    imu_data.angular_velocity.z = d_->sensordata[6];
  }

  // accelerometer 传感器输出3个值 (x, y, z)
  // 注意：MuJoCo的accelerometer返回的是相对加速度（不包括重力）
  // 但真实IMU的加速度计包括重力，所以需要手动添加重力加速度
  double accel_x, accel_y, accel_z;
  if (imu_accel_id_ >= 0 && imu_accel_id_ + 2 < m_->nsensordata) {
    accel_x = d_->sensordata[imu_accel_id_];
    accel_y = d_->sensordata[imu_accel_id_ + 1];
    accel_z = d_->sensordata[imu_accel_id_ + 2];
  } else {
    // 回退到默认值（向后兼容）
    accel_x = d_->sensordata[13];
    accel_y = d_->sensordata[14];
    accel_z = d_->sensordata[15];
  }
  
  // 将重力加速度（世界坐标系）转换到body frame并添加到线性加速度
  // 注意：实际硬件IMU（HIPNUC）直接返回包含重力的总加速度，没有进行任何处理
  // MuJoCo的accelerometer返回相对加速度（不包括重力），需要手动添加重力
  // 世界坐标系重力向量: [0, 0, -9.81] (MuJoCo中gravity='0 0 -9.81')
  
  // 使用MuJoCo的site旋转矩阵来转换重力向量（更可靠）
  Eigen::Vector3d gravity_world(0.0, 0.0, -9.81);
  Eigen::Vector3d gravity_body;
  
  if (imu_site_id_ >= 0) {
    // 使用MuJoCo的site旋转矩阵（从world到body frame）
    // d_->site_xmat[site_id] 是3x3旋转矩阵，按行优先存储（9个元素）
    const double* rot_mat = d_->site_xmat + 9 * imu_site_id_;
    Eigen::Matrix3d R;
    R << rot_mat[0], rot_mat[1], rot_mat[2],
         rot_mat[3], rot_mat[4], rot_mat[5],
         rot_mat[6], rot_mat[7], rot_mat[8];
    // MuJoCo的旋转矩阵是从world到body frame的旋转
    gravity_body = R * gravity_world;
  } else {
    // 回退到使用四元数旋转（如果site ID未找到）
    // ROS sensor_msgs/Imu的四元数表示从world到body的旋转
    // Eigen的q*v将向量从body旋转到world，所以需要使用q.inverse()*v
    Eigen::Quaterniond q(imu_data.orientation.w, imu_data.orientation.x, 
                         imu_data.orientation.y, imu_data.orientation.z);
    gravity_body = q.inverse() * gravity_world;
  }
  
  // 将重力加速度添加到线性加速度
  imu_data.linear_acceleration.x = accel_x + gravity_body.x();
  imu_data.linear_acceleration.y = accel_y + gravity_body.y();
  imu_data.linear_acceleration.z = accel_z + gravity_body.z();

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
  // 关节映射逻辑：直接按索引匹配
  // inference_node 发布的 joint_1, joint_2, ... 就是 URDF 顺序（经过 usd2urdf 映射后）
  // MuJoCo 模型的关节顺序和 URDF 顺序一致，直接按索引匹配
  // joint_1 -> MuJoCo[0], joint_2 -> MuJoCo[1], ... joint_N -> MuJoCo[N-1]
  
  if (cmd.name.size() != joint_names_.size()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "Joint command size (%zu) doesn't match model joints (%zu)",
                         cmd.name.size(), joint_names_.size());
    return;
  }

  // 处理每个关节：直接按索引匹配（仿真使用统一坐标系，不使用 motor_sign）
  for (size_t ii = 0; ii < joint_names_.size(); ++ii) {
    if (ii < cmd.position.size()) {
      target_q_(ii) = cmd.position[ii];
    } else {
      target_q_(ii) = 0.0;
    }
    if (ii < cmd.velocity.size() && !cmd.velocity.empty()) {
      target_dq_(ii) = cmd.velocity[ii];
    } else {
      target_dq_(ii) = 0.0;
    }
    if (ii < cmd.effort.size() && !cmd.effort.empty()) {
      target_tq_(ii) = cmd.effort[ii];
    } else {
      target_tq_(ii) = 0.0;
    }
  }

  ComputeCtrlFromState();

  // 添加控制噪声（仅在新命令时加一次，多步内不再加）
  if (sim_->ctrl_noise_std) {
    mjtNum rate = mju_exp(-m_->opt.timestep / mju_max(sim_->ctrl_noise_rate, mjMINVAL));
    mjtNum scale = sim_->ctrl_noise_std * mju_sqrt(1-rate*rate);
    for (int i=0; i<m_->nu; i++) {
      ctrl_noise_[i] = rate * ctrl_noise_[i] + scale * mju_standardNormal(nullptr);
      d_->ctrl[i] += ctrl_noise_[i];
    }
  }
}

void SimModule::ComputeCtrlFromState() {
  array_t q = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
  array_t dq = Eigen::Map<array_t>(d_->qvel + 6, joint_names_.size());
  motor_torque_ = target_tq_ + (target_q_ - q) * kp_ + (target_dq_ - dq) * kd_;
  d_->ctrl = motor_torque_.data();
}

}  // namespace sim_mujoco::sim_module
