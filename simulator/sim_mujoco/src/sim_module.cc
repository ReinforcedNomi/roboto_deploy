// sim_module.cc 与 sim2sim_atom01_onnx.py 对齐说明：
// - 模型：mj_loadXML 后 m_->opt.timestep = dt_（配置），与 Python model.opt.timestep = cfg.sim_config.dt 一致。
// - 初始 qpos：joint_default_angle 按索引直接写入 d_->qpos[7:]，与 Python data.qpos[-num_actions:]=default_pos 一致。
// - 控制：推理节点已按 usd2urdf 转为 MuJoCo 序发布；每条 joint_command 触发 WriteMotorCmd（直接 target_q_(i)=cmd.position[i]）-> PD -> 限幅 -> d_->ctrl -> mj_step。
// - 观测：ReadSensorData 发布 joint_states（position/velocity = d_->qpos+7、d_->qvel+6，MuJoCo 序）；inference 按索引拷贝到 joint_obs_（与 Python q=d_->qpos[-num_actions:] 一致）。

#include "sim_module/sim_module.h"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <chrono>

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
      m_->opt.timestep = dt_;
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
    
    // 首先填充 joint_names_，因为设置关节位置时需要用到关节名称
    joint_names_.clear();
    for (int i = 0; i < m_->njnt; ++i) {
      if (m_->jnt_type[i] == mjJNT_FREE) {
        continue;
      }
      const char* joint_name = mj_id2name(m_, mjOBJ_JOINT, i);
      joint_names_.push_back(std::string(joint_name));
    }
    
    // 打印关节顺序用于调试
    RCLCPP_INFO(node_->get_logger(), "MuJoCo joint order (%zu joints):", joint_names_.size());
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      if (i < 5 || i >= joint_names_.size() - 2 || joint_names_[i] == "right_ankle_pitch_joint") {
        RCLCPP_INFO(node_->get_logger(), "  joint[%zu] = %s", i, joint_names_[i].c_str());
      }
    }
    if (joint_names_.size() > 7) {
      RCLCPP_INFO(node_->get_logger(), "  ... (showing first 5, right_ankle_pitch_joint, and last 2 joints)");
    }

    // 设置初始关节角度为 joint_default_angle（与 Python 一致：按索引）
    // Python: data.qpos[-num_actions:] = default_pos
    bool joint_default_angle_set = false;
    try {
      if (!node_->has_parameter("joint_default_angle")) {
        node_->declare_parameter<std::vector<double>>("joint_default_angle", std::vector<double>{});
      }
      if (node_->has_parameter("joint_default_angle")) {
        std::vector<double> default_angles;
        node_->get_parameter("joint_default_angle", default_angles);
        const size_t n = joint_names_.size();
        if (!default_angles.empty() && default_angles.size() >= n) {
          for (size_t i = 0; i < n; ++i) {
            d_->qpos[7 + i] = default_angles[i];
          }
          RCLCPP_INFO(node_->get_logger(), "Setting initial qpos from joint_default_angle by direct index (%zu joints)", n);
          joint_default_angle_set = true;
        } else {
          if (default_angles.empty())
            RCLCPP_WARN(node_->get_logger(), "joint_default_angle is empty, using XML default qpos0");
          else
            RCLCPP_WARN(node_->get_logger(), "joint_default_angle size mismatch (need %zu), using XML default", n);
        }
      } else {
        RCLCPP_WARN(node_->get_logger(), "joint_default_angle parameter not found, using XML default qpos0");
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(), "Could not set initial joint angles: %s, using XML default", e.what());
    }
    
    // 与 Python 脚本一致：设置 qpos 后立即执行一步 mj_step（应用重力等）
    // Python: mujoco.mj_step(model, data)
    mj_forward(m_, d_);
    mj_step(m_, d_);
    
    // 加载时已设 m_->opt.timestep = dt_，每条 joint_command 对应 1 个 mj_step，此处仅打日志
    RCLCPP_INFO(node_->get_logger(), "  Steps per joint_command: 1 (dt=timestep=%.4f s)",
                m_->opt.timestep);
    free(ctrl_noise_);
    ctrl_noise_ = static_cast<mjtNum*>(malloc(sizeof(mjtNum)*m_->nu));
    mju_zero(ctrl_noise_, m_->nu);
  } else {
    sim_->LoadMessageClear();
    RCLCPP_ERROR(node_->get_logger(), "Failed to load MuJoCo model");
    return false;
  }

  // init pid
  target_q_.resize(joint_names_.size());
  target_dq_.resize(joint_names_.size());
  target_tq_.resize(joint_names_.size());
  kp_.resize(joint_names_.size());
  kd_.resize(joint_names_.size());
  motor_torque_.resize(joint_names_.size());
  tau_limit_.resize(joint_names_.size());
  tau_limit_.setConstant(200.0);  // 与 sim2sim tau_limit 一致，默认 200 Nm
  
  // 初始化 target_q_ 为零，避免未初始化值
  target_q_.setZero();
  target_dq_.setZero();
  target_tq_.setZero();

  // 读取 motors.yaml 参数（如果可用）
  // 注意：motors.yaml 使用 /** 命名空间，参数应该在全局命名空间下
  try {
    if (!node_->has_parameter("tau_limit")) {
      node_->declare_parameter<std::vector<double>>("tau_limit", std::vector<double>{});
    }
    if (!node_->has_parameter("kp")) {
      node_->declare_parameter<std::vector<double>>("kp", std::vector<double>{});
    }
    if (!node_->has_parameter("kd")) {
      node_->declare_parameter<std::vector<double>>("kd", std::vector<double>{});
    }
    // 读取 tau_limit（可选）
    std::vector<double> tau_vec;
    node_->get_parameter("tau_limit", tau_vec);
    if (!tau_vec.empty()) {
      for (size_t i = 0; i < std::min(tau_vec.size(), joint_names_.size()); ++i) {
        tau_limit_(i) = tau_vec[i];
      }
      RCLCPP_INFO(node_->get_logger(), "Loaded tau_limit from config (%zu values)", tau_vec.size());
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
    
    // 设置初始 target_q_ 为 joint_default_angle（与 Python 一致：按索引）
    if (node_->has_parameter("joint_default_angle")) {
      try {
        std::vector<double> default_angles;
        node_->get_parameter("joint_default_angle", default_angles);
        const size_t n = joint_names_.size();
        if (!default_angles.empty() && default_angles.size() >= n) {
          for (size_t i = 0; i < n; ++i) {
            target_q_(i) = default_angles[i];
            target_dq_(i) = 0.0;
            target_tq_(i) = 0.0;
          }
          array_t q = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
          array_t dq = Eigen::Map<array_t>(d_->qvel + 6, joint_names_.size());
          motor_torque_ = target_tq_ + (target_q_ - q) * kp_ + (target_dq_ - dq) * kd_;
          motor_torque_ = motor_torque_.cwiseMax(-tau_limit_).cwiseMin(tau_limit_);
          d_->ctrl = motor_torque_.data();
          RCLCPP_INFO(node_->get_logger(), "Set initial target_q_ from joint_default_angle by direct index (%zu joints)", n);
        }
      } catch (const std::exception& e) {
        RCLCPP_WARN(node_->get_logger(), "Could not set initial target_q_: %s", e.what());
      }
    }
    
    // 运行几步仿真来稳定状态（避免重力作用下立即摔倒）
    const mjtNum mj_dt_stab = m_->opt.timestep;
    int stabilization_steps = static_cast<int>(std::round(0.1 / mj_dt_stab));  // 稳定 0.1 秒
    if (stabilization_steps < 1) stabilization_steps = 1;
    
    // 记录稳定步骤前的关节位置
    array_t q_before = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      if (joint_names_[i] == "right_ankle_pitch_joint") {
        RCLCPP_INFO(node_->get_logger(), "Before stabilization: right_ankle_pitch_joint q=%.4f, target_q_=%.4f", 
                   q_before(i), target_q_(i));
        break;
      }
    }
    
    for (int i = 0; i < stabilization_steps; ++i) {
      ComputeCtrlFromState();
      mj_step(m_, d_);
    }
    
    // 记录稳定步骤后的关节位置，并检查是否超出 MuJoCo 模型定义的关节限制
    array_t q_after = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
    bool joint_out_of_range = false;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      // 获取 MuJoCo 模型中关节的限制范围
      // 注意：joint_names_ 中的索引 i 对应 MuJoCo 模型中的关节索引
      // 需要找到对应的 MuJoCo 关节 ID
      int mujoco_joint_idx = -1;
      for (int j = 0; j < m_->njnt; ++j) {
        if (m_->jnt_type[j] == mjJNT_FREE) continue;
        const char* jnt_name = mj_id2name(m_, mjOBJ_JOINT, j);
        if (jnt_name && std::string(jnt_name) == joint_names_[i]) {
          mujoco_joint_idx = j;
          break;
        }
      }
      
      if (mujoco_joint_idx >= 0 && m_->jnt_range) {
        mjtNum range_min = m_->jnt_range[2 * mujoco_joint_idx];
        mjtNum range_max = m_->jnt_range[2 * mujoco_joint_idx + 1];
        if (q_after(i) < range_min || q_after(i) > range_max) {
          // 如果超出限制，将其限制在范围内
          mjtNum clamped_value = std::max(range_min, std::min(range_max, static_cast<mjtNum>(q_after(i))));
          d_->qpos[7 + i] = clamped_value;
          q_after(i) = clamped_value;
          joint_out_of_range = true;
          RCLCPP_WARN(node_->get_logger(), "Joint '%s' (index %zu) out of MuJoCo range [%.3f, %.3f], clamped to %.3f", 
                     joint_names_[i].c_str(), i, range_min, range_max, clamped_value);
        }
      }
      
      if (joint_names_[i] == "right_ankle_pitch_joint" || joint_names_[i] == "left_ankle_roll_joint") {
        RCLCPP_INFO(node_->get_logger(), "After %d stabilization steps: %s q=%.4f, target_q_=%.4f (diff=%.4f)", 
                   stabilization_steps, joint_names_[i].c_str(), q_after(i), target_q_(i), q_after(i) - target_q_(i));
      }
    }
    if (joint_out_of_range) {
      // 如果修改了关节位置，需要更新动力学状态
      mj_forward(m_, d_);
      RCLCPP_WARN(node_->get_logger(), "Some joints were out of range after stabilization, clamped to valid range and updated dynamics");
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
  } else {
    RCLCPP_INFO(node_->get_logger(), 
                "IMU sensors found: quat_id=%d (4 values: w,x,y,z), "
                "gyro_id=%d (3 values: x,y,z), accel_id=%d (3 values: x,y,z), "
                "site_id=%d", 
                imu_quat_id_, imu_gyro_id_, imu_accel_id_, imu_site_id_);
    
    // 验证传感器数据索引范围（注意：sensor_id 需先映射到 sensordata 起始地址 sensor_adr）
    const int quat_adr = (imu_quat_id_ >= 0 && imu_quat_id_ < m_->nsensor) ? m_->sensor_adr[imu_quat_id_] : -1;
    const int gyro_adr = (imu_gyro_id_ >= 0 && imu_gyro_id_ < m_->nsensor) ? m_->sensor_adr[imu_gyro_id_] : -1;
    const int accel_adr = (imu_accel_id_ >= 0 && imu_accel_id_ < m_->nsensor) ? m_->sensor_adr[imu_accel_id_] : -1;
    if (quat_adr < 0 || quat_adr + 3 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(),
                   "IMU quat sensor adr out of range: adr=%d (need adr+3, max: %d)",
                   quat_adr, m_->nsensordata - 1);
    }
    if (gyro_adr < 0 || gyro_adr + 2 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(),
                   "IMU gyro sensor adr out of range: adr=%d (need adr+2, max: %d)",
                   gyro_adr, m_->nsensordata - 1);
    }
    if (accel_adr < 0 || accel_adr + 2 >= m_->nsensordata) {
      RCLCPP_ERROR(node_->get_logger(),
                   "IMU accel sensor adr out of range: adr=%d (need adr+2, max: %d)",
                   accel_adr, m_->nsensordata - 1);
    }
    if (imu_site_id_ < 0) {
      RCLCPP_WARN(node_->get_logger(), 
                  "IMU site not found, will use quaternion for gravity rotation");
    }
  }

  // 发布初始状态（在稳定后，且 IMU 传感器索引解析后）
  // 这样 inference_node 收到的第一帧 IMU 数据就是有效姿态，避免启动瞬间脏四元数污染观测
  sensor_msgs::msg::Imu imu_data_msg;
  sensor_msgs::msg::JointState joint_states_msg;
  ReadSensorData(imu_data_msg, joint_states_msg);
  auto now = node_->now();
  imu_data_msg.header.stamp = now;
  joint_states_msg.header.stamp = now;
  imu_data_pub_->publish(imu_data_msg);
  joint_state_pub_->publish(joint_states_msg);
  RCLCPP_INFO(node_->get_logger(), "Published initial state with joint_default_angle (after %d stabilization steps)", stabilization_steps);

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
  static int cmd_cb_count = 0;
  cmd_cb_count++;

  // 仅跳过启动后极短时间，避免首条命令在 sim 未就绪时注入；3s 过长会导致先启动 inference 时长时间无控制而摔倒
  auto elapsed = high_resolution_clock::now() - start_time_;
  if (elapsed <= milliseconds(500)) {
    return;
  }

  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  WriteMotorCmd(*msg);  // 已设置 target_q_、计算 PD、加噪声、限幅并写入 d_->ctrl（与 Python 一致）
  // 加载时已设 m_->opt.timestep = dt_，每条 joint_command 对应 1 个 mj_step
  mj_step(m_, d_);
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
                         "CmdCallback: state NaN after step, reset sim and skip publish");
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
  const int quat_adr = (imu_quat_id_ >= 0 && imu_quat_id_ < m_->nsensor) ? m_->sensor_adr[imu_quat_id_] : -1;
  const int gyro_adr = (imu_gyro_id_ >= 0 && imu_gyro_id_ < m_->nsensor) ? m_->sensor_adr[imu_gyro_id_] : -1;
  const int accel_adr = (imu_accel_id_ >= 0 && imu_accel_id_ < m_->nsensor) ? m_->sensor_adr[imu_accel_id_] : -1;

  if (quat_adr >= 0 && quat_adr + 3 < m_->nsensordata) {
    imu_data.orientation.w = d_->sensordata[quat_adr];
    imu_data.orientation.x = d_->sensordata[quat_adr + 1];
    imu_data.orientation.y = d_->sensordata[quat_adr + 2];
    imu_data.orientation.z = d_->sensordata[quat_adr + 3];
  } else {
    // 传感器索引无效时使用安全默认姿态，避免发布未定义四元数
    imu_data.orientation.w = 1.0;
    imu_data.orientation.x = 0.0;
    imu_data.orientation.y = 0.0;
    imu_data.orientation.z = 0.0;
  }
  // gyro 传感器输出3个值 (x, y, z)
  if (gyro_adr >= 0 && gyro_adr + 2 < m_->nsensordata) {
    imu_data.angular_velocity.x = d_->sensordata[gyro_adr];
    imu_data.angular_velocity.y = d_->sensordata[gyro_adr + 1];
    imu_data.angular_velocity.z = d_->sensordata[gyro_adr + 2];
  } else {
    imu_data.angular_velocity.x = 0.0;
    imu_data.angular_velocity.y = 0.0;
    imu_data.angular_velocity.z = 0.0;
  }

  // accelerometer 传感器输出3个值 (x, y, z)
  // 注意：MuJoCo的accelerometer返回的是相对加速度（不包括重力）
  // 但真实IMU的加速度计包括重力，所以需要手动添加重力加速度
  double accel_x, accel_y, accel_z;
  if (accel_adr >= 0 && accel_adr + 2 < m_->nsensordata) {
    accel_x = d_->sensordata[accel_adr];
    accel_y = d_->sensordata[accel_adr + 1];
    accel_z = d_->sensordata[accel_adr + 2];
  } else {
    accel_x = 0.0;
    accel_y = 0.0;
    accel_z = 0.0;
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
  // 推理节点已按 usd2urdf 转为 MuJoCo 序发布，此处直接按索引映射：target_q_(i) = cmd.position[i]
  const size_t n = std::min(joint_names_.size(), cmd.position.size());
  for (size_t i = 0; i < n; ++i) {
    target_q_(i) = static_cast<mjtNum>(cmd.position[i]);
    target_dq_(i) = (i < cmd.velocity.size() && !cmd.velocity.empty()) ? static_cast<mjtNum>(cmd.velocity[i]) : 0.0;
    target_tq_(i) = (i < cmd.effort.size() && !cmd.effort.empty()) ? static_cast<mjtNum>(cmd.effort[i]) : 0.0;
  }
  for (size_t i = n; i < joint_names_.size(); ++i) {
    target_q_(i) = 0.0;
    target_dq_(i) = 0.0;
    target_tq_(i) = 0.0;
  }

  ComputeCtrlFromState();

  // 与 Python 对齐：ctrl_noise_std=0 时只保留 ComputeCtrlFromState() 内的一次限幅。
  if (sim_->ctrl_noise_std) {
    mjtNum rate = mju_exp(-m_->opt.timestep / mju_max(sim_->ctrl_noise_rate, mjMINVAL));
    mjtNum scale = sim_->ctrl_noise_std * mju_sqrt(1-rate*rate);
    for (int i=0; i<m_->nu; i++) {
      ctrl_noise_[i] = rate * ctrl_noise_[i] + scale * mju_standardNormal(nullptr);
      d_->ctrl[i] += ctrl_noise_[i];
    }
    // 噪声可能导致越限，仅在开启噪声时做第二次限幅。
    for (int i = 0; i < m_->nu && i < tau_limit_.size(); ++i) {
      d_->ctrl[i] = std::max(-tau_limit_(i), std::min(tau_limit_(i), d_->ctrl[i]));
    }
  }
}

void SimModule::ComputeCtrlFromState() {
  array_t q = Eigen::Map<array_t>(d_->qpos + 7, joint_names_.size());
  array_t dq = Eigen::Map<array_t>(d_->qvel + 6, joint_names_.size());
  array_t pos_err = target_q_ - q;
  motor_torque_ = target_tq_ + pos_err * kp_ + (target_dq_ - dq) * kd_;
  motor_torque_ = motor_torque_.cwiseMax(-tau_limit_).cwiseMin(tau_limit_);
  d_->ctrl = motor_torque_.data();
}

}  // namespace sim_mujoco::sim_module
