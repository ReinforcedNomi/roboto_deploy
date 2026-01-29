#include "inference_node.hpp"
#include <thread>
#include <chrono>

void InferenceNode::load_config() {
    this->declare_parameter<std::string>("model_name", "1.onnx");
    this->declare_parameter<std::string>("motion_name", "motion.npz");
    this->declare_parameter<std::string>("motion_model_name", "1.onnx");
    this->declare_parameter<float>("act_alpha", 0.9);
    this->declare_parameter<float>("gyro_alpha", 0.9);
    this->declare_parameter<float>("angle_alpha", 0.9);
    this->declare_parameter<int>("intra_threads", -1);
    this->declare_parameter<bool>("use_interrupt", false);
    this->declare_parameter<bool>("use_beyondmimic", false);
    this->declare_parameter<bool>("use_attn_enc", false);
    this->declare_parameter<int>("obs_num", 78);
    this->declare_parameter<int>("motion_obs_num", 121);
    this->declare_parameter<int>("perception_obs_num", 187);
    this->declare_parameter<std::string>("perception_obs_topic", "elevation_data");
    this->declare_parameter<int>("frame_stack", 15);
    this->declare_parameter<int>("motion_frame_stack", 1);
    this->declare_parameter<int>("joint_num", 23);
    this->declare_parameter<int>("decimation", 10);
    this->declare_parameter<float>("dt", 0.001);
    this->declare_parameter<float>("obs_scales_lin_vel", 1.0);
    this->declare_parameter<float>("obs_scales_ang_vel", 1.0);
    this->declare_parameter<float>("obs_scales_dof_pos", 1.0);
    this->declare_parameter<float>("obs_scales_dof_vel", 1.0);
    this->declare_parameter<float>("obs_scales_gravity_b", 1.0);
    this->declare_parameter<float>("clip_observations", 100.0);
    this->declare_parameter<float>("action_scale", 0.3);
    this->declare_parameter<float>("clip_actions", 18.0);
    this->declare_parameter<std::string>("motor_control_mode", "MIT");
    this->declare_parameter<float>("motor_max_speed", 10.0);
    
    this->declare_parameter<std::string>("action_topic", "/action");

    this->declare_parameter<std::vector<double>>("clip_cmd", std::vector<double>{});
    this->declare_parameter<std::vector<double>>("kp", std::vector<double>{});
    this->declare_parameter<std::vector<double>>("kd", std::vector<double>{});
    this->declare_parameter<std::vector<long int>>("motor_sign", std::vector<long int>{});
    this->declare_parameter<std::vector<long int>>("close_chain_motor_id", std::vector<long int>{});
    this->declare_parameter<std::vector<double>>("joint_default_angle", std::vector<double>{});
    this->declare_parameter<std::vector<long int>>("usd2urdf", std::vector<long int>{});
    this->declare_parameter<std::vector<double>>("joint_limits", std::vector<double>{});
    this->declare_parameter<float>("gravity_z_upper", -0.5);

    this->declare_parameter<std::vector<long int>>("motor_id", std::vector<long int>{});
    this->declare_parameter<std::vector<long int>>("motor_model", std::vector<long int>{});
    this->declare_parameter<std::string>("motor_type", "");
    this->declare_parameter<std::string>("motor_interface_type", "");
    this->declare_parameter<std::vector<std::string>>("motor_interface", std::vector<std::string>{});
    this->declare_parameter<std::vector<long int>>("motor_num", std::vector<long int>{});
    this->declare_parameter<int>("master_id_offset", 0);

    this->declare_parameter<int>("imu_id", 0);
    this->declare_parameter<std::string>("imu_type", "");
    this->declare_parameter<std::string>("imu_interface_type", "");
    this->declare_parameter<std::string>("imu_interface", "");
    this->declare_parameter<int>("baudrate", 0);

    // Execution provider parameters
    this->declare_parameter<std::string>("execution_provider", "cpu");  // "cpu", "cuda", or "tensorrt"
    this->declare_parameter<int>("gpu_device_id", 0);
    this->declare_parameter<int64_t>("trt_max_workspace_size", 2147483648L);  // 2GB default
    this->declare_parameter<bool>("trt_fp16_enable", true);
    // Performance profiling parameters
    this->declare_parameter<bool>("enable_profiling", false);  // Enable time profiling for inference
    this->declare_parameter<int>("profiling_print_interval", 0);  // Print stats every N calls (0 = disable auto print)
    
    // ROS 接口模式参数
    this->declare_parameter<bool>("use_ros_topics", false);  // Use ROS topics instead of direct hardware access
    this->declare_parameter<bool>("simulator_mode", false);   // Running in simulator mode (no real hardware)
    this->declare_parameter<std::string>("sensor_imu_topic", "/imu");
    this->declare_parameter<std::string>("sensor_joint_state_topic", "/joint_states");
    this->declare_parameter<std::string>("joint_command_topic", "/joint_command");
    
    // 默认控制模式参数
    this->declare_parameter<std::string>("default_control_mode", "cmd_vel");  // "joy" or "cmd_vel"

    this->get_parameter("model_name", model_name_);
    this->get_parameter("motion_name", motion_name_);
    this->get_parameter("motion_model_name", motion_model_name_);
    this->get_parameter("act_alpha", act_alpha_);
    this->get_parameter("gyro_alpha", gyro_alpha_);
    this->get_parameter("angle_alpha", angle_alpha_);
    this->get_parameter("intra_threads", intra_threads_);
    this->get_parameter("use_interrupt", use_interrupt_);
    this->get_parameter("use_beyondmimic", use_beyondmimic_);
    this->get_parameter("use_attn_enc", use_attn_enc_);
    this->get_parameter("obs_num", obs_num_);
    this->get_parameter("motion_obs_num", motion_obs_num_);
    this->get_parameter("perception_obs_num", perception_obs_num_);
    this->get_parameter("perception_obs_topic", perception_obs_topic_);
    this->get_parameter("frame_stack", frame_stack_);
    this->get_parameter("motion_frame_stack", motion_frame_stack_);
    this->get_parameter("joint_num", joint_num_);
    this->get_parameter("decimation", decimation_);
    this->get_parameter("dt", dt_);
    this->get_parameter("obs_scales_lin_vel", obs_scales_lin_vel_);
    this->get_parameter("obs_scales_ang_vel", obs_scales_ang_vel_);
    this->get_parameter("obs_scales_dof_pos", obs_scales_dof_pos_);
    this->get_parameter("obs_scales_dof_vel", obs_scales_dof_vel_);
    this->get_parameter("obs_scales_gravity_b", obs_scales_gravity_b_);
    this->get_parameter("clip_observations", clip_observations_);
    this->get_parameter("action_scale", action_scale_);
    this->get_parameter("clip_actions", clip_actions_);
    this->get_parameter("motor_control_mode", motor_control_mode_);
    this->get_parameter("motor_max_speed", motor_max_speed_);
    
    this->get_parameter("action_topic", action_topic_);

    this->get_parameter("clip_cmd", clip_cmd_);
    this->get_parameter("kp", kp_);
    this->get_parameter("kd", kd_);
    this->get_parameter("motor_sign", motor_sign_);
    this->get_parameter("close_chain_motor_id", close_chain_motor_id_);
    // 将硬件ID（从1开始）转换为数组索引（从0开始）
    for (auto& id : close_chain_motor_id_) {
        id -= 1;
    }
    this->get_parameter("joint_default_angle", joint_default_angle_);
    this->get_parameter("joint_limits", joint_limits_);
    this->get_parameter("usd2urdf", usd2urdf_);
    this->get_parameter("gravity_z_upper", gravity_z_upper_);

    this->get_parameter("motor_id", motor_id_);
    this->get_parameter("motor_model", motor_model_);
    this->get_parameter("motor_type", motor_type_);
    this->get_parameter("motor_interface_type", motor_interface_type_);
    this->get_parameter("motor_interface", motor_interface_);
    this->get_parameter("motor_num", motor_num_);
    this->get_parameter("master_id_offset", master_id_offset_);

    this->get_parameter("imu_id", imu_id_);
    this->get_parameter("imu_type", imu_type_);
    this->get_parameter("imu_interface_type", imu_interface_type_);
    this->get_parameter("imu_interface", imu_interface_);
    this->get_parameter("baudrate", baudrate_);

    // Get execution provider parameters
    this->get_parameter("execution_provider", execution_provider_);
    this->get_parameter("gpu_device_id", gpu_device_id_);
    int64_t trt_max_workspace_size_int64;
    this->get_parameter("trt_max_workspace_size", trt_max_workspace_size_int64);
    trt_max_workspace_size_ = static_cast<size_t>(trt_max_workspace_size_int64);
    this->get_parameter("trt_fp16_enable", trt_fp16_enable_);
    this->get_parameter("enable_profiling", enable_profiling_);
    this->get_parameter("profiling_print_interval", profiling_print_interval_);
    // Get ROS interface mode parameters
    this->get_parameter("use_ros_topics", use_ros_topics_);
    this->get_parameter("simulator_mode", simulator_mode_);
    this->get_parameter("sensor_imu_topic", sensor_imu_topic_);
    this->get_parameter("sensor_joint_state_topic", sensor_joint_state_topic_);
    this->get_parameter("joint_command_topic", joint_command_topic_);
    
    // Get default control mode and set is_joy_control_
    std::string default_control_mode;
    this->get_parameter("default_control_mode", default_control_mode);
    if (default_control_mode == "joy") {
        is_joy_control_.store(true);
        RCLCPP_INFO(this->get_logger(), "Default control mode: Joystick");
    } else if (default_control_mode == "cmd_vel") {
        is_joy_control_.store(false);
        RCLCPP_INFO(this->get_logger(), "Default control mode: /cmd_vel");
    } else {
        RCLCPP_WARN(this->get_logger(), "Unknown default_control_mode '%s', defaulting to /cmd_vel", default_control_mode.c_str());
        is_joy_control_.store(false);
    }

    model_path_ = std::string(ROOT_DIR) + "models/" + model_name_;
    motion_path_ = std::string(ROOT_DIR) + "motions/" + motion_name_;
    motion_model_path_ = std::string(ROOT_DIR) + "models/" + motion_model_name_;
    RCLCPP_INFO(this->get_logger(), "model_path: %s", model_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "motion_path: %s", motion_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "motion_model_path: %s", motion_model_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "act_alpha: %f", act_alpha_);
    RCLCPP_INFO(this->get_logger(), "gyro_alpha: %f", gyro_alpha_);
    RCLCPP_INFO(this->get_logger(), "angle_alpha: %f", angle_alpha_);
    RCLCPP_INFO(this->get_logger(), "intra_threads: %d", intra_threads_);
    RCLCPP_INFO(this->get_logger(), "use_interrupt: %s", use_interrupt_ ? "true" : "false");
    RCLCPP_INFO(this->get_logger(), "use_beyondmimic: %s", use_beyondmimic_ ? "true" : "false");
    RCLCPP_INFO(this->get_logger(), "obs_num: %d", obs_num_);
    RCLCPP_INFO(this->get_logger(), "perception_obs_num: %d", perception_obs_num_);
    RCLCPP_INFO(this->get_logger(), "perception_obs_topic: %s", perception_obs_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "joint_num: %d", joint_num_);
    RCLCPP_INFO(this->get_logger(), "decimation: %d", decimation_);
    RCLCPP_INFO(this->get_logger(), "dt: %f", dt_);
    RCLCPP_INFO(this->get_logger(), "obs_scales_lin_vel: %f", obs_scales_lin_vel_);
    RCLCPP_INFO(this->get_logger(), "obs_scales_ang_vel: %f", obs_scales_ang_vel_);
    RCLCPP_INFO(this->get_logger(), "obs_scales_dof_pos: %f", obs_scales_dof_pos_);
    RCLCPP_INFO(this->get_logger(), "obs_scales_dof_vel: %f", obs_scales_dof_vel_);
    RCLCPP_INFO(this->get_logger(), "obs_scales_gravity_b: %f", obs_scales_gravity_b_);
    RCLCPP_INFO(this->get_logger(), "action_scale: %f", action_scale_);
    RCLCPP_INFO(this->get_logger(), "clip_actions: %f", clip_actions_);

    print_vector("clip_cmd", clip_cmd_);
    print_vector("kp", kp_);
    print_vector("kd", kd_);
    print_vector("motor_sign", motor_sign_);
    print_vector("close_chain_motor_id", close_chain_motor_id_);
    print_vector("joint_default_angle", joint_default_angle_);
    print_vector("joint_limits", joint_limits_);
    print_vector("usd2urdf", usd2urdf_);
    RCLCPP_INFO(this->get_logger(), "gravity_z_upper: %f", gravity_z_upper_);

    print_vector("motor_id", motor_id_);
    print_vector("motor_model", motor_model_);
    print_vector("motor_interface", motor_interface_);
    RCLCPP_INFO(this->get_logger(), "motor_type: %s", motor_type_.c_str());
    RCLCPP_INFO(this->get_logger(), "motor_interface_type: %s", motor_interface_type_.c_str());
    print_vector("motor_num", motor_num_);
    RCLCPP_INFO(this->get_logger(), "master_id_offset: %d", master_id_offset_);

    RCLCPP_INFO(this->get_logger(), "imu_id: %d", imu_id_);
    RCLCPP_INFO(this->get_logger(), "imu_type: %s", imu_type_.c_str());
    RCLCPP_INFO(this->get_logger(), "imu_interface: %s", imu_interface_.c_str());
    RCLCPP_INFO(this->get_logger(), "imu_interface_type: %s", imu_interface_type_.c_str());
    RCLCPP_INFO(this->get_logger(), "baudrate: %d", baudrate_);
    RCLCPP_INFO(this->get_logger(), "execution_provider: %s", execution_provider_.c_str());
    if (execution_provider_ == "cuda" || execution_provider_ == "tensorrt") {
        RCLCPP_INFO(this->get_logger(), "gpu_device_id: %d", gpu_device_id_);
        if (execution_provider_ == "tensorrt") {
            RCLCPP_INFO(this->get_logger(), "trt_max_workspace_size: %zu bytes (%.2f GB)", 
                       trt_max_workspace_size_, trt_max_workspace_size_ / (1024.0 * 1024.0 * 1024.0));
            RCLCPP_INFO(this->get_logger(), "trt_fp16_enable: %s", trt_fp16_enable_ ? "true" : "false");
        }
    }
    RCLCPP_INFO(this->get_logger(), "enable_profiling: %s", enable_profiling_ ? "true" : "false");
    if (enable_profiling_) {
        RCLCPP_INFO(this->get_logger(), "profiling_print_interval: %d", profiling_print_interval_);
    }
}

void InferenceNode::subs_joy_callback(const std::shared_ptr<sensor_msgs::msg::Joy> msg) {
    if (is_joy_control_){
        std::unique_lock<std::mutex> lock(cmd_mutex_);
        cmd_vel_[0] = std::clamp(msg->axes[3] * clip_cmd_[1], clip_cmd_[0], clip_cmd_[1]);
        cmd_vel_[1] = std::clamp(msg->axes[2] * clip_cmd_[3], clip_cmd_[2], clip_cmd_[3]);
            if (msg->buttons[6] == 1) {
            cmd_vel_[2] = std::clamp(msg->buttons[6] * clip_cmd_[5], clip_cmd_[4], clip_cmd_[5]);
            } else if (msg->buttons[7] == 1) {
            cmd_vel_[2] = std::clamp(-msg->buttons[7] * clip_cmd_[5], clip_cmd_[4], clip_cmd_[5]);
            } else {
            cmd_vel_[2] = 0.0;
        }
    }
    if ((msg->buttons[0] == 1 && msg->buttons[0] != last_button0_)) {
        if(is_running_.load()){
            reset();
            RCLCPP_INFO(this->get_logger(), "Inference paused");
        }
        if (is_init_.load()){
            deinit_motors();
            RCLCPP_INFO(this->get_logger(), "Motors deinitialized");
        } else {
            init_motors();

            RCLCPP_INFO(this->get_logger(), "Motors initialized");
        }
    }
    if (msg->buttons[1] == 1 && msg->buttons[1] != last_button1_) {
        if (is_running_.load()){
            reset();
            RCLCPP_INFO(this->get_logger(), "Inference paused");
        }
        if (!is_init_.load()){
            RCLCPP_WARN(this->get_logger(), "Motors are not initialized!");
        } else {
            reset_motors();
            RCLCPP_INFO(this->get_logger(), "Motors reset");
        }
    }
    if (msg->buttons[2] == 1 && msg->buttons[2] != last_button2_) {
        is_running_.store(!is_running_.load());
        RCLCPP_INFO(this->get_logger(), "Inference %s", is_running_.load() ? "started" : "paused");
    }
    if (msg->buttons[3] == 1 && msg->buttons[3] != last_button3_) {
        is_joy_control_.store(!is_joy_control_);
        RCLCPP_INFO(this->get_logger(), "Controlled by %s", is_joy_control_.load() ? "joy" : "/cmd_vel");
    }
    if (use_interrupt_ || use_beyondmimic_) {
        if (msg->buttons[4] == 1 && msg->buttons[4] != last_button4_) {
            if(use_interrupt_){
                is_interrupt_.store(!is_interrupt_.load());
                RCLCPP_INFO(this->get_logger(), "Interrupt mode %s", is_interrupt_.load() ? "enabled" : "disabled");
            }
            if(use_beyondmimic_){
                is_running_.store(false);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                is_beyondmimic_.store(!is_beyondmimic_.load());
                bool is_beyondmimic = is_beyondmimic_.load();
                active_ctx_ = is_beyondmimic ? motion_ctx_.get() : normal_ctx_.get();
                int obs_num = is_beyondmimic ? motion_obs_num_ : obs_num_;
                obs_.resize(obs_num);
                std::fill(obs_.begin(), obs_.end(), 0.0f);
                std::fill(joint_obs_.begin(), joint_obs_.end(), 0.0f);
                std::fill(motion_pos_.begin(), motion_pos_.end(), 0.0f);
                std::fill(motion_vel_.begin(), motion_vel_.end(), 0.0f);
                std::fill(cmd_vel_.begin(), cmd_vel_.end(), 0.0f);
                std::fill(quat_.begin(), quat_.end(), 0.0f);
                std::fill(ang_vel_.begin(), ang_vel_.end(), 0.0f);
                std::fill(active_ctx_->input_buffer.begin(), active_ctx_->input_buffer.end(), 0.0f);
                std::fill(active_ctx_->output_buffer.begin(), active_ctx_->output_buffer.end(), 0.0f);
                std::fill(act_.begin(), act_.end(), 0.0f);
                std::fill(last_act_.begin(), last_act_.end(), 0.0f);
                is_first_frame_ = true;
                motion_frame_ = 0;
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                is_running_.store(true);
                RCLCPP_INFO(this->get_logger(), "Beyondmimic mode %s", is_beyondmimic ? "enabled" : "disabled");
            }
        }
        last_button4_ = msg->buttons[4];
    }
    last_button0_ = msg->buttons[0];
    last_button1_ = msg->buttons[1];
    last_button2_ = msg->buttons[2];
    last_button3_ = msg->buttons[3];
}

void InferenceNode::subs_cmd_callback(const std::shared_ptr<geometry_msgs::msg::Twist> msg){
    if(!is_joy_control_){
        std::unique_lock<std::mutex> lock(cmd_mutex_);
        cmd_vel_[0] = std::clamp(msg->linear.x, clip_cmd_[0], clip_cmd_[1]);
        cmd_vel_[1] = std::clamp(msg->linear.y, clip_cmd_[2], clip_cmd_[3]);
        cmd_vel_[2] = std::clamp(msg->angular.z, clip_cmd_[4], clip_cmd_[5]);
    }
}

void InferenceNode::subs_elevation_callback(const std::shared_ptr<std_msgs::msg::Float32MultiArray> msg){
    if(use_attn_enc_){
        std::unique_lock<std::mutex> lock(perception_mutex_);
        for(int i = 0; i < perception_obs_num_; i++){
            perception_obs_[i] = msg->data[i];
        }
    }
}

void InferenceNode::subs_joint_state_callback(const std::shared_ptr<sensor_msgs::msg::JointState> msg){
    if(use_interrupt_ && is_interrupt_.load()){
        std::unique_lock<std::mutex> lock(interrupt_mutex_);
        for(size_t i = 0; i < 10; i++){
            interrupt_action_[i] = msg->position[i];
        }
    }
}

// ROS 接口模式的回调函数
void InferenceNode::sensor_imu_callback(const std::shared_ptr<sensor_msgs::msg::Imu> msg){
    std::lock_guard<std::mutex> lock(imu_mutex_);
    // 更新IMU数据缓存
    quat_[0] = msg->orientation.w;
    quat_[1] = msg->orientation.x;
    quat_[2] = msg->orientation.y;
    quat_[3] = msg->orientation.z;
    ang_vel_[0] = msg->angular_velocity.x;
    ang_vel_[1] = msg->angular_velocity.y;
    ang_vel_[2] = msg->angular_velocity.z;
}

void InferenceNode::sensor_joint_state_callback(const std::shared_ptr<sensor_msgs::msg::JointState> msg){
    std::lock_guard<std::mutex> lock(motor_mutex_);
    // 更新电机状态缓存
    size_t msg_size = std::min(msg->position.size(), static_cast<size_t>(joint_num_));
    for (size_t i = 0; i < msg_size; i++) {
        joint_obs_[i] = msg->position[i];
        if (i < msg->velocity.size()) {
            joint_obs_[joint_num_ + i] = msg->velocity[i];
        }
        if (i < msg->effort.size()) {
            joint_torques_[i] = msg->effort[i];
        }
    }
}

void InferenceNode::reset_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (is_running_.load()) {
        response->success = false;
        response->message = "Inference is running, cannot reset motors.";
        return;
    }
    if (!is_init_.load()) {
        response->success = false;
        response->message = "Motors are not initialized, cannot reset motors.";
        return;
    }
    try {
        reset_motors();
        response->success = true;
        response->message = "Motors reset successfully";
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::read_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!is_init_.load()) {
        response->success = false;
        response->message = "Motors are not initialized, cannot read motors.";
        return;
    }
    try {
        read_motors();
        response->success = true;
        response->message = "Motors read successfully";
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::set_zeros_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!is_init_.load()) {
        response->success = false;
        response->message = "Motors are not initialized, cannot set zeros.";
        return;
    }
    if (is_running_.load()) {
        response->success = false;
        response->message = "Inference is running, cannot set zeros.";
        return;
    }
    try {
        set_zeros();
        response->success = true;
        response->message = "Zeros set successfully";
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::clear_errors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    try {
        clear_errors();
        response->success = true;
        response->message = "Errors cleared successfully";
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::init_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (is_init_.load()) {
        response->success = false;
        response->message = "Motors are already initialized, cannot init motors.";
        return;
    }
    try {
        init_motors();
        response->success = true;
        response->message = "Motors initialized successfully";
        
        // 在 simulator 模式下，自动启动推理（如果尚未运行）
        if (simulator_mode_ && !is_running_.load()) {
            // 确保所有资源都已初始化
            if (!joint_command_publisher_) {
                RCLCPP_WARN(this->get_logger(), "Cannot auto-start inference: joint_command_publisher_ not initialized");
                response->message += ". Warning: Cannot auto-start inference (publisher not ready)";
            } else if (act_.empty() || joint_obs_.empty()) {
                RCLCPP_WARN(this->get_logger(), "Cannot auto-start inference: arrays not initialized (act_.size()=%zu, joint_obs_.size()=%zu)", 
                           act_.size(), joint_obs_.size());
                response->message += ". Warning: Cannot auto-start inference (arrays not ready)";
            } else {
                // 短暂延迟，确保所有回调都已处理
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                is_running_.store(true);
                response->message += ". Inference started automatically (simulator mode)";
                RCLCPP_INFO(this->get_logger(), "Inference started automatically after motors initialization (simulator mode)");
            }
        }
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::deinit_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!is_init_.load()) {
        response->success = false;
        response->message = "Motors are not initialized, cannot deinit motors.";
        return;
    }
    try {
        deinit_motors();
        response->success = true;
        response->message = "Motors deinitialized successfully";
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
    }
}

void InferenceNode::start_inference_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (is_running_.load()) {
        response->success = false;
        response->message = "Inference is already running!";
        return;
    }
    is_running_.store(true);
    response->success = true;
    response->message = "Inference started";
}

void InferenceNode::stop_inference_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                       std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!is_running_.load()) {
        response->success = false;
        response->message = "Inference is already stopped!";
        return;
    }
    is_running_.store(false);
    response->success = true;
    response->message = "Inference stopped";
}

void InferenceNode::publish_joint_states() {
    // 安全检查：确保发布器已创建（仅在直接硬件访问模式下创建）
    if (!joint_state_publisher_) {
        RCLCPP_WARN_ONCE(this->get_logger(), "publish_joint_states called but publisher not created (ROS topics mode?)");
        return;
    }
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = this->now();
    for (int i = 0; i < joint_num_; i++) {
        msg.name.push_back("joint_" + std::to_string(i+1));
        msg.position.push_back(joint_obs_[i]);
        msg.velocity.push_back(joint_obs_[joint_num_ + i]);
        msg.effort.push_back(joint_torques_[i]);
    }
    joint_state_publisher_->publish(msg);
}

void InferenceNode::publish_action() {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = this->now();
    for (int i = 0; i < joint_num_; i++) {
        msg.name.push_back("action_" + std::to_string(i+1));
        msg.position.push_back(act_[i]);
    }
    action_publisher_->publish(msg);
}

void InferenceNode::publish_imu() {
    // 安全检查：确保发布器已创建（仅在直接硬件访问模式下创建）
    if (!imu_publisher_) {
        RCLCPP_WARN_ONCE(this->get_logger(), "publish_imu called but publisher not created (ROS topics mode?)");
        return;
    }
    auto msg = sensor_msgs::msg::Imu();
    msg.header.stamp = this->now();
    msg.orientation.w = quat_[0];
    msg.orientation.x = quat_[1];
    msg.orientation.y = quat_[2];
    msg.orientation.z = quat_[3];
    msg.angular_velocity.x = ang_vel_[0];
    msg.angular_velocity.y = ang_vel_[1];
    msg.angular_velocity.z = ang_vel_[2];
    imu_publisher_->publish(msg);
}