#include "inference_node.hpp"
#include <cstddef>  // for SIZE_MAX
#include <climits>  // for SIZE_MAX (fallback)
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

void InferenceNode::setup_model(std::unique_ptr<ModelContext>& ctx, std::string model_path, int input_size){
    if (!ctx) {
        ctx = std::make_unique<ModelContext>();
    }

    Ort::SessionOptions session_options;
    session_options.DisablePerSessionThreads();
    session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    
    // Configure execution provider based on configuration
    if (execution_provider_ == "cuda") {
        try {
            OrtCUDAProviderOptions cuda_options{};
            cuda_options.device_id = gpu_device_id_;
            cuda_options.arena_extend_strategy = 0;
            cuda_options.gpu_mem_limit = SIZE_MAX;
            cuda_options.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchExhaustive;
            cuda_options.do_copy_in_default_stream = 1;
            session_options.AppendExecutionProvider_CUDA(cuda_options);
            RCLCPP_INFO(this->get_logger(), "Using CUDA execution provider on device %d", gpu_device_id_);
        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "Failed to enable CUDA execution provider: %s", e.what());
            RCLCPP_WARN(this->get_logger(), "CUDA provider may require additional libraries. Falling back to CPU.");
            session_options.EnableCpuMemArena();
            session_options.EnableMemPattern();
        }
    } else if (execution_provider_ == "tensorrt") {
        try {
            OrtTensorRTProviderOptions trt_options{};
            trt_options.device_id = gpu_device_id_;
            trt_options.trt_max_workspace_size = trt_max_workspace_size_;
            trt_options.trt_fp16_enable = trt_fp16_enable_ ? 1 : 0;
            trt_options.trt_int8_enable = 0;
            trt_options.trt_max_partition_iterations = 1000;
            trt_options.trt_min_subgraph_size = 1;
            trt_options.has_user_compute_stream = 0;
            trt_options.user_compute_stream = nullptr;
            session_options.AppendExecutionProvider_TensorRT(trt_options);
            RCLCPP_INFO(this->get_logger(), "Using TensorRT execution provider on device %d (FP16: %s, workspace: %.2f GB)", 
                       gpu_device_id_, trt_fp16_enable_ ? "enabled" : "disabled",
                       trt_max_workspace_size_ / (1024.0 * 1024.0 * 1024.0));
        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "Failed to enable TensorRT execution provider: %s. Falling back to CPU.", e.what());
            session_options.EnableCpuMemArena();
            session_options.EnableMemPattern();
        }
    } else {
        // Default to CPU
        session_options.EnableCpuMemArena();
        session_options.EnableMemPattern();
        RCLCPP_INFO(this->get_logger(), "Using CPU execution provider");
    }
    
    ctx->session = std::make_unique<Ort::Session>(*env_, model_path.c_str(), session_options);
    
    ctx->num_inputs = ctx->session->GetInputCount();
    ctx->input_names.resize(ctx->num_inputs);
    ctx->input_buffer.resize(input_size);

    for (size_t i = 0; i < ctx->num_inputs; i++) {
        Ort::AllocatedStringPtr input_name = ctx->session->GetInputNameAllocated(i, allocator_);
        ctx->input_names[i] = input_name.get();
        auto type_info = ctx->session->GetInputTypeInfo(i);
        ctx->input_shape = type_info.GetTensorTypeAndShapeInfo().GetShape();
        if (ctx->input_shape[0] == -1) ctx->input_shape[0] = 1;
    }

    ctx->num_outputs = ctx->session->GetOutputCount();
    ctx->output_names.resize(ctx->num_outputs);
    ctx->output_buffer.resize(joint_num_);

    for (size_t i = 0; i < ctx->num_outputs; i++) {
        Ort::AllocatedStringPtr output_name = ctx->session->GetOutputNameAllocated(i, allocator_);
        ctx->output_names[i] = output_name.get();
        auto type_info = ctx->session->GetOutputTypeInfo(i);
        ctx->output_shape = type_info.GetTensorTypeAndShapeInfo().GetShape();
    }

    ctx->input_names_raw = std::vector<const char *>(ctx->num_inputs, nullptr);
    ctx->output_names_raw = std::vector<const char *>(ctx->num_outputs, nullptr);
    for (size_t i = 0; i < ctx->num_inputs; i++) {
        ctx->input_names_raw[i] = ctx->input_names[i].c_str();
    }
    for (size_t i = 0; i < ctx->num_outputs; i++) {
        ctx->output_names_raw[i] = ctx->output_names[i].c_str();
    }

    // Use CPU memory for tensors (data will be copied to GPU if needed)
    ctx->memory_info = std::make_unique<Ort::MemoryInfo>(Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator, OrtMemTypeCPU));
    
    ctx->input_tensor = std::make_unique<Ort::Value>(Ort::Value::CreateTensor<float>(
        *ctx->memory_info, ctx->input_buffer.data(), ctx->input_buffer.size(), ctx->input_shape.data(), ctx->input_shape.size()));
        
    ctx->output_tensor = std::make_unique<Ort::Value>(Ort::Value::CreateTensor<float>(
        *ctx->memory_info, ctx->output_buffer.data(), ctx->output_buffer.size(), ctx->output_shape.data(), ctx->output_shape.size()));
}

void InferenceNode::setup_motors(){
    size_t count = 0;
    motors_.resize(joint_num_);
    for (size_t i = 0; i < motor_interface_.size(); ++i){
        for (size_t j = 0; j < motor_num_[i]; ++j){
            motors_[count] = MotorDriver::create_motor(motor_id_[count], motor_interface_type_, motor_interface_[i], motor_type_, motor_model_[count], master_id_offset_);
            count += 1;
        }
    }
}

void InferenceNode::setup_imu(){
    imu_ = IMUDriver::create_imu(imu_id_, imu_interface_type_, imu_interface_, imu_type_, baudrate_);
}

void InferenceNode::reset() {
    is_running_.store(false);
    std::fill(obs_.begin(), obs_.end(), 0.0f);
    std::fill(joint_obs_.begin(), joint_obs_.end(), 0.0f);
    std::fill(motion_pos_.begin(), motion_pos_.end(), 0.0f);
    std::fill(motion_vel_.begin(), motion_vel_.end(), 0.0f);
    std::fill(cmd_vel_.begin(), cmd_vel_.end(), 0.0f);
    // 单位四元数 (w,x,y,z)=(1,0,0,0)，避免零四元数导致 gravity_b 计算异常（obs_[3:6] 超出 [-1,1]）
    quat_[0] = 1.0f; quat_[1] = 0.0f; quat_[2] = 0.0f; quat_[3] = 0.0f;
    std::fill(ang_vel_.begin(), ang_vel_.end(), 0.0f);
    if (active_ctx_) {
        std::fill(active_ctx_->input_buffer.begin(), active_ctx_->input_buffer.end(), 0.0f);
        std::fill(active_ctx_->output_buffer.begin(), active_ctx_->output_buffer.end(), 0.0f);
    }
    // 初始化 act_ 和 last_act_ 为 0
    std::fill(act_.begin(), act_.end(), 0.0f);
    std::fill(last_act_.begin(), last_act_.end(), 0.0f);
    std::fill(joint_torques_.begin(), joint_torques_.end(), 0.0f);
    is_first_frame_ = true;
    motion_frame_ = 0;
    is_interrupt_.store(false);
    is_beyondmimic_.store(false);
    if(use_interrupt_){
        std::fill(interrupt_action_.begin(), interrupt_action_.end(), 0.0f);
    }
    if(use_attn_enc_){
        std::fill(perception_obs_.begin(), perception_obs_.end(), 0.0f);
    }
}

void InferenceNode::apply_action() {
    if(!is_running_.load() || !is_init_.load()){
        return;
    }

    // 安全检查：确保数组已初始化
    if (act_.empty() || last_act_.empty() || act_.size() != joint_num_) {
        RCLCPP_WARN_ONCE(this->get_logger(), "apply_action: act_ array not properly initialized (size=%zu, joint_num_=%zu)", 
                        act_.size(), joint_num_);
        return;
    }
    
    // 等待推理至少完成一次：检查 act_ 是否已被更新（不全为0）
    // 如果 act_ 全为0，说明推理还没完成，不发布命令
    bool has_non_zero = false;
    {
        std::unique_lock<std::mutex> lock(act_mutex_);
        for (size_t i = 0; i < act_.size(); i++) {
            if (std::abs(act_[i]) > 1e-6f) {  // 检查是否非零（考虑浮点误差）
                has_non_zero = true;
                break;
            }
        }
    }
    if (!has_non_zero) {
        return;  // act_ 还是初始值0，推理还没完成，不发布命令
    }

    // 静态计数器，用于打印前3个周期的调试信息
    static int apply_count = 0;
    apply_count++;

    std::vector<float> motor_target;
    {
        std::unique_lock<std::mutex> lock(act_mutex_);
        for (size_t i = 0; i < act_.size(); i++) {
            act_[i] = act_alpha_ * act_[i] + (1 - act_alpha_) * last_act_[i];
        }
        last_act_ = act_;
        motor_target = act_;
        
        // 打印前3个周期的 act_ 和 motor_target 值（前5个关节）
        if (apply_count <= 3) {
            RCLCPP_INFO(this->get_logger(), "=== apply_action() Cycle %d ===", apply_count);
            size_t print_count = std::min(static_cast<size_t>(5), act_.size());
            for (size_t i = 0; i < print_count; i++) {
                std::string joint_name = (i < joint_names_.size()) ? joint_names_[i] : ("joint_" + std::to_string(i + 1));
                RCLCPP_INFO(this->get_logger(), "  [%zu] %s: act_=%.4f, motor_target=%.4f, joint_default_angle=%.4f", 
                           i, joint_name.c_str(), act_[i], motor_target[i], 
                           (i < joint_default_angle_.size()) ? joint_default_angle_[i] : 0.0);
            }
            if (act_.size() > 5) {
                RCLCPP_INFO(this->get_logger(), "  ... (showing first 5 joints, total %zu joints)", act_.size());
            }
        }
    }

    if(use_interrupt_ && is_interrupt_.load()){
        std::unique_lock<std::mutex> lock(interrupt_mutex_);
        // 安全检查：确保 motor_target 有足够的空间
        if (motor_target.size() >= 24) {  // 14 + 10 = 24
            for (size_t i = 0; i < 10; i++) {
                motor_target[14 + i] = interrupt_action_[i];
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "motor_target size (%zu) is too small for interrupt action", motor_target.size());
        }
    }

    // 根据模式选择电机访问方式
    if (use_ros_topics_) {
        // ROS 接口模式：
        // 1. 电机状态已在 sensor_joint_state_callback 中更新到 joint_obs_
        // 2. 发布控制命令到 ROS 话题
        
        {
            std::unique_lock<std::mutex> lock(motor_mutex_);
            // joint_obs_ 和 joint_torques_ 已在回调中更新
            
            // 安全检查：确保数组已初始化
            if (joint_obs_.size() < joint_num_ * 2 || joint_torques_.size() < joint_num_) {
                RCLCPP_WARN_ONCE(this->get_logger(), "apply_action: joint arrays not properly initialized (joint_obs_.size()=%zu, joint_torques_.size()=%zu, joint_num_=%zu)",
                                joint_obs_.size(), joint_torques_.size(), joint_num_);
                return;
            }
            
            // 仿真模式下不做闭链转力矩：sim_mujoco 期望全部关节为位置目标并自行 PD；闭链转力矩仅用于真实电机
            if (!simulator_mode_ && !close_chain_motor_id_.empty()){
                // 安全检查：确保 motor_target 大小足够
                if (motor_target.size() < static_cast<size_t>(joint_num_)) {
                    RCLCPP_WARN_ONCE(this->get_logger(), "apply_action: motor_target size (%zu) < joint_num_ (%d)", 
                                    motor_target.size(), joint_num_);
                    return;
                }
                // 调试：打印 process_close_chain 前后的值（闭链关节）
                if (apply_count <= 3) {
                    RCLCPP_INFO(this->get_logger(), "=== Before process_close_chain (close chain joints) ===");
                    for (auto urdf_idx : close_chain_motor_id_) {
                        int mj = (urdf_idx >= 0 && urdf_idx < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[urdf_idx] : urdf_idx;
                        if (mj >= 0 && static_cast<size_t>(mj) < motor_target.size() &&
                            static_cast<size_t>(urdf_idx) < joint_names_.size()) {
                            std::string joint_name = joint_names_[urdf_idx];
                            RCLCPP_INFO(this->get_logger(), "  [policy=%d,mj=%d] %s: motor_target=%.4f", urdf_idx, mj, joint_name.c_str(), motor_target[mj]);
                        }
                    }
                }
                process_close_chain(joint_obs_.data(), joint_obs_.data() + joint_num_, 
                                  joint_torques_.data(), motor_target.data(), false);
                // 调试：打印 process_close_chain 后的值（闭链关节）
                if (apply_count <= 3) {
                    RCLCPP_INFO(this->get_logger(), "=== After process_close_chain (close chain joints) ===");
                    for (auto urdf_idx : close_chain_motor_id_) {
                        int mj = (urdf_idx >= 0 && urdf_idx < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[urdf_idx] : urdf_idx;
                        if (mj >= 0 && static_cast<size_t>(mj) < motor_target.size() &&
                            static_cast<size_t>(urdf_idx) < joint_names_.size()) {
                            std::string joint_name = joint_names_[urdf_idx];
                            RCLCPP_INFO(this->get_logger(), "  [policy=%d,mj=%d] %s: motor_target=%.4f (converted to torque)", urdf_idx, mj, joint_name.c_str(), motor_target[mj]);
                        }
                    }
                }
            }
        }
        
        // 发布控制命令
        if (!joint_command_publisher_) {
            RCLCPP_ERROR(this->get_logger(), "joint_command_publisher_ is null! Cannot publish command.");
            return;
        }
        // 安全检查：确保 motor_target 大小正确
        if (motor_target.size() < joint_num_) {
            RCLCPP_WARN_ONCE(this->get_logger(), "apply_action: motor_target size (%zu) < joint_num_ (%zu)", 
                            motor_target.size(), joint_num_);
            return;
        }
        
        auto cmd_msg = sensor_msgs::msg::JointState();
        cmd_msg.header.stamp = this->now();
        for (size_t i = 0; i < joint_num_; i++) {
            // 使用实际的关节名称（如果可用），否则使用通用名称
            if (i < joint_names_.size()) {
                cmd_msg.name.push_back(joint_names_[i]);
            } else {
                cmd_msg.name.push_back("joint_" + std::to_string(i + 1));
            }
            cmd_msg.position.push_back(motor_target[i]);
        }
        joint_command_publisher_->publish(cmd_msg);
        
        // 打印前3个周期的 /joint_command 话题值（前5个关节）
        if (apply_count <= 3) {
            RCLCPP_INFO(this->get_logger(), "=== apply_action() /joint_command topic Cycle %d ===", apply_count);
            size_t print_count = std::min(static_cast<size_t>(5), motor_target.size());
            for (size_t i = 0; i < print_count; i++) {
                std::string joint_name = (i < joint_names_.size()) ? joint_names_[i] : ("joint_" + std::to_string(i + 1));
                RCLCPP_INFO(this->get_logger(), "  [%zu] %s: motor_target[i]=%.4f (after smoothing, act_alpha=%.3f)", 
                           i, joint_name.c_str(), motor_target[i], act_alpha_);
            }
            if (motor_target.size() > 5) {
                RCLCPP_INFO(this->get_logger(), "  ... (showing first 5 joints, total %zu joints)", motor_target.size());
            }
        }
        
    } else {
        // 直接硬件访问模式（原有逻辑）
        {
            std::unique_lock<std::mutex> lock(joint_mutex_);
            std::vector<std::function<void()>> tasks;
            size_t count = 0;
            exec_motors_parallel([this](std::shared_ptr<MotorDriver>& motor, int idx) {
                joint_obs_[idx] = motor->get_motor_pos() * motor_sign_[idx];
                joint_obs_[joint_num_ + idx] = motor->get_motor_spd() * motor_sign_[idx];
                joint_torques_[idx] = motor->get_motor_current() * motor_sign_[idx];
                if (motor->get_response_count() > offline_threshold_) {
                    RCLCPP_FATAL(this->get_logger(), "Motor ID %d is offline! Shutting down...", idx);
                    rclcpp::shutdown();
                }
            });

            if (!close_chain_motor_id_.empty()){
                process_close_chain(joint_obs_.data(), joint_obs_.data() + joint_num_, 
                                  joint_torques_.data(), motor_target.data(), false);
            }
            
            // 直接硬件模式：读取后立即发布（数据更及时）
            // ROS topics 模式下不发布，数据由 motors_node 发布
            if (!use_ros_topics_) {
                publish_joint_states();
            }
        }

        // 根据配置的控制模式发送命令
        exec_motors_parallel([this, &motor_target](std::shared_ptr<MotorDriver>& motor, int idx) {
            // idx 是 URDF 索引，close_chain_motor_id_ 也是 URDF 索引，直接判断
            bool is_close_chain = std::find(close_chain_motor_id_.begin(), close_chain_motor_id_.end(), idx) 
                                != close_chain_motor_id_.end();
            
            if (motor_control_mode_ == "MIT") {
                // MIT 阻抗控制模式（默认）
                if (!is_close_chain) {
                    motor->motor_mit_cmd(motor_target[idx] * motor_sign_[idx], 0.0f, kp_[idx], kd_[idx], 0.0f);
                } else {
                    motor->motor_mit_cmd(0.0f, 0.0f, 0.0f, 0.0f, motor_target[idx] * motor_sign_[idx]);
                }
            } else if (motor_control_mode_ == "POS") {
                // 位置控制模式
                motor->motor_pos_cmd(motor_target[idx] * motor_sign_[idx], motor_max_speed_, false);
            } else if (motor_control_mode_ == "SPD") {
                // 速度控制模式（不常用）
                motor->motor_spd_cmd(motor_target[idx] * motor_sign_[idx]);
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Unknown motor_control_mode: %s, using MIT mode", motor_control_mode_.c_str());
                motor->motor_mit_cmd(motor_target[idx] * motor_sign_[idx], 0.0f, kp_[idx], kd_[idx], 0.0f);
            }
            
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        });
    }
}

void InferenceNode::inference() {
    pthread_setname_np(pthread_self(), "inference");
    struct sched_param sp{}; sp.sched_priority = 65;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    auto period = std::chrono::microseconds(static_cast<long long>(dt_ * 1000 * 1000 * decimation_));

    static int inference_cycle = 0;
    while(rclcpp::ok()){
        auto loop_start = std::chrono::steady_clock::now();
        if(!is_running_.load()){
            std::this_thread::sleep_for(period);
            continue;
        }
        inference_cycle++;

        int offset = 0;

        if(is_beyondmimic_.load()){
            motion_pos_ = motion_loader_->get_pos(motion_frame_);
            motion_vel_ = motion_loader_->get_vel(motion_frame_);
            motion_frame_ += 1;
            if(motion_frame_ >= motion_loader_->get_num_frames()){
                motion_frame_ = motion_loader_->get_num_frames() - 1;
            }
            for(int i = 0; i < joint_num_; i++){
                obs_[i + offset] = motion_pos_[i];
                obs_[i + joint_num_ + offset] = motion_vel_[i];
            }
            offset += joint_num_ * 2;
        }

        // 读取并处理 IMU 数据（根据模式选择数据来源）
        {
            // 在整个读取和处理期间持有锁（ROS 模式）或不需要锁（直接硬件模式）
            std::unique_lock<std::mutex> lock(imu_mutex_, std::defer_lock);
            
            if (use_ros_topics_) {
                // ROS 接口模式：需要加锁保护 ang_vel_ 和 quat_
                lock.lock();
                // ang_vel_ 和 quat_ 已在 sensor_imu_callback 中更新
                // ROS 模式下不需要发布，imu_node 已经发布了
            } else {
                // 直接硬件访问模式：读取硬件数据并发布（不需要锁）
                ang_vel_ = imu_->get_ang_vel();
                quat_ = imu_->get_quat();
                publish_imu();  // 直接硬件模式下需要发布 IMU 数据
            }
            
            // 处理 IMU 数据（两种模式共用，ROS 模式下在锁保护中）
            for (int i = 0; i < 3; i++) {
                obs_[i + offset] = ang_vel_[i] * obs_scales_ang_vel_;
            }
            offset += 3;
            Eigen::Quaternionf q_b2w(quat_[0], quat_[1], quat_[2], quat_[3]);
            Eigen::Vector3f gravity_w(0.0f, 0.0f, -1.0f);
            Eigen::Quaternionf q_w2b = q_b2w.inverse();
            Eigen::Vector3f gravity_b = q_w2b * gravity_w;
            if (gravity_b.z() > gravity_z_upper_){
                if (simulator_mode_) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 15000,
                                        "Robot fell down in simulator! (gravity_b.z=%.3f > %.3f). Continuing...",
                                        gravity_b.z(), gravity_z_upper_);
                } else {
                    // 真实硬件模式：安全退出（防止硬件损坏）
                    RCLCPP_FATAL(this->get_logger(), "Robot fell down! Shutting down...");
                    rclcpp::shutdown();
                    return;
                }
            }
            obs_[0 + offset] = gravity_b.x() * obs_scales_gravity_b_;
            obs_[1 + offset] = gravity_b.y() * obs_scales_gravity_b_;
            obs_[2 + offset] = gravity_b.z() * obs_scales_gravity_b_;
            offset += 3;
        } // ← ROS 模式下在这里解锁

        if (!is_beyondmimic_.load()){
            std::unique_lock<std::mutex> lock(cmd_mutex_);
            obs_[0 + offset] = cmd_vel_[0] * obs_scales_lin_vel_;
            obs_[1 + offset] = cmd_vel_[1] * obs_scales_lin_vel_;
            obs_[2 + offset] = cmd_vel_[2] * obs_scales_ang_vel_;
            offset += 3;
        }

        {
            std::unique_lock<std::mutex> lock(joint_mutex_);
            // 观察归一化：减去 joint_default_angle（MuJoCo 序）
            // 训练脚本：q_ = q - default_pos, q_obs[i] = q_[usd2urdf[i]]
            // 这里 q/default 都按 MuJoCo 序，用 usd2urdf 映射到 policy 观测维
            for (int i = 0; i < joint_num_; i++) {
                // 计算相对于 joint_default_angle 的偏移（MuJoCo 序）
                float q_offset = joint_obs_[usd2urdf_[i]] - static_cast<float>(joint_default_angle_[usd2urdf_[i]]);
                obs_[offset + i] = q_offset * obs_scales_dof_pos_;
                // 速度不需要归一化（速度本身就是相对于默认姿态的）
                obs_[offset + joint_num_ + i] = joint_obs_[joint_num_ + usd2urdf_[i]] * obs_scales_dof_vel_;
            }
        }
        offset += joint_num_ * 2;

        for (int i = 0; i < joint_num_; i++) {
            obs_[offset + i] = active_ctx_->output_buffer[i];
        }
        offset += joint_num_;

        if (use_interrupt_){
            obs_[offset] = is_interrupt_.load() ? 1.0 : 0.0;
            offset += 1;
        }

        std::transform(obs_.begin(), obs_.end(), obs_.begin(), [this](float val) {
            return std::clamp(val, -clip_observations_, clip_observations_);
        });

        // 打印前3个周期的 obs 值（前15维 + 总维度）
        if (inference_cycle <= 3) {
            RCLCPP_INFO(this->get_logger(), "=== inference() Cycle %d obs_ (dim=%zu) ===", inference_cycle, obs_.size());
            size_t print_obs = std::min(static_cast<size_t>(15), obs_.size());
            for (size_t i = 0; i < print_obs; i++) {
                RCLCPP_INFO(this->get_logger(), "  obs_[%zu]=%.4f", i, obs_[i]);
            }
            if (obs_.size() > 15) {
                RCLCPP_INFO(this->get_logger(), "  ... (showing first 15, total %zu)", obs_.size());
            }
        }

        bool is_beyondmimic = is_beyondmimic_.load();
        int obs_num = is_beyondmimic ? motion_obs_num_: obs_num_;
        int frame_stack = is_beyondmimic ? motion_frame_stack_ : frame_stack_;
        if (is_first_frame_) {
            for (int i = 0; i < frame_stack; i++) {
                std::copy(obs_.begin(), obs_.end(), active_ctx_->input_buffer.begin() + i * obs_num);
            }
            if(use_attn_enc_){
                std::unique_lock<std::mutex> lock(perception_mutex_);
                std::copy(perception_obs_.begin(), perception_obs_.end(), active_ctx_->input_buffer.begin() + frame_stack * obs_num);
            }
            is_first_frame_ = false;
        } else {
            std::copy(active_ctx_->input_buffer.begin() + obs_num, active_ctx_->input_buffer.begin() + frame_stack * obs_num, active_ctx_->input_buffer.begin());
            std::copy(obs_.begin(), obs_.end(), active_ctx_->input_buffer.begin() + (frame_stack - 1) * obs_num);
            if(use_attn_enc_){
                std::unique_lock<std::mutex> lock(perception_mutex_);
                std::copy(perception_obs_.begin(), perception_obs_.end(), active_ctx_->input_buffer.begin() + frame_stack * obs_num);
            }
        }

        // Measure inference time
        if (enable_profiling_) {
            profiler::timePointStart("inference_run");
        }
        
        active_ctx_->session->Run(Ort::RunOptions{nullptr}, 
            active_ctx_->input_names_raw.data(), active_ctx_->input_tensor.get(), active_ctx_->num_inputs,
            active_ctx_->output_names_raw.data(), active_ctx_->output_tensor.get(), active_ctx_->num_outputs);
        
        if (enable_profiling_) {
            profiler::timePointEnd("inference_run");
            
            // Auto print profiling stats at specified interval
            if (profiling_print_interval_ > 0) {
                static int inference_count = 0;
                inference_count++;
                if (inference_count >= profiling_print_interval_) {
                    profiler::timeProfilerPrint("Inference Performance Statistics");
                    inference_count = 0;
                }
            }
        }
        
        {
            std::unique_lock<std::mutex> lock(act_mutex_);
            for (int i = 0; i < active_ctx_->output_buffer.size(); i++) {
                active_ctx_->output_buffer[i] = std::clamp(active_ctx_->output_buffer[i], -clip_actions_, clip_actions_);
                act_[usd2urdf_[i]] = active_ctx_->output_buffer[i];
                act_[usd2urdf_[i]] = act_[usd2urdf_[i]] * action_scale_ + joint_default_angle_[usd2urdf_[i]];
            }
            publish_action();
        }

        auto loop_end = std::chrono::steady_clock::now();
        // 使用微秒进行计算
        auto elapsed_time = std::chrono::duration_cast<std::chrono::microseconds>(loop_end - loop_start);
        auto sleep_time = period - elapsed_time;

        if (sleep_time > std::chrono::microseconds(0)) {
            std::this_thread::sleep_for(sleep_time);
        } else {
            // 警告信息也使用更精确的单位
            RCLCPP_WARN(this->get_logger(), "Inference loop overran! Took %ld us, but period is %ld us.", elapsed_time.count(), period.count());
        }
    }
}

void InferenceNode::reset_motors() {
    if (!is_init_.load()) {
        RCLCPP_WARN(this->get_logger(), "Motors are not initialized, cannot reset.");
        return;
    }
    
    if (simulator_mode_) {
        // Simulator 模式：sim_mujoco 已经在启动时设置了初始关节位置，不需要重置
        RCLCPP_INFO(this->get_logger(), "reset_motors called in simulator mode - sim_mujoco already initialized joints to joint_default_angle");
        return;
    }
    
    if (use_ros_topics_) {
        // ROS topics 模式：通过 ROS 话题发布 joint_default_angle（MuJoCo 序）
        if (!joint_command_publisher_) {
            RCLCPP_ERROR(this->get_logger(), "joint_command_publisher_ is null! Cannot reset motors via ROS topics.");
            return;
        }
        
        // 准备 motor_default_q（应用 close_chain 处理）
        std::vector<float> motor_default_q(joint_default_angle_.begin(), joint_default_angle_.end());
        
        if (!close_chain_motor_id_.empty()){
            std::vector<float> dummy_vel(joint_num_, 0.0f);
            std::vector<float> dummy_tau(joint_num_, 0.0f);
            std::vector<float> dummy_target(joint_num_, 0.0f);
            process_close_chain(motor_default_q.data(), dummy_vel.data(), dummy_tau.data(), dummy_target.data(), true);
        }
        
        // 发布 joint_default_angle 到 /joint_command 话题（MuJoCo 序，发布10次，每次延迟100ms）
        int publish_count = 10;
        int delay_ms = 100;
        
        for (int i = 0; i < publish_count; i++) {
            auto cmd_msg = sensor_msgs::msg::JointState();
            cmd_msg.header.stamp = this->now();
            for (size_t j = 0; j < joint_num_; j++) {
                if (j < joint_names_.size()) {
                    cmd_msg.name.push_back(joint_names_[j]);
                } else {
                    cmd_msg.name.push_back("joint_" + std::to_string(j + 1));
                }
                cmd_msg.position.push_back(motor_default_q[j]);
            }
            joint_command_publisher_->publish(cmd_msg);
            
            if (i < publish_count - 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "Reset motors via ROS topics (published %d times)", publish_count);
        return;
    }
    
    // 直接硬件访问模式：通过 exec_motors_parallel 直接控制硬件
    // 准备 motor_default_q（应用 close_chain 处理）
    std::vector<float> motor_default_q(joint_default_angle_.begin(), joint_default_angle_.end());

    if (!close_chain_motor_id_.empty()){
        std::vector<float> dummy_vel(joint_num_, 0.0f);
        std::vector<float> dummy_tau(joint_num_, 0.0f);
        std::vector<float> dummy_target(joint_num_, 0.0f);
        process_close_chain(motor_default_q.data(), dummy_vel.data(), dummy_tau.data(), dummy_target.data(), true);
    }

    exec_motors_parallel([this, &motor_default_q](std::shared_ptr<MotorDriver>& motor, int idx) {
        // idx 是 URDF 索引，close_chain_motor_id_ 也是 URDF 索引，直接判断
        if (std::find(close_chain_motor_id_.begin(), close_chain_motor_id_.end(), idx) == close_chain_motor_id_.end()) {
                motor->motor_mit_cmd(motor_default_q[idx] * motor_sign_[idx], 0.0f, kp_[idx]/2.0f, kd_[idx]/2.0f, 0.0f);
        } else {
                motor->motor_mit_cmd(motor_default_q[idx] * motor_sign_[idx], 0.0f, 0.0f, 0.0f, 0.0f);
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    });
}

void InferenceNode::read_motors() {
    if (simulator_mode_) {
        // Simulator 模式：传感器数据来自 simulator，不需要读取真实硬件
        RCLCPP_WARN(this->get_logger(), "read_motors called in simulator mode - sensor data comes from simulator, no hardware read needed");
        return;
    }
    
    if (use_ros_topics_) {
        // ROS topics 模式：传感器数据来自其他节点（imu_node, motors_node），不需要读取和发布
        RCLCPP_WARN(this->get_logger(), "read_motors called in ROS topics mode - sensor data comes from bridge nodes, no hardware read needed");
        return;
    }
    
    {
        std::unique_lock<std::mutex> lock(joint_mutex_);
        exec_motors_parallel([this](std::shared_ptr<MotorDriver>& motor, int idx) {
            motor->refresh_motor_status();
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            int mj = (idx < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[idx] : idx;
            joint_obs_[mj] = motor->get_motor_pos() * motor_sign_[idx];
            joint_obs_[joint_num_ + mj] = motor->get_motor_spd() * motor_sign_[idx];
            joint_torques_[mj] = motor->get_motor_current() * motor_sign_[idx];
        });

        if (!close_chain_motor_id_.empty()) {
             std::vector<float> dummy_target(joint_num_, 0.0f);
             process_close_chain(joint_obs_.data(), joint_obs_.data() + joint_num_, joint_torques_.data(), dummy_target.data(), true);
        }
        // 直接硬件访问模式：发布传感器数据（供外部监控）
        publish_joint_states();
    }
}

void InferenceNode::set_zeros() {
    if (simulator_mode_) {
        RCLCPP_WARN(this->get_logger(), "set_zeros called in simulator mode - motors are simulated, no hardware zero setting needed");
        return;
    }
    
    if (use_ros_topics_) {
        // ROS topics 模式：电机控制由 motors_node 负责，不需要直接访问硬件
        RCLCPP_INFO(this->get_logger(), "set_zeros called in ROS topics mode - motor control is handled by motors_node, not direct hardware access");
        return;
    }
    
    exec_motors_parallel([](std::shared_ptr<MotorDriver>& motor, int idx) {
        motor->set_motor_zero();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    });
}

void InferenceNode::clear_errors() {
    if (simulator_mode_) {
        RCLCPP_WARN(this->get_logger(), "clear_errors called in simulator mode - motors are simulated, no hardware error clearing needed");
        return;
    }
    
    if (use_ros_topics_) {
        // ROS topics 模式：电机控制由 motors_node 负责，不需要直接访问硬件
        RCLCPP_INFO(this->get_logger(), "clear_errors called in ROS topics mode - motor control is handled by motors_node, not direct hardware access");
        return;
    }
    
    exec_motors_parallel([](std::shared_ptr<MotorDriver>& motor, int idx) {
        motor->clear_motor_error();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    });
}

void InferenceNode::init_motors() {
    if (simulator_mode_) {
        // Simulator 模式：不需要初始化真实硬件，只需设置标志并启动推理
        RCLCPP_INFO(this->get_logger(), "Initializing motors (simulator mode - no hardware access)");
        is_init_.store(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        is_running_.store(true);
    } else if (use_ros_topics_) {
        // ROS topics 模式：电机初始化由 motors_node 负责，只需设置标志
        RCLCPP_INFO(this->get_logger(), "Initializing motors (ROS topics mode - motor initialization handled by motors_node)");
        is_init_.store(true);
    } else {
        // 直接硬件访问模式：需要初始化真实硬件
        RCLCPP_INFO(this->get_logger(), "Initializing motors (direct hardware access mode)");
        exec_motors_parallel([](std::shared_ptr<MotorDriver>& motor, int idx) {
            motor->init_motor();
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        });
        is_init_.store(true);
    }
}

void InferenceNode::deinit_motors() {
    if (simulator_mode_) {
        // Simulator 模式：不需要反初始化真实硬件，只需设置标志
        RCLCPP_INFO(this->get_logger(), "Deinitializing motors (simulator mode - no hardware access)");
        is_running_.store(false);
    } else if (use_ros_topics_) {
        // ROS topics 模式：电机反初始化由 motors_node 负责，只需设置标志
        RCLCPP_INFO(this->get_logger(), "Deinitializing motors (ROS topics mode - motor deinitialization handled by motors_node)");
    } else {
        // 直接硬件访问模式：需要反初始化真实硬件
        RCLCPP_INFO(this->get_logger(), "Deinitializing motors (direct hardware access mode)");
        exec_motors_parallel([](std::shared_ptr<MotorDriver>& motor, int idx) {
            motor->deinit_motor();
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        });
    }
    is_init_.store(false);
}

void InferenceNode::exec_motors_parallel(std::function<void(std::shared_ptr<MotorDriver>&, int)> cmd_func) {
    // 安全检查：在 simulator 模式下不应该调用此函数
    if (simulator_mode_) {
        RCLCPP_WARN_ONCE(this->get_logger(), "exec_motors_parallel called in simulator mode - this should not happen!");
        return;
    }
    
    // 安全检查：在 ROS topics 模式下不应该调用此函数（电机控制通过 ROS 话题进行）
    if (use_ros_topics_) {
        RCLCPP_WARN_ONCE(this->get_logger(), "exec_motors_parallel called in ROS topics mode - motor control should be done via ROS topics, not direct hardware access!");
        return;
    }
    
    // 安全检查：确保 motors_ 数组已初始化
    if (motors_.empty()) {
        RCLCPP_ERROR(this->get_logger(), "exec_motors_parallel called but motors_ array is empty! Motors may not be initialized.");
        return;
    }
    
    std::unique_lock<std::mutex> lock(motors_mutex_);
    std::vector<std::function<void()>> tasks;
    size_t count = 0;
    
    for (size_t i = 0; i < motor_interface_.size(); ++i) {
        size_t num_motors = motor_num_[i];
        size_t start_idx = count;
        tasks.push_back([this, start_idx, num_motors, cmd_func]() {
            for (size_t j = 0; j < num_motors; ++j) {
                size_t idx = start_idx + j;
                if (idx >= motors_.size()) {
                    RCLCPP_ERROR(this->get_logger(), "Motor index %zu out of range (motors_.size() = %zu)", idx, motors_.size());
                    continue;
                }
                cmd_func(motors_[idx], idx); 
            }
        });
        count += num_motors;
    }
    thread_pool_->run_parallel(tasks);
}



void InferenceNode::process_close_chain(float* q_in, float* vel_in, float* tau_in, float* target, bool forward_only) {
    // 安全检查：确保 close_chain_motor_id_ 有足够的元素
    if (close_chain_motor_id_.size() < 4) {
        RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: close_chain_motor_id_ size (%zu) < 4", close_chain_motor_id_.size());
        return;
    }
    
    // close_chain_motor_id_ 为 policy 序索引；q_in/vel_in/tau_in/target 均为 MuJoCo 序
    Eigen::VectorXd q(2), vel(2), tau(2);
    int idx1 = close_chain_motor_id_[0];
    int idx2 = close_chain_motor_id_[1];
    int mj1 = (idx1 >= 0 && idx1 < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[idx1] : idx1;
    int mj2 = (idx2 >= 0 && idx2 < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[idx2] : idx2;

    if (idx1 < 0 || idx1 >= joint_num_ || idx2 < 0 || idx2 >= joint_num_ ||
        mj1 < 0 || mj1 >= joint_num_ || mj2 < 0 || mj2 >= joint_num_) {
        RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: invalid indices (idx1=%d, idx2=%d, mj1=%d, mj2=%d)",
                         idx1, idx2, mj1, mj2);
        return;
    }

    q << q_in[mj1], q_in[mj2];
    vel << vel_in[mj1], vel_in[mj2];
    tau << tau_in[mj1], tau_in[mj2];

    // 安全检查：确保 ankle_decouple_ 已初始化
    if (!ankle_decouple_) {
        RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: ankle_decouple_ is null");
        return;
    }
    
    ankle_decouple_->get_forwardQVT(q, vel, tau, true);
    q_in[mj1] = q[0];
    q_in[mj2] = q[1];
    vel_in[mj1] = vel[0];
    vel_in[mj2] = vel[1];
    tau_in[mj1] = tau[0];
    tau_in[mj2] = tau[1];

    if (!forward_only) {
        // 安全检查：确保 kp_ 和 kd_ 数组大小足够
        if (idx1 >= static_cast<int>(kp_.size()) || idx2 >= static_cast<int>(kp_.size()) ||
            idx1 >= static_cast<int>(kd_.size()) || idx2 >= static_cast<int>(kd_.size())) {
            RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: kp_/kd_ array size insufficient");
            return;
        }
        // 安全检查：确保 target 数组大小足够（需要知道 target 的大小，这里假设至少 joint_num_）
        // 注意：target 是通过指针传入的，我们无法直接检查大小，但可以通过 joint_num_ 推断
        if (target == nullptr) {
            RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: target pointer is null");
            return;
        }
        tau << kp_[idx1] * (q[0] - target[mj1]) + kd_[idx1] * (0.0f - vel[0]),
               kp_[idx2] * (q[1] - target[mj2]) + kd_[idx2] * (0.0f - vel[1]);
        ankle_decouple_->get_decoupleQVT(q, vel, tau, true);
        target[mj1] = tau[0];
        target[mj2] = tau[1];
    }

    idx1 = close_chain_motor_id_[2];
    idx2 = close_chain_motor_id_[3];
    mj1 = (idx1 >= 0 && idx1 < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[idx1] : idx1;
    mj2 = (idx2 >= 0 && idx2 < static_cast<int>(usd2urdf_.size())) ? usd2urdf_[idx2] : idx2;

    if (idx1 < 0 || idx1 >= joint_num_ || idx2 < 0 || idx2 >= joint_num_ ||
        mj1 < 0 || mj1 >= joint_num_ || mj2 < 0 || mj2 >= joint_num_) {
        RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: invalid indices for second pair (idx1=%d, idx2=%d)",
                         idx1, idx2);
        return;
    }

    q << q_in[mj1], q_in[mj2];
    vel << vel_in[mj1], vel_in[mj2];
    tau << tau_in[mj1], tau_in[mj2];

    // 安全检查：确保 ankle_decouple_ 已初始化（第二次调用）
    if (!ankle_decouple_) {
        RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: ankle_decouple_ is null (second pair)");
        return;
    }
    
    ankle_decouple_->get_forwardQVT(q, vel, tau, false);
    q_in[mj1] = q[0];
    q_in[mj2] = q[1];
    vel_in[mj1] = vel[0];
    vel_in[mj2] = vel[1];
    tau_in[mj1] = tau[0];
    tau_in[mj2] = tau[1];

    if (!forward_only) {
        // 安全检查：确保 kp_ 和 kd_ 数组大小足够
        if (idx1 >= static_cast<int>(kp_.size()) || idx2 >= static_cast<int>(kp_.size()) ||
            idx1 >= static_cast<int>(kd_.size()) || idx2 >= static_cast<int>(kd_.size())) {
            RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: kp_/kd_ array size insufficient for second pair");
            return;
        }
        // 安全检查：确保 target 数组大小足够（第二次调用）
        if (target == nullptr) {
            RCLCPP_ERROR_ONCE(this->get_logger(), "process_close_chain: target pointer is null (second pair)");
            return;
        }
        tau << kp_[idx1] * (q[0] - target[mj1]) + kd_[idx1] * (0.0f - vel[0]),
               kp_[idx2] * (q[1] - target[mj2]) + kd_[idx2] * (0.0f - vel[1]);
        ankle_decouple_->get_decoupleQVT(q, vel, tau, false);
        target[mj1] = tau[0];
        target[mj2] = tau[1];
    }
}

void InferenceNode::keyboard_input_thread() {
    // 检查 stdin 是否是终端
    if (!isatty(STDIN_FILENO)) {
        RCLCPP_WARN(this->get_logger(), "Keyboard input: stdin is not a terminal (running in background?)");
        RCLCPP_WARN(this->get_logger(), "Keyboard control disabled. Use ROS services instead:");
        RCLCPP_WARN(this->get_logger(), "  ros2 service call /init_motors std_srvs/srv/Trigger");
        return;
    }
    
    // 设置终端为非缓冲模式
    struct termios oldt, newt;
    if (tcgetattr(STDIN_FILENO, &oldt) != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get terminal attributes");
        return;
    }
    
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);  // 禁用规范模式和回显
    newt.c_cc[VMIN] = 0;   // 非阻塞读取
    newt.c_cc[VTIME] = 0;  // 不等待
    
    if (tcsetattr(STDIN_FILENO, TCSANOW, &newt) != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set terminal attributes");
        return;
    }
    
    RCLCPP_INFO(this->get_logger(), "Keyboard input thread started");
    RCLCPP_INFO(this->get_logger(), "  Press keys in this terminal:");
    RCLCPP_INFO(this->get_logger(), "  A - Initialize/Deinitialize motors");
    RCLCPP_INFO(this->get_logger(), "  X - Reset motors");
    RCLCPP_INFO(this->get_logger(), "  B - Start/Pause inference");
    RCLCPP_INFO(this->get_logger(), "  Y - Switch between joystick and /cmd_vel control");
    RCLCPP_INFO(this->get_logger(), "  Q - Quit");
    
    while (keyboard_thread_running_.load() && rclcpp::ok()) {
        char c;
        ssize_t n = read(STDIN_FILENO, &c, 1);
        
        if (n > 0) {
            // 转换为大写
            c = toupper(c);
            
            // 调试输出
            RCLCPP_DEBUG(this->get_logger(), "Key pressed: '%c' (0x%02X)", c, (unsigned char)c);
            
            switch (c) {
                case 'A':
                    if (is_init_.load()) {
                        deinit_motors();
                        RCLCPP_INFO(this->get_logger(), "[Keyboard] Motors deinitialized");
                    } else {
                        init_motors();
                        RCLCPP_INFO(this->get_logger(), "[Keyboard] Motors initialized");
                    }
                    break;
                    
                case 'X':
                    if (!is_init_.load()) {
                        RCLCPP_WARN(this->get_logger(), "[Keyboard] Motors are not initialized!");
                    } else {
                        reset_motors();
                        RCLCPP_INFO(this->get_logger(), "[Keyboard] Motors reset");
                    }
                    break;
                    
                case 'B':
                    is_running_.store(!is_running_.load());
                    RCLCPP_INFO(this->get_logger(), "[Keyboard] Inference %s", 
                               is_running_.load() ? "started" : "paused");
                    break;
                    
                case 'Y':
                    is_joy_control_.store(!is_joy_control_.load());
                    RCLCPP_INFO(this->get_logger(), "[Keyboard] Control mode: %s", 
                               is_joy_control_.load() ? "Joystick" : "/cmd_vel");
                    break;
                    
                case 'Q':
                    RCLCPP_INFO(this->get_logger(), "[Keyboard] Quit requested");
                    rclcpp::shutdown();
                    keyboard_thread_running_.store(false);
                    break;
                    
                default:
                    // 忽略其他按键
                    break;
            }
        }
        
        // 短暂休眠以避免 CPU 占用过高
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // 恢复终端设置
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    RCLCPP_INFO(this->get_logger(), "Keyboard input thread stopped");
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<InferenceNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    
    // 启动键盘输入线程
    std::thread keyboard_thread(&InferenceNode::keyboard_input_thread, node.get());
    
    // 运行 ROS 执行器
    executor.spin();
    
    // 等待键盘线程结束
    node->keyboard_thread_running_.store(false);
    if (keyboard_thread.joinable()) {
        keyboard_thread.join();
    }
    
    rclcpp::shutdown();
    return 0;
}
