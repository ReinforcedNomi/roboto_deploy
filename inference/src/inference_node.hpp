#include <onnxruntime_cxx_api.h>
#include <string>
#include <vector>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <algorithm>
#include <memory>
#include <Eigen/Geometry>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <queue>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp> 
#include "utils/motion_loader.hpp"
#include "utils/close_chain_mapping.hpp"
#include "utils/thread_pool.hpp"
#include "motor_driver.hpp"
#include "imu_driver.hpp"
#include <std_srvs/srv/trigger.hpp>
#include "../../profiler/time_profiler.hpp"

class InferenceNode : public rclcpp::Node {
   public:
    InferenceNode() : Node("inference_node") {

        load_config();
        
        thread_pool_ = std::make_unique<ThreadPool>(motor_interface_.size());

        Ort::ThreadingOptions thread_opts;
        if (intra_threads_ > 0) {
            thread_opts.SetGlobalIntraOpNumThreads(intra_threads_);
        }
        env_ = std::make_unique<Ort::Env>(thread_opts, ORT_LOGGING_LEVEL_WARNING, "ONNXRuntimeInference");
        if(use_attn_enc_){
            setup_model(normal_ctx_, model_path_, obs_num_ * frame_stack_ + perception_obs_num_);
        } else {
            setup_model(normal_ctx_, model_path_, obs_num_ * frame_stack_);
        }
        if(use_beyondmimic_){
             setup_model(motion_ctx_, motion_model_path_, motion_obs_num_ * motion_frame_stack_);
        }
        active_ctx_ = normal_ctx_.get();

        if(use_beyondmimic_){
            try{
                motion_loader_ = std::make_unique<MotionLoader>(motion_path_);
            } catch (const std::exception& e) {
                std::cerr << "Error: " << e.what() << std::endl;
                exit(1);
            }
        }

        // 根据配置选择硬件访问方式
        if (simulator_mode_) {
            // Simulator 模式：不初始化硬件驱动（硬件由 simulator 模拟）
            RCLCPP_WARN(this->get_logger(), "===========================================");
            RCLCPP_WARN(this->get_logger(), "Running in SIMULATOR mode");
            RCLCPP_WARN(this->get_logger(), "Hardware is simulated (no real hardware access)");
            RCLCPP_WARN(this->get_logger(), "Expecting data from: %s, %s", 
                       sensor_imu_topic_.c_str(), sensor_joint_state_topic_.c_str());
            RCLCPP_WARN(this->get_logger(), "===========================================");
            RCLCPP_INFO(this->get_logger(), "Skip hardware driver initialization (simulator mode)");
        } else if (!use_ros_topics_) {
            // 直接硬件访问模式：初始化驱动
            RCLCPP_WARN(this->get_logger(), "===========================================");
            RCLCPP_WARN(this->get_logger(), "Running in DIRECT HARDWARE ACCESS mode");
            RCLCPP_WARN(this->get_logger(), "Make sure imu_node and motors_node are NOT running!");
            RCLCPP_WARN(this->get_logger(), "Hardware resources (CAN) will be accessed directly.");
            RCLCPP_WARN(this->get_logger(), "===========================================");
            
            try {
                setup_motors();
                setup_imu();
                RCLCPP_INFO(this->get_logger(), "Hardware drivers initialized successfully (direct access mode)");
            } catch (const std::exception& e) {
                RCLCPP_FATAL(this->get_logger(), "Failed to initialize hardware: %s", e.what());
                RCLCPP_FATAL(this->get_logger(), "This may happen if bridge nodes are already running.");
                RCLCPP_FATAL(this->get_logger(), "Please check: ros2 node list");
                throw;
            }
        } else {
            // ROS topics 模式：使用真实硬件（通过 imu_node 和 motors_node）
            RCLCPP_WARN(this->get_logger(), "===========================================");
            RCLCPP_WARN(this->get_logger(), "Running in ROS TOPICS mode");
            RCLCPP_WARN(this->get_logger(), "Make sure imu_node and motors_node are running!");
            RCLCPP_WARN(this->get_logger(), "Expecting data from: %s, %s", 
                       sensor_imu_topic_.c_str(), sensor_joint_state_topic_.c_str());
            RCLCPP_WARN(this->get_logger(), "===========================================");
            RCLCPP_INFO(this->get_logger(), "Skip hardware driver initialization (ROS topics mode - hardware accessed via bridge nodes)");
        }

        ankle_decouple_ = std::make_shared<Decouple>();

        obs_ = std::vector<float>(obs_num_, 0.0);
        joint_obs_ = std::vector<float>(joint_num_ * 2, 0.0);
        motion_pos_ = std::vector<float>(joint_num_, 0.0);
        motion_vel_ = std::vector<float>(joint_num_, 0.0);
        cmd_vel_ = std::vector<float>(3, 0.0);
        quat_ = std::vector<float>(4, 0.0);
        ang_vel_ = std::vector<float>(3, 0.0);
        act_ = std::vector<float>(joint_num_, 0.0);
        last_act_ = std::vector<float>(joint_num_, 0.0);
        joint_torques_ = std::vector<float>(joint_num_, 0.0);
        if (use_interrupt_){
            interrupt_action_ = std::vector<float>(10, 0.0);
        }
        if (use_attn_enc_){
            perception_obs_ = std::vector<float>(perception_obs_num_, 0.0);
        }
        reset();

        auto sensor_data_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
        auto control_command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
        // twist_mux / teleop_twist_keyboard 通常按 Reliable 发布 /cmd_vel；用 Best Effort 订阅会 QoS 不兼容、收不到速度
        auto cmd_vel_sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
        joy_subscription_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "/joy", sensor_data_qos, std::bind(&InferenceNode::subs_joy_callback, this, std::placeholders::_1));
        cmd_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", cmd_vel_sub_qos, std::bind(&InferenceNode::subs_cmd_callback,this, std::placeholders::_1
        ));
        elevation_subscription_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            perception_obs_topic_, sensor_data_qos,
            std::bind(&InferenceNode::subs_elevation_callback, this, std::placeholders::_1));
        joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_ref_states", sensor_data_qos,
            std::bind(&InferenceNode::subs_joint_state_callback, this, std::placeholders::_1));
        // 使用配置的话题名称（两种模式都统一使用配置）
        action_publisher_ =
            this->create_publisher<sensor_msgs::msg::JointState>(action_topic_, control_command_qos);
        
        // 根据模式创建发布器：
        // - 直接硬件访问模式：需要发布传感器数据（供外部监控）
        // - ROS topics 模式：不需要发布传感器数据（由 bridge 节点发布）
        if (!use_ros_topics_) {
            // 直接硬件访问模式：创建传感器数据发布器
            imu_publisher_ =
                this->create_publisher<sensor_msgs::msg::Imu>(sensor_imu_topic_, control_command_qos);
            joint_state_publisher_ =
                this->create_publisher<sensor_msgs::msg::JointState>(sensor_joint_state_topic_, control_command_qos);
            RCLCPP_INFO(this->get_logger(), "Sensor data publishers created (direct hardware access mode)");
        } else {
            // ROS topics 模式：不创建传感器数据发布器（数据由 bridge 节点发布）
            imu_publisher_ = nullptr;
            joint_state_publisher_ = nullptr;
        }
        
        // ROS 接口模式：创建传感器数据订阅器和命令发布器
        if (use_ros_topics_) {
            sensor_imu_subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
                sensor_imu_topic_, sensor_data_qos,
                std::bind(&InferenceNode::sensor_imu_callback, this, std::placeholders::_1));
            sensor_joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
                sensor_joint_state_topic_, sensor_data_qos,
                std::bind(&InferenceNode::sensor_joint_state_callback, this, std::placeholders::_1));
            joint_command_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
                joint_command_topic_, control_command_qos);
            RCLCPP_INFO(this->get_logger(), "ROS topic interfaces created (subscribed to %s and %s)", 
                       sensor_imu_topic_.c_str(), sensor_joint_state_topic_.c_str());
        }
        
        inference_thread_ = std::thread(&InferenceNode::inference, this);
        timer_pub_ = this->create_wall_timer(std::chrono::milliseconds((int)(dt_ * 1000)),
                                             std::bind(&InferenceNode::apply_action, this));

        reset_motors_service_ = this->create_service<std_srvs::srv::Trigger>(
            "reset_motors", std::bind(&InferenceNode::reset_motors_srv, this, std::placeholders::_1, std::placeholders::_2));
        set_zeros_service_ = this->create_service<std_srvs::srv::Trigger>(
            "set_zeros", std::bind(&InferenceNode::set_zeros_srv, this, std::placeholders::_1, std::placeholders::_2));
        clear_errors_service_ = this->create_service<std_srvs::srv::Trigger>(
            "clear_errors", std::bind(&InferenceNode::clear_errors_srv, this, std::placeholders::_1, std::placeholders::_2));
        read_motors_service_ = this->create_service<std_srvs::srv::Trigger>(
            "read_motors", std::bind(&InferenceNode::read_motors_srv, this, std::placeholders::_1, std::placeholders::_2));
        init_motors_service_ = this->create_service<std_srvs::srv::Trigger>(
            "init_motors", std::bind(&InferenceNode::init_motors_srv, this, std::placeholders::_1, std::placeholders::_2));
        deinit_motors_service_ = this->create_service<std_srvs::srv::Trigger>(
            "deinit_motors", std::bind(&InferenceNode::deinit_motors_srv, this, std::placeholders::_1, std::placeholders::_2));
        start_inference_service_ = this->create_service<std_srvs::srv::Trigger>(
            "start_inference", std::bind(&InferenceNode::start_inference_srv, this, std::placeholders::_1, std::placeholders::_2));
        stop_inference_service_ = this->create_service<std_srvs::srv::Trigger>(
            "stop_inference", std::bind(&InferenceNode::stop_inference_srv, this, std::placeholders::_1, std::placeholders::_2));
    }
    ~InferenceNode() {
        if (inference_thread_.joinable()) {
            inference_thread_.join();
        }
        reset();
        deinit_motors();
        motors_.clear();
        imu_.reset();
    }
    struct ModelContext {
        std::unique_ptr<Ort::Session> session;
        std::unique_ptr<Ort::MemoryInfo> memory_info;
        std::unique_ptr<Ort::Value> input_tensor;
        std::unique_ptr<Ort::Value> output_tensor;
        std::vector<std::string> input_names;
        std::vector<std::string> output_names;
        std::vector<const char *> input_names_raw;
        std::vector<const char *> output_names_raw;
        std::vector<int64_t> input_shape;
        std::vector<int64_t> output_shape;
        std::vector<float> input_buffer;
        std::vector<float> output_buffer;
        size_t num_inputs;
        size_t num_outputs;
    };
    
    // 键盘输入线程（公开访问，供 main 函数使用）
    void keyboard_input_thread();
    std::atomic<bool> keyboard_thread_running_{true};
    
   private:
    int offline_threshold_ = 10;
    std::atomic<bool> is_init_{false}, is_running_{false}, is_joy_control_{true}, is_interrupt_{false}, is_beyondmimic_{false};
    std::string model_name_, model_path_, motion_name_, motion_path_, motion_model_name_, motion_model_path_, perception_obs_topic_;
    bool use_interrupt_, use_beyondmimic_, use_attn_enc_;
    int obs_num_, motion_obs_num_, perception_obs_num_, frame_stack_, motion_frame_stack_, joint_num_;
    int decimation_;
    std::unique_ptr<Ort::Env> env_;
    int intra_threads_;
    Ort::AllocatorWithDefaultOptions allocator_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr left_leg_publisher_, right_leg_publisher_,
        left_arm_publisher_, right_arm_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_subscription_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr elevation_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr action_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
    
    // ROS 接口模式的订阅器和发布器
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sensor_imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sensor_joint_state_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_publisher_;
    rclcpp::TimerBase::SharedPtr timer_pub_;
    std::thread inference_thread_;
    float act_alpha_, gyro_alpha_, angle_alpha_;
    float dt_;
    std::string motor_control_mode_;
    float motor_max_speed_;
    float obs_scales_lin_vel_, obs_scales_ang_vel_, obs_scales_dof_pos_, obs_scales_dof_vel_,
        obs_scales_gravity_b_, clip_observations_;
    float action_scale_, clip_actions_;
    std::vector<long int> usd2urdf_, motor_id_, motor_model_, motor_num_, close_chain_motor_id_, motor_sign_;
    std::vector<double> kp_, kd_, joint_default_angle_, joint_limits_, clip_cmd_;
    std::vector<double> joint_limits_lower_, joint_limits_upper_;  // 从 joint_limits_ 提取的上下限
    std::vector<std::string> joint_names_;  // 关节名称列表（按URDF顺序）
    std::string motor_type_, imu_type_, motor_interface_type_, imu_interface_type_, imu_interface_;
    std::vector<std::string> motor_interface_;
    int master_id_offset_, imu_id_, baudrate_;
    bool is_first_frame_;
    float gravity_z_upper_;
    // Execution provider configuration
    std::string execution_provider_;  // "cpu", "cuda", or "tensorrt"
    int gpu_device_id_;               // GPU device ID (default: 0)
    size_t trt_max_workspace_size_;   // TensorRT max workspace size in bytes (default: 2GB)
    bool trt_fp16_enable_;            // Enable TensorRT FP16 precision
    // Performance profiling configuration
    bool enable_profiling_ = false;           // Enable time profiling for inference
    int profiling_print_interval_ = 0;   // Print profiling stats every N inference calls (0 = disable auto print)
    
    // ROS 接口模式配置
    bool use_ros_topics_ = false;             // Use ROS topics for data (true) or direct hardware access (false)
    bool simulator_mode_ = false;            // Running in simulator mode (no real hardware, only for simulator mode)
    std::string sensor_imu_topic_;            // IMU 数据话题（订阅或发布）
    std::string sensor_joint_state_topic_;    // 关节状态话题（订阅或发布）
    std::string action_topic_;                // 神经网络动作输出话题
    std::string joint_command_topic_;         // 电机命令发布话题（仅 ROS 模式）
    std::mutex imu_mutex_;                    // IMU 数据互斥锁
    std::mutex motor_mutex_;                  // 电机数据互斥锁（注意：已有 joint_mutex_，这里用于 ROS 回调）
    int last_button0_ = 0, last_button1_ = 0, last_button2_ = 0, last_button3_ = 0, last_button4_ = 0;
    std::shared_ptr<MotionLoader> motion_loader_;
    size_t motion_frame_ = 0;
    std::vector<const char *> input_names_raw_, output_names_raw_;
    std::unique_ptr<ModelContext> normal_ctx_, motion_ctx_;
    ModelContext* active_ctx_;
    std::shared_ptr<IMUDriver> imu_;
    std::shared_ptr<Decouple> ankle_decouple_;
    std::vector<std::shared_ptr<MotorDriver>> motors_;
    std::unique_ptr<ThreadPool> thread_pool_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_motors_service_, set_zeros_service_, clear_errors_service_, read_motors_service_, init_motors_service_, deinit_motors_service_, start_inference_service_, stop_inference_service_;

    std::mutex motors_mutex_, joint_mutex_, act_mutex_, perception_mutex_, interrupt_mutex_, cmd_mutex_;
    std::vector<float> obs_, act_, last_act_, perception_obs_, motion_pos_, motion_vel_, joint_obs_, cmd_vel_, quat_, ang_vel_, interrupt_action_, joint_torques_;

    void subs_joy_callback(const std::shared_ptr<sensor_msgs::msg::Joy> msg);
    void subs_cmd_callback(const std::shared_ptr<geometry_msgs::msg::Twist> msg);
    void subs_elevation_callback(const std::shared_ptr<std_msgs::msg::Float32MultiArray> msg);
    void subs_joint_state_callback(const std::shared_ptr<sensor_msgs::msg::JointState> msg);
    
    // ROS 接口模式的回调函数
    void sensor_imu_callback(const std::shared_ptr<sensor_msgs::msg::Imu> msg);
    void sensor_joint_state_callback(const std::shared_ptr<sensor_msgs::msg::JointState> msg);
    void apply_action();
    void inference();
    void reset();
    void load_config();
    void setup_model(std::unique_ptr<ModelContext>& ctx, std::string model_path, int input_size);
    void setup_motors();
    void setup_imu();
    void init_motors();
    void deinit_motors();
    void reset_motors();
    void set_zeros();
    void clear_errors();
    void read_motors();
    void init_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void deinit_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void reset_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void set_zeros_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void clear_errors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void read_motors_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void start_inference_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void stop_inference_srv(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void publish_joint_states();
    void publish_action();
    void publish_imu();

    void exec_motors_parallel(std::function<void(std::shared_ptr<MotorDriver>&, int)> cmd_func);
    void process_close_chain(float* q_in, float* vel_in, float* tau_in, float* target, bool forward_only);
    
    template <typename T>
    void print_vector(const std::string& name, const std::vector<T>& vec) {
        std::stringstream ss;
        ss << name << ": [";
        for (size_t i = 0; i < vec.size(); ++i) {
            ss << vec[i] << (i == vec.size() - 1 ? "" : ", ");
        }
        ss << "]";
        RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    }
};