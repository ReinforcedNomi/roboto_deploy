#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "motor_driver.hpp"
#include <memory>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>

class MotorsNode : public rclcpp::Node {
public:
    MotorsNode() : Node("motors_node") {
        // 声明参数
        declare_motor_parameters();
        
        // 获取参数
        load_motor_parameters();
        
        // 打印配置
        print_motor_configuration();
        
        // 初始化电机
        initialize_motors();
        
        // 创建ROS接口
        setup_ros_interface();
        
        // 启动发布线程
        is_running_ = true;
        publish_thread_ = std::thread(&MotorsNode::publish_loop, this);
        
        RCLCPP_INFO(this->get_logger(), "Motors Node started (period: %ld μs)", publish_period_us_);
    }
    
    ~MotorsNode() {
        is_running_ = false;
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
        RCLCPP_INFO(this->get_logger(), "Motors Node shutdown");
    }

private:
    void declare_motor_parameters() {
        this->declare_parameter<std::vector<long int>>("motor_id", std::vector<long int>{});
        this->declare_parameter<std::vector<long int>>("motor_model", std::vector<long int>{});
        this->declare_parameter<std::string>("motor_type", "DM");
        this->declare_parameter<std::string>("motor_interface_type", "can");
        this->declare_parameter<std::vector<std::string>>("motor_interface", std::vector<std::string>{"can0"});
        this->declare_parameter<std::vector<long int>>("motor_num", std::vector<long int>{23});
        this->declare_parameter<int>("master_id_offset", 0);
        this->declare_parameter<double>("publish_rate", 1000.0);  // Hz
        this->declare_parameter<std::string>("state_topic", "/joint_states");
        this->declare_parameter<std::string>("command_topic", "/joint_command");
        this->declare_parameter<std::vector<long int>>("motor_sign", std::vector<long int>{});
        this->declare_parameter<std::vector<double>>("kp", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("kd", std::vector<double>{});
    }
    
    void load_motor_parameters() {
        this->get_parameter("motor_id", motor_id_);
        this->get_parameter("motor_model", motor_model_);
        this->get_parameter("motor_type", motor_type_);
        this->get_parameter("motor_interface_type", motor_interface_type_);
        this->get_parameter("motor_interface", motor_interface_);
        this->get_parameter("motor_num", motor_num_);
        this->get_parameter("master_id_offset", master_id_offset_);
        this->get_parameter("publish_rate", publish_rate_);
        this->get_parameter("state_topic", state_topic_);
        this->get_parameter("command_topic", command_topic_);
        this->get_parameter("motor_sign", motor_sign_);
        this->get_parameter("kp", kp_);
        this->get_parameter("kd", kd_);
        
        publish_period_us_ = static_cast<int64_t>(1000000.0 / publish_rate_);
        joint_num_ = motor_id_.size();
        
        // 如果未配置符号，默认全部为 1
        if (motor_sign_.empty()) {
            motor_sign_.resize(joint_num_, 1);
        }
        
        // 如果未配置 kp/kd，使用默认值
        if (kp_.empty()) {
            kp_.resize(joint_num_, 20.0);
            RCLCPP_WARN(this->get_logger(), "kp not configured, using default: 20.0 for all joints");
        }
        if (kd_.empty()) {
            kd_.resize(joint_num_, 1.0);
            RCLCPP_WARN(this->get_logger(), "kd not configured, using default: 1.0 for all joints");
        }
        
        // 验证参数大小
        if (kp_.size() != joint_num_ || kd_.size() != joint_num_) {
            RCLCPP_ERROR(this->get_logger(), "kp/kd size mismatch! Expected %zu, got kp=%zu, kd=%zu",
                         joint_num_, kp_.size(), kd_.size());
            throw std::runtime_error("Invalid kp/kd configuration");
        }
    }
    
    void print_motor_configuration() {
        RCLCPP_INFO(this->get_logger(), "Motors Node Configuration:");
        RCLCPP_INFO(this->get_logger(), "  Joint Num: %zu", joint_num_);
        RCLCPP_INFO(this->get_logger(), "  Motor Type: %s", motor_type_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Interface Type: %s", motor_interface_type_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Publish Rate: %.1f Hz", publish_rate_);
        RCLCPP_INFO(this->get_logger(), "  State Topic: %s", state_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Command Topic: %s", command_topic_.c_str());
    }
    
    void initialize_motors() {
        RCLCPP_INFO(this->get_logger(), "Initializing %zu motors...", joint_num_);
        
        motors_.resize(joint_num_);
        motor_positions_.resize(joint_num_, 0.0f);
        motor_velocities_.resize(joint_num_, 0.0f);
        motor_efforts_.resize(joint_num_, 0.0f);
        motor_commands_.resize(joint_num_, 0.0f);
        has_new_command_.store(false);
        
        size_t count = 0;
        for (size_t i = 0; i < motor_interface_.size(); ++i) {
            for (size_t j = 0; j < static_cast<size_t>(motor_num_[i]); ++j) {
                try {
                    motors_[count] = MotorDriver::create_motor(
                        motor_id_[count],
                        motor_interface_type_,
                        motor_interface_[i],
                        motor_type_,
                        motor_model_[count],
                        master_id_offset_
                    );
                    RCLCPP_INFO(this->get_logger(), "  Motor %zu (ID: %ld) initialized on %s", 
                               count, motor_id_[count], motor_interface_[i].c_str());
                    count++;
                } catch (const std::exception& e) {
                    RCLCPP_FATAL(this->get_logger(), "Failed to initialize motor %zu: %s", count, e.what());
                    throw;
                }
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "All motors initialized successfully");
    }
    
    void setup_ros_interface() {
        // 创建发布器（BEST_EFFORT QoS 获得最低延迟）
        rclcpp::QoS sensor_qos(10);
        sensor_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
        sensor_qos.durability(rclcpp::DurabilityPolicy::Volatile);
        
        state_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
            state_topic_, sensor_qos);
        
        // 创建订阅器（接收控制命令）
        command_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            command_topic_, sensor_qos,
            std::bind(&MotorsNode::command_callback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "ROS interfaces created");
    }
    
    void command_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(command_mutex_);
        
        // 更新命令缓存
        size_t cmd_size = std::min(msg->position.size(), motor_commands_.size());
        for (size_t i = 0; i < cmd_size; i++) {
            motor_commands_[i] = msg->position[i];
        }
        
        has_new_command_.store(true);
    }
    
    void publish_loop() {
        // 设置线程名称和实时优先级
        pthread_setname_np(pthread_self(), "motor_publish");
        struct sched_param sp{};
        sp.sched_priority = 68;  // 优先级介于 IMU 和 inference 之间
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        
        auto period = std::chrono::microseconds(publish_period_us_);
        
        while (is_running_ && rclcpp::ok()) {
            auto loop_start = std::chrono::steady_clock::now();
            
            try {
                // 1. 读取所有电机状态
                for (size_t i = 0; i < joint_num_; i++) {
                    motor_positions_[i] = motors_[i]->get_motor_pos() * motor_sign_[i];
                    motor_velocities_[i] = motors_[i]->get_motor_spd() * motor_sign_[i];
                    motor_efforts_[i] = motors_[i]->get_motor_current() * motor_sign_[i];
                    
                    // 检查电机是否离线
                    if (motors_[i]->get_response_count() > offline_threshold_) {
                        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                            "Motor %zu (ID: %ld) is offline!", i, motor_id_[i]);
                    }
                }
                
                // 2. 发布状态消息
                auto state_msg = sensor_msgs::msg::JointState();
                state_msg.header.stamp = this->now();
                state_msg.header.frame_id = "base_link";
                
                for (size_t i = 0; i < joint_num_; i++) {
                    state_msg.name.push_back("joint_" + std::to_string(i + 1));
                    state_msg.position.push_back(motor_positions_[i]);
                    state_msg.velocity.push_back(motor_velocities_[i]);
                    state_msg.effort.push_back(motor_efforts_[i]);
                }
                
                state_publisher_->publish(state_msg);
                
                // 3. 如果有新命令，执行控制
                if (has_new_command_.load()) {
                    std::lock_guard<std::mutex> lock(command_mutex_);
                    
                    for (size_t i = 0; i < joint_num_; i++) {
                        // 使用 MIT 模式控制（与 inference 节点保持一致）
                        // 使用每个关节独立的 kp/kd 参数进行位置控制
                        motors_[i]->motor_mit_cmd(
                            motor_commands_[i] * motor_sign_[i],  // 目标位置
                            0.0f,                                  // 目标速度
                            kp_[i],                                // 刚度（每个关节独立）
                            kd_[i],                                // 阻尼（每个关节独立）
                            0.0f                                   // 前馈力矩
                        );
                    }
                    
                    has_new_command_.store(false);
                }
                
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                     "Error in motors node loop: %s", e.what());
            }
            
            // 保持固定周期
            auto loop_end = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(loop_end - loop_start);
            auto sleep_time = period - elapsed;
            
            if (sleep_time.count() > 0) {
                std::this_thread::sleep_for(sleep_time);
            } else if (elapsed > period * 1.2) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                    "Motors node loop took too long: %ld μs (expected %ld μs)",
                                    elapsed.count(), publish_period_us_);
            }
        }
    }
    
    // 电机驱动
    std::vector<std::shared_ptr<MotorDriver>> motors_;
    
    // 电机配置参数
    std::vector<long int> motor_id_;
    std::vector<long int> motor_model_;
    std::vector<long int> motor_num_;
    std::vector<long int> motor_sign_;
    std::string motor_type_;
    std::string motor_interface_type_;
    std::vector<std::string> motor_interface_;
    int master_id_offset_;
    size_t joint_num_;
    
    // 发布配置
    double publish_rate_;
    std::string state_topic_;
    std::string command_topic_;
    int64_t publish_period_us_;
    
    // 电机状态缓存
    std::vector<float> motor_positions_;
    std::vector<float> motor_velocities_;
    std::vector<float> motor_efforts_;
    std::vector<float> motor_commands_;
    
    // 线程控制
    std::thread publish_thread_;
    std::atomic<bool> is_running_;
    std::atomic<bool> has_new_command_;
    std::mutex command_mutex_;
    
    // ROS 接口
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr command_subscription_;
    
    // 控制参数（每个关节独立）
    std::vector<double> kp_;
    std::vector<double> kd_;
    static constexpr int offline_threshold_ = 1000;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<MotorsNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("motors_node"), "Fatal error: %s", e.what());
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
