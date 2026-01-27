#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "imu_driver.hpp"
#include <memory>
#include <chrono>
#include <thread>

class IMUNode : public rclcpp::Node {
public:
    IMUNode() : Node("imu_node") {
        // 声明参数（使用统一的参数名，与 inference_node 一致）
        this->declare_parameter("imu_id", 0);
        this->declare_parameter("imu_interface_type", "can");  // 统一参数名
        this->declare_parameter("imu_interface", "can0");      // 统一参数名
        this->declare_parameter("imu_type", "HIPNUC");
        this->declare_parameter("baudrate", 115200);
        this->declare_parameter("publish_rate", 1000.0);  // Hz
        this->declare_parameter("topic_name", "/imu");
        
        // 获取参数
        int imu_id = this->get_parameter("imu_id").as_int();
        std::string imu_interface_type = this->get_parameter("imu_interface_type").as_string();
        std::string imu_interface = this->get_parameter("imu_interface").as_string();
        std::string imu_type = this->get_parameter("imu_type").as_string();
        int baudrate = this->get_parameter("baudrate").as_int();
        double publish_rate = this->get_parameter("publish_rate").as_double();
        std::string topic_name = this->get_parameter("topic_name").as_string();
        
        RCLCPP_INFO(this->get_logger(), "Initializing IMU Node");
        RCLCPP_INFO(this->get_logger(), "  IMU ID: %d", imu_id);
        RCLCPP_INFO(this->get_logger(), "  Interface: %s (%s)", imu_interface.c_str(), imu_interface_type.c_str());
        RCLCPP_INFO(this->get_logger(), "  IMU Type: %s", imu_type.c_str());
        RCLCPP_INFO(this->get_logger(), "  Publish Rate: %.1f Hz", publish_rate);
        RCLCPP_INFO(this->get_logger(), "  Topic: %s", topic_name.c_str());
        
        // 创建 IMU 驱动
        try {
            imu_ = IMUDriver::create_imu(imu_id, imu_interface_type, imu_interface, imu_type, baudrate);
            RCLCPP_INFO(this->get_logger(), "IMU driver initialized successfully");
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to create IMU driver: %s", e.what());
            throw;
        }
        
        // 创建发布器（使用 BEST_EFFORT QoS 以获得最低延迟）
        rclcpp::QoS sensor_qos(10);
        sensor_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
        sensor_qos.durability(rclcpp::DurabilityPolicy::Volatile);
        
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(topic_name, sensor_qos);
        
        // 创建独立线程进行高频发布
        publish_period_us_ = static_cast<int64_t>(1000000.0 / publish_rate);
        is_running_ = true;
        publish_thread_ = std::thread(&IMUNode::publish_loop, this);
        
        RCLCPP_INFO(this->get_logger(), "IMU Node started (period: %ld μs)", publish_period_us_);
    }
    
    ~IMUNode() {
        is_running_ = false;
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
        RCLCPP_INFO(this->get_logger(), "IMU Node shutdown");
    }

private:
    void publish_loop() {
        // 设置线程名称和实时优先级
        pthread_setname_np(pthread_self(), "imu_publish");
        struct sched_param sp{}; 
        sp.sched_priority = 70;  // 比 inference 线程优先级高
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        
        auto period = std::chrono::microseconds(publish_period_us_);
        
        while (is_running_ && rclcpp::ok()) {
            auto loop_start = std::chrono::steady_clock::now();
            
            try {
                // 读取 IMU 数据
                auto quat = imu_->get_quat();        // w, x, y, z
                auto ang_vel = imu_->get_ang_vel();  // x, y, z
                auto lin_acc = imu_->get_lin_acc();  // x, y, z
                
                // 构造 ROS 消息
                auto msg = sensor_msgs::msg::Imu();
                msg.header.stamp = this->now();
                msg.header.frame_id = "imu_link";
                
                // 姿态（四元数）
                msg.orientation.w = quat[0];
                msg.orientation.x = quat[1];
                msg.orientation.y = quat[2];
                msg.orientation.z = quat[3];
                
                // 角速度
                msg.angular_velocity.x = ang_vel[0];
                msg.angular_velocity.y = ang_vel[1];
                msg.angular_velocity.z = ang_vel[2];
                
                // 线加速度
                msg.linear_acceleration.x = lin_acc[0];
                msg.linear_acceleration.y = lin_acc[1];
                msg.linear_acceleration.z = lin_acc[2];
                
                // 发布消息
                imu_publisher_->publish(msg);
                
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                     "Error reading IMU data: %s", e.what());
            }
            
            // 保持固定周期
            auto loop_end = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(loop_end - loop_start);
            auto sleep_time = period - elapsed;
            
            if (sleep_time.count() > 0) {
                std::this_thread::sleep_for(sleep_time);
            } else if (elapsed > period * 1.2) {
                // 只有超过 20% 时才警告
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                    "IMU publish loop took too long: %ld μs (expected %ld μs)", 
                                    elapsed.count(), publish_period_us_);
            }
        }
    }
    
    std::shared_ptr<IMUDriver> imu_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    
    std::thread publish_thread_;
    std::atomic<bool> is_running_;
    int64_t publish_period_us_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<IMUNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("imu_node"), "Fatal error: %s", e.what());
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
