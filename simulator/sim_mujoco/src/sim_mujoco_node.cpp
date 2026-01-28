#include "sim_module/sim_module.h"
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  
  try {
    // ============================================================
    // 职责：sim_mujoco_node (main函数)
    // 1. 创建 ROS2 节点
    // 2. 创建 SimModule 实例（传入节点引用）
    // 3. 获取配置文件路径参数
    // 4. 调用 SimModule::Initialize() 初始化
    // 5. 运行节点
    // ============================================================
    
    // 创建 ROS2 节点
    auto node = std::make_shared<rclcpp::Node>("sim_mujoco_node");
    
    // 创建 SimModule 实例（传入节点指针）
    auto sim_module = std::make_unique<sim_mujoco::sim_module::SimModule>(node.get());
    
    // 声明并获取 config_file 参数（使用 node 而不是 sim_module）
    node->declare_parameter<std::string>("config_file", "");
    std::string config_file = node->get_parameter("config_file").as_string();
    
    // 如果参数为空，使用默认配置文件路径
    if (config_file.empty()) {
      try {
        std::string package_share_dir = ament_index_cpp::get_package_share_directory("sim_mujoco");
        // 尝试多个可能的路径（根据 CMakeLists.txt 的安装配置）
        std::vector<std::string> config_paths = {
          package_share_dir + "/sim_x1.yaml",        // 直接安装到 share/sim_mujoco/
          package_share_dir + "/cfg/sim_x1.yaml"     // 如果安装在 cfg/ 子目录
        };
        bool found = false;
        for (const auto& path : config_paths) {
          if (std::filesystem::exists(path)) {
            config_file = path;
            found = true;
            break;
          }
        }
        if (!found) {
          RCLCPP_ERROR(node->get_logger(), "Config file not found in any expected location:");
          for (const auto& path : config_paths) {
            RCLCPP_ERROR(node->get_logger(), "  - %s", path.c_str());
          }
          rclcpp::shutdown();
          return 1;
        }
      } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "Failed to get package share directory: %s", e.what());
        rclcpp::shutdown();
        return 1;
      }
    }
    
    // 检查配置文件是否存在
    if (!std::filesystem::exists(config_file)) {
      RCLCPP_ERROR(node->get_logger(), "Config file not found: %s", config_file.c_str());
      rclcpp::shutdown();
      return 1;
    }
    
    RCLCPP_INFO(node->get_logger(), "Using config file: %s", config_file.c_str());
    
    // 初始化模块（传入配置文件路径）
    if (!sim_module->Initialize(config_file)) {
      RCLCPP_ERROR(node->get_logger(), "Failed to initialize SimModule");
      rclcpp::shutdown();
      return 1;
    }
    
    // 启动模块
    if (!sim_module->Start()) {
      RCLCPP_ERROR(node->get_logger(), "Failed to start SimModule");
      sim_module->Shutdown();
      rclcpp::shutdown();
      return 1;
    }
    
    RCLCPP_INFO(node->get_logger(), "SimModule started successfully");
    
    // 运行 ROS2 执行器（使用 node 而不是 sim_module）
    rclcpp::spin(node);
    
    // 关闭模块
    sim_module->Shutdown();
    
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("sim_mujoco_node"), "Fatal error: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  
  rclcpp::shutdown();
  return 0;
}
