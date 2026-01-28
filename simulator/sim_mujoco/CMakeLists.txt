cmake_minimum_required(VERSION 3.12)
project(sim_mujoco)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native")
set(CMAKE_CXX_COMPILER_LAUNCHER ccache)

set(THREADS_PREFER_PTHREAD_FLAG ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_BUILD_TYPE Release)

# Find packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
# Find GLFW library (CMake config is named glfw3)
find_package(glfw3 REQUIRED)

# MuJoCo library configuration
# Check if MuJoCo is installed system-wide or in third_party
set(MUJOCO_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
set(MUJOCO_INCLUDE_DIR ${MUJOCO_ROOT_DIR}/include)

# Try to find MuJoCo library
# First check if it's installed system-wide
find_library(MUJOCO_LIB mujoco PATHS /usr/lib /usr/local/lib)
if(NOT MUJOCO_LIB)
  # If not found, check third_party/lib
  if(EXISTS ${MUJOCO_ROOT_DIR}/lib)
    set(MUJOCO_LIB_DIR ${MUJOCO_ROOT_DIR}/lib)
    find_library(MUJOCO_LIB mujoco PATHS ${MUJOCO_LIB_DIR})
  endif()
endif()

# If still not found, try common installation paths
if(NOT MUJOCO_LIB)
  find_library(MUJOCO_LIB mujoco PATHS 
    /opt/mujoco/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib
    NO_DEFAULT_PATH
  )
endif()

if(NOT MUJOCO_LIB)
  message(WARNING "MuJoCo library not found. Please ensure it's installed or in third_party/lib")
endif()

# Find lodepng (used for screenshot functionality)
# lodepng is part of DART library, install with: sudo apt-get install libdart-external-lodepng-dev
# After installation:
#   - Header: /usr/include/dart/external/lodepng/lodepng.h
#   - Library: /usr/lib/aarch64-linux-gnu/libdart-external-lodepng.so
find_path(LODEPNG_INCLUDE_DIR dart/external/lodepng/lodepng.h
  PATHS
    /usr/include
    /usr/local/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/include
)

# If not found, try standalone lodepng.h
if(NOT LODEPNG_INCLUDE_DIR)
  find_path(LODEPNG_INCLUDE_DIR lodepng.h
    PATHS
      /usr/include
      /usr/local/include
      ${CMAKE_CURRENT_SOURCE_DIR}/third_party/include
  )
endif()

# Find lodepng library
find_library(LODEPNG_LIB dart-external-lodepng
  PATHS
    /usr/lib
    /usr/local/lib
    /usr/lib/aarch64-linux-gnu
    /usr/lib/x86_64-linux-gnu
)

if(NOT LODEPNG_INCLUDE_DIR)
  message(WARNING "lodepng header not found. Screenshot functionality may not work.")
  message(WARNING "Install with: sudo apt-get install libdart-external-lodepng-dev")
endif()

if(NOT LODEPNG_LIB)
  message(WARNING "lodepng library not found. Screenshot functionality may not work.")
  message(WARNING "Install with: sudo apt-get install libdart-external-lodepng-dev")
endif()

# Collect source files
file(GLOB_RECURSE sim_module_sources 
  ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc
)
# Remove test files if any
list(FILTER sim_module_sources EXCLUDE REGEX ".*test.*")

# Create static library for SimModule
add_library(sim_module STATIC ${sim_module_sources})

target_include_directories(sim_module
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/include>
    $<INSTALL_INTERFACE:include>
)

# Add lodepng include directory if found
if(LODEPNG_INCLUDE_DIR)
  target_include_directories(sim_module PUBLIC $<BUILD_INTERFACE:${LODEPNG_INCLUDE_DIR}>)
endif()

target_link_directories(sim_module
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib>
)

# Use ament_target_dependencies for ROS2 packages (like other nodes)
# This automatically handles include directories and link libraries
ament_target_dependencies(sim_module
  PUBLIC
    rclcpp
    sensor_msgs
    std_msgs
    geometry_msgs
)

# Link non-ROS2 libraries
target_link_libraries(sim_module
  PUBLIC
    yaml-cpp
    Eigen3::Eigen
    ${MUJOCO_LIB}
    glfw
)

# Add lodepng library if found
if(LODEPNG_LIB)
  target_link_libraries(sim_module PUBLIC ${LODEPNG_LIB})
endif()

# Add executable for ROS2 node
add_executable(sim_mujoco_node src/sim_mujoco_node.cpp)

target_include_directories(sim_mujoco_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_mujoco_node
  PRIVATE
    sim_module
)

ament_target_dependencies(sim_mujoco_node
  PUBLIC
    rclcpp
    sensor_msgs
    std_msgs
    geometry_msgs
    ament_index_cpp
)

# Install executable
install(TARGETS sim_mujoco_node sim_module
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/
  DESTINATION include
)

# Install config and model files
install(DIRECTORY cfg/ model/
  DESTINATION share/${PROJECT_NAME}
)

# Install third_party libraries if needed
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib)
  install(DIRECTORY third_party/lib/
    DESTINATION lib
    OPTIONAL
  )
endif()

# Export dependencies
ament_export_dependencies(rclcpp sensor_msgs std_msgs geometry_msgs ament_index_cpp)
ament_export_include_directories(include)
ament_export_libraries(sim_module)
ament_package()
