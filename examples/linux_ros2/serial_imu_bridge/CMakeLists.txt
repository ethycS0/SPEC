cmake_minimum_required(VERSION 3.8)
project(serial_imu_bridge)

# Default to C++14 or newer for ROS 2
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Find ROS Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# 2. Add Your Local C Components
# We calculate the path: 
# from <root>/examples/linux_ros2/serial_imu_bridge 
# to   <root>/components
get_filename_component(COMPONENTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../components" ABSOLUTE)

include_directories(
    ${COMPONENTS_DIR}/spec_link/include
    ${COMPONENTS_DIR}/spec_lib/include
    ${COMPONENTS_DIR}/serial_interface/include
)

message(STATUS "Including components from: ${COMPONENTS_DIR}")

# Check if the path is correct
if(NOT EXISTS "${COMPONENTS_DIR}")
    message(FATAL_ERROR "Components directory not found! Check your tree.")
endif()

# Add the subdirectories (similar to your standalone example)
# We give them unique binary output dirs (e.g., 'spec_lib_build') to avoid conflicts
add_subdirectory(${COMPONENTS_DIR}/spec_lib spec_lib_build)
add_subdirectory(${COMPONENTS_DIR}/serial_interface serial_interface_build)
add_subdirectory(${COMPONENTS_DIR}/spec_link spec_link_build)

# 3. Create the ROS Node Executable
add_executable(bridge_node src/bridge_node.cpp)

# 4. Link Libraries
# Link ROS libraries
ament_target_dependencies(bridge_node rclcpp sensor_msgs)

# Link YOUR C library (spec_link brings in the others via its own target_link_libraries)
target_link_libraries(bridge_node spec_link)

# If your C libraries use 'pthread' or 'm' (math), you might need:
target_link_libraries(bridge_node m pthread)

# 5. Install Rules (Required for 'ros2 run' to find the executable)
install(TARGETS
  bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
