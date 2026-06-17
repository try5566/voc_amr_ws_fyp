cmake_minimum_required(VERSION 3.5)
project(voc_bot)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(olfaction_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(tf2_ros REQUIRED)

# --- CORRECTED INSTALLATION SECTION ---

# Install directories explicitly and individually to guarantee they copy over
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY description DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})

# Install Python executable scripts
install(PROGRAMS
  scripts/esp32_bridge.py
  scripts/odometry_node.py
  scripts/gdm_generator_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# --- THE CRITICAL MISSING LINK FOR ROS 2 DISCOVERY ---
# This explicitly tells the ROS 2 environment that this package contains launch files
# and hooks it up to the ament index server!
ament_package()